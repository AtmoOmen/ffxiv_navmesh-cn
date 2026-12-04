using System.Numerics;
using System.Runtime.CompilerServices;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Navigation.Flight.Utils;

namespace vnavmesh.Core.Navigation.Flight;

public partial class VoxelPathfind
{
    private bool HasTraversableL1FaceTransition
    (
        ulong currentL1,
        ulong neighbourL1,
        int   dx,
        int   dy,
        int   dz
    )
    {
        var cacheKey = (currentL1, neighbourL1);

        lock (cacheLock)
        {
            if (l1FaceTransitionCache.TryGetValue(cacheKey, out var cached))
                return cached;
        }

        var result = ComputeL1FaceTransition(currentL1, neighbourL1, dx, dy, dz);

        lock (cacheLock)
        {
            l1FaceTransitionCache.TryAdd(cacheKey, result);
        }

        return result;
    }

    private bool ComputeL1FaceTransition
    (
        ulong currentL1,
        ulong neighbourL1,
        int   dx,
        int   dy,
        int   dz
    )
    {
        var currentX = dx > 0 ?
                           l2Desc.NumCellsX - 1 :
                           0;
        var currentY = dy > 0 ?
                           l2Desc.NumCellsY - 1 :
                           0;
        var currentZ = dz > 0 ?
                           l2Desc.NumCellsZ - 1 :
                           0;
        var neighbourX = dx > 0 ?
                             0 :
                             l2Desc.NumCellsX - 1;
        var neighbourY = dy > 0 ?
                             0 :
                             l2Desc.NumCellsY - 1;
        var neighbourZ = dz > 0 ?
                             0 :
                             l2Desc.NumCellsZ - 1;

        var xMin = dx == 0 ?
                       0 :
                       currentX;
        var xMax = dx == 0 ?
                       l2Desc.NumCellsX - 1 :
                       currentX;
        var yMin = dy == 0 ?
                       0 :
                       currentY;
        var yMax = dy == 0 ?
                       l2Desc.NumCellsY - 1 :
                       currentY;
        var zMin = dz == 0 ?
                       0 :
                       currentZ;
        var zMax = dz == 0 ?
                       l2Desc.NumCellsZ - 1 :
                       currentZ;

        for (var z = zMin; z <= zMax; ++z)
        for (var x = xMin; x <= xMax; ++x)
        for (var y = yMin; y <= yMax; ++y)
        {
            var otherX = dx == 0 ?
                             x :
                             neighbourX;
            var otherY = dy == 0 ?
                             y :
                             neighbourY;
            var otherZ = dz == 0 ?
                             z :
                             neighbourZ;

            var currentLeaf   = VoxelMap.EncodeSubIndex(currentL1,   l2Desc.VoxelToIndex(x,      y,      z),      2);
            var neighbourLeaf = VoxelMap.EncodeSubIndex(neighbourL1, l2Desc.VoxelToIndex(otherX, otherY, otherZ), 2);
            if (Volume.IsEmpty(currentLeaf) && Volume.IsEmpty(neighbourLeaf))
                return true;
        }

        return false;
    }


    private ushort GetReachableL1FacesFromEntry
    (
        ulong l1Voxel,
        int   entryFace
    )
    {
        if (entryFace is < 0 or > 5)
            return 0;
        if (Volume.IsEmpty(l1Voxel))
            return L1_ALL_FACES_MASK;

        ulong packedConnectivity;
        bool  hasCached;

        lock (cacheLock)
        {
            hasCached = l1FaceConnectivityCache.TryGetValue(l1Voxel, out packedConnectivity);
        }

        if (!hasCached)
        {
            packedConnectivity = BuildPackedL1FaceConnectivity(l1Voxel);

            lock (cacheLock)
            {
                l1FaceConnectivityCache.TryAdd(l1Voxel, packedConnectivity);
            }
        }

        return VoxelIndexUtil.GetPackedReachableL1Faces(packedConnectivity, entryFace);
    }

    private ushort GetReachableL1FacesFromPoint
    (
        ulong   l1Voxel,
        ulong   actualVoxel,
        Vector3 point
    )
    {
        if (Volume.IsEmpty(l1Voxel))
            return L1_ALL_FACES_MASK;
        if (!TryResolveL1SeedIndex(l1Voxel, actualVoxel, point, out var seedIndex))
            return 0;

        return FloodFillL1ReachableFaces(l1Voxel, seedIndex);
    }

    private bool ArePointsConnectedWithinL1
    (
        ulong   l1Voxel,
        ulong   fromVoxel,
        Vector3 fromPoint,
        ulong   toVoxel,
        Vector3 toPoint
    )
    {
        if (Volume.IsEmpty(l1Voxel))
            return true;
        if (!TryResolveL1SeedIndex(l1Voxel, fromVoxel, fromPoint, out var fromSeedIndex) ||
            !TryResolveL1SeedIndex(l1Voxel, toVoxel,   toPoint,   out var toSeedIndex))
            return false;
        return fromSeedIndex == toSeedIndex || FloodFillL1SeedConnectivity(l1Voxel, fromSeedIndex, toSeedIndex);
    }

    private ulong BuildPackedL1FaceConnectivity
    (
        ulong l1Voxel
    )
    {
        if (Volume.IsEmpty(l1Voxel))
        {
            ulong packed = 0;
            for (var face = 0; face < 6; ++face)
                packed = VoxelIndexUtil.SetPackedReachableL1Faces(packed, face, L1_ALL_FACES_MASK);
            return packed;
        }

        var totalCellCount = l2Desc.NumCellsTotal;
        l1FloodFillVisited ??= new bool[totalCellCount];
        if (l1FloodFillVisited.Length < totalCellCount)
            l1FloodFillVisited = new bool[totalCellCount];
        else
            Array.Clear(l1FloodFillVisited);
        var   visited            = l1FloodFillVisited;
        ulong packedConnectivity = 0;

        for (ushort seedIndex = 0; seedIndex < totalCellCount; ++seedIndex)
        {
            if (visited[seedIndex])
                continue;

            var leafVoxel = VoxelMap.EncodeSubIndex(l1Voxel, seedIndex, 2);

            if (!Volume.IsEmpty(leafVoxel))
            {
                visited[seedIndex] = true;
                continue;
            }

            var reachableFaces = FloodFillL1Component(l1Voxel, seedIndex, visited, null, out _);
            if (reachableFaces == 0)
                continue;

            for (var face = 0; face < 6; ++face)
            {
                if (!VoxelIndexUtil.HasL1Face(reachableFaces, face))
                    continue;

                var combinedReachable = (ushort)(VoxelIndexUtil.GetPackedReachableL1Faces(packedConnectivity, face) | reachableFaces);
                packedConnectivity = VoxelIndexUtil.SetPackedReachableL1Faces(packedConnectivity, face, combinedReachable);
            }
        }

        return packedConnectivity;
    }

    private ushort FloodFillL1ReachableFaces
    (
        ulong  l1Voxel,
        ushort seedIndex
    ) => FloodFillL1Component(l1Voxel, seedIndex, null, null, out _);

    private bool FloodFillL1SeedConnectivity
    (
        ulong  l1Voxel,
        ushort fromSeedIndex,
        ushort toSeedIndex
    )
    {
        FloodFillL1Component(l1Voxel, fromSeedIndex, null, toSeedIndex, out var reachedTarget);
        return reachedTarget;
    }

    private ushort FloodFillL1Component
    (
        ulong    l1Voxel,
        ushort   seedIndex,
        bool[]?  visited,
        ushort?  targetSeedIndex,
        out bool reachedTarget
    )
    {
        reachedTarget = false;

        if (visited is not null && visited[seedIndex])
        {
            reachedTarget = targetSeedIndex == seedIndex;
            return 0;
        }

        var seedLeaf = VoxelMap.EncodeSubIndex(l1Voxel, seedIndex, 2);

        if (!Volume.IsEmpty(seedLeaf))
        {
            visited?[seedIndex] = true;
            return 0;
        }

        if (Volume.IsEmpty(l1Voxel))
        {
            if (visited is not null)
                Array.Fill(visited, true);
            reachedTarget = targetSeedIndex.HasValue;
            return L1_ALL_FACES_MASK;
        }

        lock (sync)
        {
            var region = ResolveRegion(seedLeaf);

            if (visited is not null)
            {
                foreach (var index in regionCells[region])
                    visited[index] = true;
            }

            if (targetSeedIndex is { } target)
            {
                var targetLeaf = VoxelMap.EncodeSubIndex(l1Voxel, target, 2);
                reachedTarget = Volume.IsEmpty(targetLeaf) && ResolveRegion(targetLeaf) == region;
            }

            return regionFaces[region];
        }
    }

    private bool TryResolveL1SeedIndex
    (
        ulong      l1Voxel,
        ulong      actualVoxel,
        Vector3    point,
        out ushort seedIndex
    )
    {
        seedIndex = 0;

        if (VoxelIndexUtil.TryExtractL2IndexWithinL1(actualVoxel, l1Voxel, out seedIndex))
            return true;

        seedIndex = ResolvePointL2IndexWithinL1(l1Voxel, point);
        return Volume.IsEmpty(VoxelMap.EncodeSubIndex(l1Voxel, seedIndex, 2)) || TryFindNearestEmptyL1SeedIndex(l1Voxel, point, out seedIndex);
    }

    private ushort ResolvePointL2IndexWithinL1
    (
        ulong   l1Voxel,
        Vector3 point
    )
    {
        var bounds   = Volume.VoxelBounds(l1Voxel, 0);
        var span     = bounds.max - bounds.min;
        var clamped  = Vector3.Clamp(point, bounds.min, bounds.max - new Vector3(SCORE_EPSILON));
        var relative = clamped - bounds.min;
        var x = span.X > SCORE_EPSILON ?
                    Math.Clamp((int)(relative.X / span.X * l2Desc.NumCellsX), 0, l2Desc.NumCellsX - 1) :
                    0;
        var y = span.Y > SCORE_EPSILON ?
                    Math.Clamp((int)(relative.Y / span.Y * l2Desc.NumCellsY), 0, l2Desc.NumCellsY - 1) :
                    0;
        var z = span.Z > SCORE_EPSILON ?
                    Math.Clamp((int)(relative.Z / span.Z * l2Desc.NumCellsZ), 0, l2Desc.NumCellsZ - 1) :
                    0;
        return l2Desc.VoxelToIndex(x, y, z);
    }

    private bool TryFindNearestEmptyL1SeedIndex
    (
        ulong      l1Voxel,
        Vector3    point,
        out ushort seedIndex
    )
    {
        seedIndex = ResolvePointL2IndexWithinL1(l1Voxel, point);
        if (Volume.IsEmpty(VoxelMap.EncodeSubIndex(l1Voxel, seedIndex, 2)))
            return true;

        var totalCells = l2Desc.NumCellsTotal;
        l1FloodFillVisited ??= new bool[totalCells];
        if (l1FloodFillVisited.Length < totalCells)
            l1FloodFillVisited = new bool[totalCells];
        else
            Array.Clear(l1FloodFillVisited);
        var visited = l1FloodFillVisited;

        l1BfsQueue ??= new Queue<ushort>(totalCells);
        l1BfsQueue.Clear();
        var frontier = l1BfsQueue;

        visited[seedIndex] = true;
        frontier.Enqueue(seedIndex);

        while (frontier.TryDequeue(out var currentIndex))
        {
            var leafVoxel = VoxelMap.EncodeSubIndex(l1Voxel, currentIndex, 2);

            if (Volume.IsEmpty(leafVoxel))
            {
                seedIndex = currentIndex;
                return true;
            }

            var (x, y, z) = l2Desc.IndexToVoxel(currentIndex);

            EnqueueNeighbour(x - 1, y,     z);
            EnqueueNeighbour(x + 1, y,     z);
            EnqueueNeighbour(x,     y - 1, z);
            EnqueueNeighbour(x,     y + 1, z);
            EnqueueNeighbour(x,     y,     z - 1);
            EnqueueNeighbour(x,     y,     z + 1);

            continue;

            void EnqueueNeighbour
            (
                int nx,
                int ny,
                int nz
            )
            {
                if (!l2Desc.InBounds(nx, ny, nz))
                    return;
                var nIndex = l2Desc.VoxelToIndex(nx, ny, nz);
                if (visited[nIndex])
                    return;
                visited[nIndex] = true;
                frontier.Enqueue(nIndex);
            }
        }

        seedIndex = 0;
        return false;
    }

    private ulong ResolveRepresentativeL1Voxel
    (
        ulong   voxel,
        Vector3 referencePoint
    )
    {
        if (VoxelIndexUtil.TryExtractL1Parent(voxel, out var l1Voxel))
            return l1Voxel;

        var l0Index  = VoxelIndexUtil.ExtractL0Index(voxel);
        var bounds   = Volume.VoxelBounds(voxel, 0);
        var span     = bounds.max - bounds.min;
        var clamped  = Vector3.Clamp(referencePoint, bounds.min, bounds.max - new Vector3(SCORE_EPSILON));
        var relative = clamped - bounds.min;
        var l1x = span.X > SCORE_EPSILON ?
                      Math.Clamp((int)(relative.X / span.X * l1Desc.NumCellsX), 0, l1Desc.NumCellsX - 1) :
                      0;
        var l1y = span.Y > SCORE_EPSILON ?
                      Math.Clamp((int)(relative.Y / span.Y * l1Desc.NumCellsY), 0, l1Desc.NumCellsY - 1) :
                      0;
        var l1z = span.Z > SCORE_EPSILON ?
                      Math.Clamp((int)(relative.Z / span.Z * l1Desc.NumCellsZ), 0, l1Desc.NumCellsZ - 1) :
                      0;
        return VoxelMap.EncodeIndex(l0Index, VoxelMap.EncodeIndex(l1Desc.VoxelToIndex(l1x, l1y, l1z)));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool IsVoxelInsidePathConstraint
    (
        ulong voxel
    )
    {
        if (l1PathSet == null)
            return true;

        if (VoxelIndexUtil.TryExtractL1Parent(voxel, out var l1Voxel))
            return l1PathSet.Contains(l1Voxel);

        return l0PathSet?.Contains(VoxelIndexUtil.ExtractL0Index(voxel)) ?? false;
    }

    private bool TryGetVoxelCorridorDistance
    (
        ulong   voxel,
        out int distance
    )
    {
        distance = int.MaxValue;
        if (l1CorridorDistance == null)
            return false;

        if (VoxelIndexUtil.TryExtractL1Parent(voxel, out var l1Voxel))
            return l1CorridorDistance.TryGetValue(l1Voxel, out distance);

        return l0CorridorDistance?.TryGetValue(VoxelIndexUtil.ExtractL0Index(voxel), out distance) ?? false;
    }

    private bool TryGetVoxelL1DistanceFloor
    (
        ulong     voxel,
        out float distance
    )
    {
        distance = float.MaxValue;
        if (l1DistanceField == null)
            return false;

        if (VoxelIndexUtil.TryExtractL1Parent(voxel, out var l1Voxel))
            return l1DistanceField.TryGetValue(l1Voxel, out distance);

        return l0DistanceField?.TryGetValue(VoxelIndexUtil.ExtractL0Index(voxel), out distance) ?? false;
    }

    private bool TryCreateGuidedCorridor
    (
        Vector3                  fromPos,
        Vector3                  toPos,
        out GuidedSearchCorridor corridor
    )
    {
        corridor = default;

        var horizontalDelta  = new Vector2(toPos.X - fromPos.X, toPos.Z - fromPos.Z);
        var horizontalLength = horizontalDelta.Length();
        if (horizontalLength < GUIDED_CORRIDOR_MIN_HORIZONTAL_DISTANCE)
            return false;

        var horizontalDirection = horizontalDelta / horizontalLength;
        var leafHorizontalSize  = MathF.Max(l2Desc.CellSize.X, l2Desc.CellSize.Z);
        var leafVerticalSize    = l2Desc.CellSize.Y;
        var verticalDelta       = toPos.Y - fromPos.Y;
        var horizontalRadius = Math.Clamp
        (
            horizontalLength   * GUIDED_CORRIDOR_HORIZONTAL_RADIUS_SCALE,
            leafHorizontalSize * GUIDED_CORRIDOR_HORIZONTAL_RADIUS_MIN_LEAF_CELLS,
            MathF.Max(leafHorizontalSize * GUIDED_CORRIDOR_HORIZONTAL_RADIUS_MAX_LEAF_CELLS, horizontalLength * GUIDED_CORRIDOR_HORIZONTAL_RADIUS_MAX_DISTANCE_SCALE)
        );
        var upwardAllowance = Math.Max
        (
            MathF.Abs(verticalDelta) + (leafVerticalSize * GUIDED_CORRIDOR_UPWARD_ALLOWANCE_MIN_LEAF_CELLS),
            horizontalLength * GUIDED_CORRIDOR_UPWARD_ALLOWANCE_DISTANCE_SCALE
        );
        var downwardAllowance = Math.Max
        (
            MathF.Abs(verticalDelta) + (leafVerticalSize * GUIDED_CORRIDOR_DOWNWARD_ALLOWANCE_MIN_LEAF_CELLS),
            horizontalLength * GUIDED_CORRIDOR_DOWNWARD_ALLOWANCE_DISTANCE_SCALE
        );
        var endpointSlack = Math.Max
            (horizontalRadius * GUIDED_CORRIDOR_ENDPOINT_SLACK_RADIUS_SCALE, leafHorizontalSize * GUIDED_CORRIDOR_ENDPOINT_SLACK_MIN_LEAF_CELLS);

        corridor = new
        (
            fromPos,
            horizontalDirection,
            horizontalLength,
            verticalDelta,
            horizontalRadius,
            upwardAllowance,
            downwardAllowance,
            endpointSlack
        );
        return true;
    }

    private float CalculateCorridorOverflowPenalty
    (
        Vector3 point
    )
    {
        var relative           = point - guidedCorridor.Start;
        var relativeHorizontal = new Vector2(relative.X, relative.Z);
        var advance            = Vector2.Dot(relativeHorizontal, guidedCorridor.HorizontalDirection);
        var clampedAdvance     = Math.Clamp(advance, 0f, guidedCorridor.HorizontalLength);

        var advanceOverflow = 0f;
        if (advance < -guidedCorridor.EndpointSlack)
            advanceOverflow = -guidedCorridor.EndpointSlack - advance;
        else if (advance > guidedCorridor.HorizontalLength + guidedCorridor.EndpointSlack)
            advanceOverflow = advance - guidedCorridor.HorizontalLength - guidedCorridor.EndpointSlack;

        var lateral         = relativeHorizontal - (guidedCorridor.HorizontalDirection * clampedAdvance);
        var lateralDist     = lateral.Length();
        var lateralOverflow = MathF.Max(lateralDist - guidedCorridor.HorizontalRadius, 0f);

        var t = guidedCorridor.HorizontalLength > SCORE_EPSILON ?
                    Math.Clamp(advance / guidedCorridor.HorizontalLength, 0f, 1f) :
                    0f;
        var baselineY      = guidedCorridor.Start.Y + (guidedCorridor.VerticalDelta * t);
        var verticalOffset = point.Y                - baselineY;
        var verticalOverflow = verticalOffset >= 0f ?
                                   MathF.Max(verticalOffset  - guidedCorridor.UpwardAllowance,   0f) :
                                   MathF.Max(-verticalOffset - guidedCorridor.DownwardAllowance, 0f);

        var totalOverflow = advanceOverflow + lateralOverflow + verticalOverflow;
        if (totalOverflow <= SCORE_EPSILON)
            return 0f;

        var normalizedOverflow = totalOverflow / guidedCorridor.HorizontalRadius;
        return normalizedOverflow * normalizedOverflow * GUIDED_CORRIDOR_OVERFLOW_PENALTY_SCALE;
    }

    private Vector3 ResolveVoxelCenter
    (
        ulong voxel
    )
    {
        if (Volume.TryGetLeafVoxelBounds(voxel, out var bounds))
            return (bounds.min + bounds.max) * 0.5f;
        var (min, max) = Volume.VoxelBounds(voxel, 0);
        return (min + max) * 0.5f;
    }

    private byte GetVoxelWallMask
    (
        ulong voxel
    )
    {
        lock (cacheLock)
        {
            if (voxelWallMaskCache.TryGetValue(voxel, out var cached))
                return cached;
        }

        byte wallMask = 0;
        if (!HasEmptyNeighbourInDirection(voxel, -1, 0, 0))
            wallMask |= SEARCH_WALL_NEG_X;
        if (!HasEmptyNeighbourInDirection(voxel, +1, 0, 0))
            wallMask |= SEARCH_WALL_POS_X;
        if (!HasEmptyNeighbourInDirection(voxel, 0, -1, 0))
            wallMask |= SEARCH_WALL_NEG_Y;
        if (!HasEmptyNeighbourInDirection(voxel, 0, +1, 0))
            wallMask |= SEARCH_WALL_POS_Y;
        if (!HasEmptyNeighbourInDirection(voxel, 0, 0, -1))
            wallMask |= SEARCH_WALL_NEG_Z;
        if (!HasEmptyNeighbourInDirection(voxel, 0, 0, +1))
            wallMask |= SEARCH_WALL_POS_Z;

        lock (cacheLock)
        {
            voxelWallMaskCache.TryAdd(voxel, wallMask);
        }

        return wallMask;
    }

    private bool HasEmptyNeighbourInDirection
    (
        ulong voxel,
        int   dx,
        int   dy,
        int   dz
    )
    {
        var encodedVoxel = voxel;
        var l0Index      = VoxelMap.DecodeIndex(ref encodedVoxel);
        var l1Index      = VoxelMap.DecodeIndex(ref encodedVoxel);
        var l2Index      = VoxelMap.DecodeIndex(ref encodedVoxel);
        var l0Coords     = l0Desc.IndexToVoxel(l0Index);
        var l1Coords = l1Index != VoxelMap.INDEX_LEVEL_MASK ?
                           l1Desc.IndexToVoxel(l1Index) :
                           default;
        var l2Coords = l2Index != VoxelMap.INDEX_LEVEL_MASK ?
                           l2Desc.IndexToVoxel(l2Index) :
                           default;

        if (l2Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l2Neighbour = (l2Coords.x + dx, l2Coords.y + dy, l2Coords.z + dz);

            if (l2Desc.InBounds(l2Neighbour))
            {
                var neighbourVoxel = VoxelMap.EncodeIndex(l2Desc.VoxelToIndex(l2Neighbour));
                neighbourVoxel = VoxelMap.EncodeIndex(l1Index, neighbourVoxel);
                neighbourVoxel = VoxelMap.EncodeIndex(l0Index, neighbourVoxel);
                return Volume.IsEmpty(neighbourVoxel);
            }
        }

        if (l1Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l1Neighbour = (l1Coords.x + dx, l1Coords.y + dy, l1Coords.z + dz);

            if (l1Desc.InBounds(l1Neighbour))
            {
                var neighbourVoxel = VoxelMap.EncodeIndex(l1Desc.VoxelToIndex(l1Neighbour));
                neighbourVoxel = VoxelMap.EncodeIndex(l0Index, neighbourVoxel);
                if (Volume.IsEmpty(neighbourVoxel))
                    return true;

                if (l2Index != VoxelMap.INDEX_LEVEL_MASK)
                {
                    var l2X              = dx == 0 ? l2Coords.x : dx > 0 ? 0 : l2Desc.NumCellsX - 1;
                    var l2Y              = dy == 0 ? l2Coords.y : dy > 0 ? 0 : l2Desc.NumCellsY - 1;
                    var l2Z              = dz == 0 ? l2Coords.z : dz > 0 ? 0 : l2Desc.NumCellsZ - 1;
                    var l2NeighbourVoxel = VoxelMap.EncodeSubIndex(neighbourVoxel, l2Desc.VoxelToIndex(l2X, l2Y, l2Z), 2);
                    return Volume.IsEmpty(l2NeighbourVoxel);
                }

                return HasEmptyOnBorder(neighbourVoxel, l2Desc, 2, dx, dy, dz);
            }
        }

        var l0Neighbour = (l0Coords.x + dx, l0Coords.y + dy, l0Coords.z + dz);
        if (!l0Desc.InBounds(l0Neighbour))
            return false;

        var l0NeighbourVoxel = VoxelMap.EncodeIndex(l0Desc.VoxelToIndex(l0Neighbour));
        if (Volume.IsEmpty(l0NeighbourVoxel))
            return true;

        if (l1Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l1X              = dx == 0 ? l1Coords.x : dx > 0 ? 0 : l1Desc.NumCellsX - 1;
            var l1Y              = dy == 0 ? l1Coords.y : dy > 0 ? 0 : l1Desc.NumCellsY - 1;
            var l1Z              = dz == 0 ? l1Coords.z : dz > 0 ? 0 : l1Desc.NumCellsZ - 1;
            var l1NeighbourVoxel = VoxelMap.EncodeSubIndex(l0NeighbourVoxel, l1Desc.VoxelToIndex(l1X, l1Y, l1Z), 1);

            if (Volume.IsEmpty(l1NeighbourVoxel))
                return true;

            if (l2Index != VoxelMap.INDEX_LEVEL_MASK)
            {
                var l2X              = dx == 0 ? l2Coords.x : dx > 0 ? 0 : l2Desc.NumCellsX - 1;
                var l2Y              = dy == 0 ? l2Coords.y : dy > 0 ? 0 : l2Desc.NumCellsY - 1;
                var l2Z              = dz == 0 ? l2Coords.z : dz > 0 ? 0 : l2Desc.NumCellsZ - 1;
                var l2NeighbourVoxel = VoxelMap.EncodeSubIndex(l1NeighbourVoxel, l2Desc.VoxelToIndex(l2X, l2Y, l2Z), 2);
                return Volume.IsEmpty(l2NeighbourVoxel);
            }

            return HasEmptyOnBorder(l1NeighbourVoxel, l2Desc, 2, dx, dy, dz);
        }

        return HasEmptyBorderWithSubdivisions(l0NeighbourVoxel, dx, dy, dz);
    }

    private bool HasEmptyOnBorder
    (
        ulong       voxel,
        VolumeLevel levelDesc,
        int         level,
        int         dx,
        int         dy,
        int         dz
    )
    {
        var (xMin, xMax) = dx == 0 ? (0, levelDesc.NumCellsX - 1) : dx > 0 ? (0, 0) : (levelDesc.NumCellsX - 1, levelDesc.NumCellsX - 1);
        var (yMin, yMax) = dy == 0 ? (0, levelDesc.NumCellsY - 1) : dy > 0 ? (0, 0) : (levelDesc.NumCellsY - 1, levelDesc.NumCellsY - 1);
        var (zMin, zMax) = dz == 0 ? (0, levelDesc.NumCellsZ - 1) : dz > 0 ? (0, 0) : (levelDesc.NumCellsZ - 1, levelDesc.NumCellsZ - 1);

        for (var z = zMin; z <= zMax; ++z)
        for (var x = xMin; x <= xMax; ++x)
        for (var y = yMin; y <= yMax; ++y)
            if (Volume.IsEmpty(VoxelMap.EncodeSubIndex(voxel, levelDesc.VoxelToIndex(x, y, z), level)))
                return true;

        return false;
    }

    private bool HasEmptyBorderWithSubdivisions
    (
        ulong voxel,
        int   dx,
        int   dy,
        int   dz
    )
    {
        var (xMin, xMax) = dx == 0 ? (0, l1Desc.NumCellsX - 1) : dx > 0 ? (0, 0) : (l1Desc.NumCellsX - 1, l1Desc.NumCellsX - 1);
        var (yMin, yMax) = dy == 0 ? (0, l1Desc.NumCellsY - 1) : dy > 0 ? (0, 0) : (l1Desc.NumCellsY - 1, l1Desc.NumCellsY - 1);
        var (zMin, zMax) = dz == 0 ? (0, l1Desc.NumCellsZ - 1) : dz > 0 ? (0, 0) : (l1Desc.NumCellsZ - 1, l1Desc.NumCellsZ - 1);

        for (var z = zMin; z <= zMax; ++z)
        for (var x = xMin; x <= xMax; ++x)
        for (var y = yMin; y <= yMax; ++y)
        {
            var l1Voxel = VoxelMap.EncodeSubIndex(voxel, l1Desc.VoxelToIndex(x, y, z), 1);
            if (Volume.IsEmpty(l1Voxel) || HasEmptyOnBorder(l1Voxel, l2Desc, 2, dx, dy, dz))
                return true;
        }

        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private float HeuristicDistance
    (
        Vector3 position,
        ulong   voxel
    )
    {
        var h = longRangeLateralBias.Enabled ?
                    ComputeLongRangeLateralHeuristic(position, voxel) :
                    Vector3.Distance(position, goalPos);
        if (TryGetVoxelL1DistanceFloor(voxel, out var l1Dist))
            h = MathF.Max(h, l1Dist);
        return h;
    }

    private float ComputeLongRangeLateralHeuristic
    (
        Vector3 position,
        ulong   voxel
    )
        => ComputeLongRangeLateralHeuristic(position, voxel, longRangeLateralBias, goalPos);

    private float ComputeLongRangeLateralHeuristic
    (
        Vector3              position,
        ulong                voxel,
        LongRangeLateralBias bias,
        Vector3              goal
    )
    {
        var horizontalGoalDist  = VoxelMathUtil.HorizontalDistanceXZ(position, goal);
        var aboveGoal           = MathF.Max(position.Y - goal.Y,     0f);
        var belowGoal           = MathF.Max(goal.Y     - position.Y, 0f);
        var relativeFromStart   = position - bias.Start;
        var horizontalFromStart = new Vector2(relativeFromStart.X, relativeFromStart.Z);
        var forwardProgress     = Vector2.Dot(horizontalFromStart, bias.Forward);
        var lateralOffset       = MathF.Abs(Vector2.Dot(horizontalFromStart, bias.Right));
        var forwardRemaining    = MathF.Max(0f, bias.HorizontalDistance - forwardProgress);
        var horizontalTerm = (horizontalGoalDist * LONG_RANGE_LATERAL_GOAL_DISTANCE_HEURISTIC_WEIGHT)     +
                             (forwardRemaining   * LONG_RANGE_LATERAL_FORWARD_REMAINING_HEURISTIC_WEIGHT) +
                             (lateralOffset      * LONG_RANGE_LATERAL_SIDE_OFFSET_HEURISTIC_WEIGHT);

        float verticalTerm;

        if (bias.PreferDescending)
        {
            verticalTerm = (aboveGoal * (LONG_RANGE_LATERAL_DESCENT_ABOVE_GOAL_HEURISTIC_WEIGHT * bias.HeightPriority)) +
                           (belowGoal * LONG_RANGE_LATERAL_DESCENT_BELOW_GOAL_HEURISTIC_WEIGHT);
        }
        else
        {
            verticalTerm = (belowGoal * LONG_RANGE_LATERAL_ASCENT_BELOW_GOAL_HEURISTIC_WEIGHT) +
                           (aboveGoal * LONG_RANGE_LATERAL_ASCENT_ABOVE_GOAL_HEURISTIC_WEIGHT);
        }

        if (bias.PreferDescending                                                                          &&
            aboveGoal >= l2Desc.CellSize.Y * LONG_RANGE_LATERAL_DOWNWARD_OPENING_MIN_ABOVE_GOAL_LEAF_CELLS &&
            HasDownwardOpening(voxel))
        {
            horizontalTerm *= LONG_RANGE_LATERAL_DOWNWARD_OPENING_HORIZONTAL_HEURISTIC_SCALE;
            verticalTerm   *= LONG_RANGE_LATERAL_DOWNWARD_OPENING_VERTICAL_HEURISTIC_SCALE;
        }

        return horizontalTerm + verticalTerm;
    }

    private float CalculateLongRangeLateralTraversalPenalty
    (
        ulong   parentVoxel,
        Vector3 parentPosition,
        ulong   destinationVoxel,
        Vector3 destination
    )
        => CalculateLongRangeLateralTraversalPenalty(parentVoxel, parentPosition, destinationVoxel, destination, longRangeLateralBias, goalPos);

    private float CalculateLongRangeLateralTraversalPenalty
    (
        ulong                parentVoxel,
        Vector3              parentPosition,
        ulong                destinationVoxel,
        Vector3              destination,
        LongRangeLateralBias bias,
        Vector3              goal
    )
    {
        if (!bias.Enabled)
            return 0f;

        var step                 = destination - parentPosition;
        var horizontalStep       = new Vector2(step.X, step.Z);
        var horizontalStepLength = horizontalStep.Length();
        var forwardStep          = Vector2.Dot(horizontalStep, bias.Forward);
        var lateralStep          = MathF.Abs(Vector2.Dot(horizontalStep, bias.Right));
        var penalty              = 0f;

        if (forwardStep < -SCORE_EPSILON)
            penalty += -forwardStep * LONG_RANGE_LATERAL_REVERSE_STEP_PENALTY * bias.DirectionalPenaltyScale;

        if (bias.PreferDescending)
        {
            var descentStep          = MathF.Max(-step.Y,                                 0f);
            var parentAboveGoal      = MathF.Max(parentPosition.Y - goal.Y,               0f);
            var destinationAboveGoal = MathF.Max(destination.Y    - goal.Y,               0f);
            var descentTowardGoal    = MathF.Max(parentAboveGoal  - destinationAboveGoal, 0f);
            var progressRoom = (MathF.Max(forwardStep, 0f) * LONG_RANGE_LATERAL_FORWARD_PROGRESS_CREDIT) +
                               (descentStep                * LONG_RANGE_LATERAL_DESCENT_PROGRESS_CREDIT);

            if (lateralStep > progressRoom + SCORE_EPSILON)
                penalty += (lateralStep - progressRoom) * LONG_RANGE_LATERAL_LATERAL_STALL_PENALTY * bias.DirectionalPenaltyScale;

            if (parentAboveGoal >= l2Desc.CellSize.Y * LONG_RANGE_LATERAL_DOWNWARD_OPENING_MIN_ABOVE_GOAL_LEAF_CELLS)
            {
                var parentHasDownwardOpening      = HasDownwardOpening(parentVoxel);
                var destinationHasDownwardOpening = HasDownwardOpening(destinationVoxel);

                if (destinationHasDownwardOpening)
                    penalty *= LONG_RANGE_LATERAL_DOWNWARD_OPENING_DESTINATION_PENALTY_SCALE;

                if (parentHasDownwardOpening)
                {
                    var requiredDescent = MathF.Min
                    (
                        parentAboveGoal,
                        l2Desc.CellSize.Y * LONG_RANGE_LATERAL_DOWNWARD_OPENING_REQUIRED_DESCENT_LEAF_CELLS
                    );

                    if (descentTowardGoal + SCORE_EPSILON < requiredDescent)
                    {
                        var missedDescent = requiredDescent - descentTowardGoal;
                        penalty += horizontalStepLength * LONG_RANGE_LATERAL_DOWNWARD_OPENING_MISSED_DESCENT_PENALTY * bias.HeightPriority;
                        penalty += missedDescent        * LONG_RANGE_LATERAL_DOWNWARD_OPENING_VERTICAL_MISS_PENALTY  * bias.HeightPriority;
                    }
                }
            }
        }
        else
        {
            var progressRoom = MathF.Max(forwardStep, 0f) * LONG_RANGE_LATERAL_FORWARD_PROGRESS_CREDIT;
            if (lateralStep > progressRoom + SCORE_EPSILON)
                penalty += (lateralStep - progressRoom) * LONG_RANGE_LATERAL_LATERAL_STALL_PENALTY * LONG_RANGE_LATERAL_NON_DESCENT_STALL_SCALE;
        }

        return penalty;
    }

    private bool HasDownwardOpening
    (
        ulong voxel
    )
    {
        lock (cacheLock)
        {
            if (verifiedDownwardOpeningCache.TryGetValue(voxel, out var cached))
                return cached == 1;
        }

        var open = HasVerifiedVerticalAccessThroughFace(voxel, true);

        lock (cacheLock)
        {
            verifiedDownwardOpeningCache.TryAdd
            (
                voxel,
                open ?
                    (byte)1 :
                    (byte)2
            );
        }

        return open;
    }

    private bool HasVerifiedTopEntry
    (
        ulong voxel
    )
    {
        lock (cacheLock)
        {
            if (verifiedTopEntryCache.TryGetValue(voxel, out var cached))
                return cached == 1;
        }

        var open = HasVerifiedVerticalAccessThroughFace(voxel, false);

        lock (cacheLock)
        {
            verifiedTopEntryCache.TryAdd
            (
                voxel,
                open ?
                    (byte)1 :
                    (byte)2
            );
        }

        return open;
    }

    private bool HasVerifiedVerticalAccessThroughFace
    (
        ulong voxel,
        bool  throughLowerFace
    )
    {
        var wallMask = GetVoxelWallMask(voxel);

        if (throughLowerFace)
        {
            if ((wallMask & SEARCH_WALL_NEG_Y) != 0)
                return false;
        }
        else if ((wallMask & SEARCH_WALL_POS_Y) != 0)
            return false;

        var (min, max) = Volume.VoxelBounds(voxel, 0);
        var size     = max - min;
        var rootMinY = Volume.RootTile.BoundsMin.Y;
        var rootMaxY = Volume.RootTile.BoundsMax.Y;
        var epsX     = MathF.Max(SCORE_EPSILON, MathF.Min(size.X * 0.18f, l2Desc.CellSize.X * 1.25f));
        var epsY     = MathF.Max(SCORE_EPSILON, MathF.Min(size.Y * 0.18f, l2Desc.CellSize.Y * 1.25f));
        var epsZ     = MathF.Max(SCORE_EPSILON, MathF.Min(size.Z * 0.18f, l2Desc.CellSize.Z * 1.25f));
        var minX     = min.X + epsX;
        var maxX     = max.X - epsX;
        var minZ     = min.Z + epsZ;
        var maxZ     = max.Z - epsZ;
        var probeDepth = MathF.Max
            (l2Desc.CellSize.Y * LONG_RANGE_LATERAL_VERTICAL_ACCESS_PROBE_LEAF_CELLS, size.Y * LONG_RANGE_LATERAL_VERTICAL_ACCESS_PROBE_HEIGHT_SCALE);
        var insideY = throughLowerFace ?
                          min.Y + Math.Clamp(size.Y * 0.60f, epsY, MathF.Max(epsY, size.Y - epsY)) :
                          max.Y - Math.Clamp(size.Y * 0.25f, epsY, MathF.Max(epsY, size.Y - epsY));
        var outsideY = throughLowerFace ?
                           MathF.Max(min.Y - probeDepth, rootMinY + epsY) :
                           MathF.Min(max.Y + probeDepth, rootMaxY - epsY);

        if (throughLowerFace)
        {
            if (outsideY >= insideY - SCORE_EPSILON)
                return false;
        }
        else if (outsideY <= insideY + SCORE_EPSILON)
            return false;

        Span<Vector2> offsets = stackalloc Vector2[5];
        offsets[0] = Vector2.Zero;
        var offsetX = MathF.Max(0f, (maxX - minX) * 0.35f);
        var offsetZ = MathF.Max(0f, (maxZ - minZ) * 0.35f);
        offsets[1] = new(+offsetX, 0f);
        offsets[2] = new(-offsetX, 0f);
        offsets[3] = new(0f, +offsetZ);
        offsets[4] = new(0f, -offsetZ);

        var centerX = (minX + maxX) * 0.5f;
        var centerZ = (minZ + maxZ) * 0.5f;

        for (var i = 0; i < offsets.Length; ++i)
        {
            var x       = Math.Clamp(centerX + offsets[i].X, minX, maxX);
            var z       = Math.Clamp(centerZ + offsets[i].Y, minZ, maxZ);
            var inside  = new Vector3(x, insideY,  z);
            var outside = new Vector3(x, outsideY, z);
            var from = throughLowerFace ?
                           inside :
                           outside;
            var to = throughLowerFace ?
                         outside :
                         inside;
            var startLeaf = Volume.FindLeafVoxel(from);
            var endLeaf   = Volume.FindLeafVoxel(to);
            if (!startLeaf.empty || !endLeaf.empty)
                continue;
            if (VoxelSearch.LineOfSight(Volume, startLeaf.voxel, endLeaf.voxel, from, to))
                return true;
        }

        return false;
    }
}

public partial class VoxelPathfind
{
    private List<(ulong voxel, Vector3 p)> FindPathUnavoided
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        CancellationToken cancel
    )
    {
        var savedRadius   = avoidRadius;
        var savedRadiusSq = avoidRadiusSq;
        var savedMinDist  = minAvoidDistSq;
        avoidRadius    = 0;
        avoidRadiusSq  = 0;
        minAvoidDistSq = 0;

        try
        {
            return FindPathInternal(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, QUERY_RELAY_BUDGET, cancel);
        }
        finally
        {
            avoidRadius    = savedRadius;
            avoidRadiusSq  = savedRadiusSq;
            minAvoidDistSq = savedMinDist;
        }
    }

    private List<(ulong voxel, Vector3 p)> FindPathAvoided
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        CancellationToken cancel
    )
    {
        l1PathSet               = null;
        l0PathSet               = null;
        l1CorridorDistance      = null;
        l0CorridorDistance      = null;
        l1DistanceField         = null;
        l0DistanceField         = null;
        previouslyVisitedVoxels = null;

        var path = RunSearchAttempt
        (
            fromVoxel,
            toVoxel,
            fromPos,
            toPos,
            returnIntermediatePoints,
            DEFAULT_MAX_SEARCH_STEPS,
            cancel,
            allowCoarseSteppingOverride: false
        );
        return path.Count > 0 ?
                   RefineSimplifiedPath(path, cancel) :
                   path;
    }

    private List<(ulong voxel, Vector3 p)>? TryFindPathAroundAvoid
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        CancellationToken cancel
    )
    {
        if (BuildAroundAvoidWaypoints(fromPos, toPos) is not { Count: > 1 } corners)
            return null;

        var merged   = new List<(ulong voxel, Vector3 p)> { (fromVoxel, fromPos) };
        var curPos   = fromPos;
        var curVoxel = fromVoxel;

        for (var i = 1; i < corners.Count; ++i)
        {
            cancel.ThrowIfCancellationRequested();
            var nextPos = corners[i];
            var nextVoxel = i == corners.Count - 1 ?
                                toVoxel :
                                VoxelAt(nextPos);
            if (nextVoxel == VoxelMap.INVALID_VOXEL)
                return null;

            List<(ulong voxel, Vector3 p)> leg;

            if (!SegmentViolatesAvoid(curPos, nextPos) &&
                VoxelSearch.LineOfSight(Volume, curVoxel, nextVoxel, curPos, nextPos))
                leg = [(nextVoxel, nextPos)];
            else
            {
                leg = FindPathUnavoided(curVoxel, nextVoxel, curPos, nextPos, returnIntermediatePoints, cancel);
                if (leg.Count == 0 || PathViolatesAvoid(leg))
                    return null;

                leg.RemoveAt(0);
                if (leg.Count == 0 || (leg[^1].p - nextPos).LengthSquared() > 0.01f)
                    leg.Add((nextVoxel, nextPos));
            }

            merged.AddRange(leg);
            curPos   = nextPos;
            curVoxel = nextVoxel;
        }

        if (merged.Count == 0 || (merged[^1].p - toPos).LengthSquared() > 0.01f)
            merged.Add((toVoxel, toPos));
        return PathViolatesAvoid(merged) ?
                   null :
                   merged;
    }

    private bool PathViolatesAvoid
    (
        List<(ulong voxel, Vector3 p)> path
    )
    {
        for (var i = 1; i < path.Count; ++i)
            if (SegmentViolatesAvoid(path[i - 1].p, path[i].p))
                return true;

        return false;
    }

    private List<Vector3>? BuildAroundAvoidWaypoints
    (
        Vector3 from,
        Vector3 to
    )
    {
        var r = MathF.Sqrt(minAvoidDistSq) * 1.02f;
        if (r < 0.1f)
            return null;

        var c     = avoidCenter;
        var start = PushOutOfAvoid(from, r);
        var end   = PushOutOfAvoid(to,   r);

        if (!TryCircleTangentsXZ(start, c, r, out var s1, out var s2))
            return null;
        if (!TryCircleTangentsXZ(end, c, r, out var e1, out var e2))
            return null;

        s1.Y = start.Y;
        s2.Y = start.Y;
        e1.Y = end.Y;
        e2.Y = end.Y;

        List<Vector3>? best    = null;
        var            bestLen = float.MaxValue;

        foreach (var (ts, te) in new[] { (s1, e1), (s1, e2), (s2, e1), (s2, e2) })
        {
            var path = new List<Vector3> { from };
            if ((from - start).LengthSquared() > 0.01f)
                path.Add(start);
            path.Add(ts);
            SampleCircleArc(ts, te, c, r, start.Y, end.Y, path);
            path.Add(te);
            if ((end - to).LengthSquared() > 0.01f)
                path.Add(end);
            path.Add(to);

            var valid = true;

            for (var i = 1; i < path.Count; ++i)
                if (SegmentViolatesAvoid(path[i - 1], path[i]))
                {
                    valid = false;
                    break;
                }

            if (!valid)
                continue;

            var length = 0f;
            for (var i = 1; i < path.Count; ++i)
                length += (path[i] - path[i - 1]).Length();

            if (length < bestLen)
            {
                bestLen = length;
                best    = path;
            }
        }

        return best;
    }

    private Vector3 PushOutOfAvoid
    (
        Vector3 p,
        float   r
    )
    {
        var dx     = p.X       - avoidCenter.X;
        var dz     = p.Z       - avoidCenter.Z;
        var dSq    = (dx * dx) + (dz * dz);
        var target = r         + 0.01f;

        if (dSq >= target * target)
            return p;

        if (dSq < 1e-6f)
        {
            dx  = 1;
            dz  = 0;
            dSq = 1;
        }

        var scale = target / MathF.Sqrt(dSq);
        return new Vector3(avoidCenter.X + (dx * scale), p.Y, avoidCenter.Z + (dz * scale));
    }

    private static bool TryCircleTangentsXZ
    (
        Vector3     p,
        Vector3     c,
        float       r,
        out Vector3 t1,
        out Vector3 t2
    )
    {
        t1 = t2 = default;
        var dx  = p.X       - c.X;
        var dz  = p.Z       - c.Z;
        var dSq = (dx * dx) + (dz * dz);
        if (dSq <= (r * r) + 1e-3f)
            return false;

        var inv = r * r                         / dSq;
        var h   = r * MathF.Sqrt(dSq - (r * r)) / dSq;
        var mx  = c.X + (inv * dx);
        var mz  = c.Z + (inv * dz);
        t1 = new Vector3(mx - (h * dz), p.Y, mz + (h * dx));
        t2 = new Vector3(mx + (h * dz), p.Y, mz - (h * dx));
        return true;
    }

    private static void SampleCircleArc
    (
        Vector3       from,
        Vector3       to,
        Vector3       c,
        float         r,
        float         y0,
        float         y1,
        List<Vector3> path
    )
    {
        var a0   = MathF.Atan2(from.Z - c.Z, from.X - c.X);
        var a1   = MathF.Atan2(to.Z   - c.Z, to.X   - c.X);
        var dccw = a1 - a0;

        while (dccw < 0)
            dccw += MathF.PI * 2;

        var dcw = dccw - (MathF.PI * 2);
        var delta = MathF.Abs(dcw) < dccw ?
                        dcw :
                        dccw;
        var steps = Math.Max(1, (int)MathF.Ceiling(MathF.Abs(delta) / (MathF.PI / 12)));

        for (var i = 1; i < steps; ++i)
        {
            var t = (float)i / steps;
            var a = a0 + (delta * t);
            path.Add(new Vector3(c.X + (r * MathF.Cos(a)), y0 + ((y1 - y0) * t), c.Z + (r * MathF.Sin(a))));
        }
    }

    private ulong VoxelAt
    (
        Vector3 p
    )
    {
        var leaf = Volume.FindLeafVoxel(p);
        return leaf.empty ?
                   leaf.voxel :
                   VoxelSearch.FindNearestEmptyVoxel(Volume, p, new Vector3(5, 5, 5));
    }

    private bool SegmentViolatesAvoid
    (
        Vector3 a,
        Vector3 b
    ) => avoidRadius > 0 && SegmentMinDistSqXZ(a, b) + 1e-3f < minAvoidDistSq;

    private float FlatDistSq
    (
        Vector3 p
    )
    {
        var dx = p.X - avoidCenter.X;
        var dz = p.Z - avoidCenter.Z;
        return (dx * dx) + (dz * dz);
    }

    private float SegmentMinDistSqXZ
    (
        Vector3 a,
        Vector3 b
    )
    {
        var   abx   = b.X         - a.X;
        var   abz   = b.Z         - a.Z;
        var   lenSq = (abx * abx) + (abz * abz);
        float t;

        if (lenSq < 1e-6f)
            t = 0;
        else
        {
            t = (((avoidCenter.X - a.X) * abx) + ((avoidCenter.Z - a.Z) * abz)) / lenSq;
            t = Math.Clamp(t, 0f, 1f);
        }

        var dx = a.X + (abx * t) - avoidCenter.X;
        var dz = a.Z + (abz * t) - avoidCenter.Z;
        return (dx * dx) + (dz * dz);
    }
}
