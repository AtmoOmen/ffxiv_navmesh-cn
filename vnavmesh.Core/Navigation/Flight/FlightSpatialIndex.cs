using System.Numerics;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Logging;
using vnavmesh.Core.Navigation.Flight.Models;
using vnavmesh.Core.Navigation.Models;

namespace vnavmesh.Core.Navigation.Flight;

public sealed class FlightSpatialIndex
(
    Func<VoxelPathfind?>            volumeQuery,
    Func<Vector3, float, Vector3?>? floorProbe,
    NavigationOptions               options,
    INavigationLogger               logger
)
{
    public Vector3? FindNearestPointInVolume
    (
        Vector3 sourcePosition,
        Vector3 point,
        float   halfExtentXZ,
        float   halfExtentY
    ) =>
        FindNearestPointInVolume(sourcePosition, point, new(halfExtentXZ, halfExtentY, halfExtentXZ), false);

    public Vector3? FindNearestPointInVolume
    (
        Vector3 sourcePosition,
        Vector3 point,
        Vector3 halfExtents,
        bool    allowUnreachable
    )
    {
        if (!float.IsFinite(point.X)       ||
            !float.IsFinite(point.Y)       ||
            !float.IsFinite(point.Z)       ||
            !float.IsFinite(halfExtents.X) ||
            !float.IsFinite(halfExtents.Y) ||
            !float.IsFinite(halfExtents.Z) ||
            halfExtents.X < 0              ||
            halfExtents.Y < 0              ||
            halfExtents.Z < 0              ||
            volumeQuery() is not { } query)
            return null;

        var volume        = query.Volume;
        var requestedLeaf = volume.FindLeafVoxel(point);

        if (allowUnreachable)
        {
            if (requestedLeaf.empty)
                return point;

            var voxel = VoxelSearch.FindNearestEmptyVoxel(volume, point, halfExtents);
            if (voxel == VoxelMap.INVALID_VOXEL)
                return null;

            return VoxelSearch.FindClosestVoxelPoint(volume, voxel, point);
        }

        if (!float.IsFinite(sourcePosition.X) ||
            !float.IsFinite(sourcePosition.Y) ||
            !float.IsFinite(sourcePosition.Z))
            return null;

        var source = ResolveSourceVoxel(volume, sourcePosition);
        if (source == VoxelMap.INVALID_VOXEL)
            return null;

        if (requestedLeaf.empty &&
            query.IsConnected(source, requestedLeaf.voxel))
            return point;

        return query.FindNearestConnectedPoint(source, point, halfExtents);
    }

    public bool ContainsPointInVolume
    (
        Vector3 sourcePosition,
        Vector3 point,
        Vector3 halfExtents,
        bool    allowUnreachable
    ) =>
        FindNearestPointInVolume(sourcePosition, point, halfExtents, allowUnreachable) != null;

    public bool IsReachable
    (
        Vector3 from,
        Vector3 to
    )
    {
        if (!float.IsFinite(from.X) ||
            !float.IsFinite(from.Y) ||
            !float.IsFinite(from.Z) ||
            !float.IsFinite(to.X)   ||
            !float.IsFinite(to.Y)   ||
            !float.IsFinite(to.Z)   ||
            volumeQuery() is not { } query)
            return false;

        var volume    = query.Volume;
        var fromVoxel = ResolveSourceVoxel(volume, from);
        if (fromVoxel == VoxelMap.INVALID_VOXEL)
            return false;

        var toVoxel = ResolveSourceVoxel(volume, to);
        return toVoxel != VoxelMap.INVALID_VOXEL &&
               query.IsConnected(fromVoxel, toVoxel);
    }

    private static ulong ResolveSourceVoxel
    (
        VoxelMap volume,
        Vector3  position
    )
    {
        var leaf = volume.FindLeafVoxel(position);
        return leaf.empty ?
                   leaf.voxel :
                   VoxelSearch.FindNearestEmptyVoxel(volume, position, new(5), true);
    }

    public SurfaceAwareVolumeVoxelResolution FindNearestVolumeVoxelSurfaceAware
    (
        Vector3 point,
        float   halfExtentXZ = 5,
        float   halfExtentY  = 5
    )
    {
        if (volumeQuery() is not { } query)
            return new(VoxelMap.INVALID_VOXEL, point, point, null, false);

        var    volume            = query.Volume;
        var    leafCellSize      = volume.Levels[^1].CellSize;
        var    surfaceSnapHeight = MathF.Max(leafCellSize.Y * 2f, 0.75f);
        var    probeLift         = MathF.Max(surfaceSnapHeight,   MathF.Min(halfExtentY, leafCellSize.Y * 4f));
        var    floorProbePoint   = point + (Vector3.UnitY * probeLift);
        var    floor             = floorProbe?.Invoke(floorProbePoint, halfExtentXZ);
        var    searchPoint       = point;
        float? minCandidateY     = null;
        var    usedSurfaceAnchor = false;

        if (floor is { } floorPoint                     &&
            point.Y >= floorPoint.Y - surfaceSnapHeight &&
            point.Y <= floorPoint.Y + surfaceSnapHeight)
        {
            minCandidateY = floorPoint.Y + MathF.Max(leafCellSize.Y * 0.35f, 0.2f);

            var requestedLeaf = volume.FindLeafVoxel(point);

            if (!requestedLeaf.empty                          ||
                requestedLeaf.voxel == VoxelMap.INVALID_VOXEL ||
                IsVoxelLikelyBelowSurface(requestedLeaf.voxel, minCandidateY.Value))
            {
                var searchLift = MathF.Max(MathF.Max(leafCellSize.Y * 0.85f, 0.45f), minCandidateY.Value - floorPoint.Y);
                searchPoint       = point with { Y = MathF.Max(point.Y,              floorPoint.Y        + searchLift) };
                usedSurfaceAnchor = true;
            }
        }

        var voxel = FindNearestVolumeVoxel(searchPoint, halfExtentXZ, halfExtentY, true, minCandidateY);
        var safePoint = voxel != VoxelMap.INVALID_VOXEL ?
                            VoxelSearch.FindClosestVoxelPoint(volume, voxel, searchPoint) :
                            searchPoint;
        return new(voxel, searchPoint, safePoint, minCandidateY, usedSurfaceAnchor);
    }

    public ulong FindNearestVolumeVoxel
    (
        Vector3 p,
        float   halfExtentXZ   = 5,
        float   halfExtentY    = 5,
        bool    preferNonBelow = false,
        float?  minCandidateY  = null
    )
    {
        if (volumeQuery() is not { } query)
            return VoxelMap.INVALID_VOXEL;

        var volume       = query.Volume;
        var halfExtent   = new Vector3(halfExtentXZ, halfExtentY, halfExtentXZ);
        var searchCenter = p;
        var voxel        = VoxelSearch.FindNearestEmptyVoxel(volume, p, halfExtent, preferNonBelow, minCandidateY);
        if (voxel != VoxelMap.INVALID_VOXEL)
            return voxel;

        var leafCellSize = volume.Levels[^1].CellSize;
        var clampPadding = new Vector3
        (
            MathF.Max
            (
                MathF.Min(leafCellSize.X, MathF.Min(leafCellSize.Y, leafCellSize.Z)) * 0.5f,
                MathF.Max(options.PathTolerance, float.Epsilon)
            )
        );
        var boundsMin = volume.BoundsMin + clampPadding;
        var boundsMax = volume.BoundsMax - clampPadding;
        var clamped   = Vector3.Clamp(p, boundsMin, boundsMax);
        var usedClamp = Vector3.DistanceSquared(clamped, p) > 0.000001f;

        if (usedClamp)
        {
            searchCenter = clamped;
            voxel        = VoxelSearch.FindNearestEmptyVoxel(volume, clamped, halfExtent, preferNonBelow, minCandidateY);

            if (voxel != VoxelMap.INVALID_VOXEL)
            {
                logger.Debug($"[算路] 体素定位改用边界贴靠点：原始位置 = {p:f3}，贴靠后 = {clamped:f3}，搜索范围 = {halfExtent:f3}");
                return voxel;
            }
        }

        var searchLimit = MathF.Max
        (
            volume.BoundsMax.X - volume.BoundsMin.X,
            MathF.Max(volume.BoundsMax.Y - volume.BoundsMin.Y, volume.BoundsMax.Z - volume.BoundsMin.Z)
        );
        var expandedHalfExtent = halfExtent;
        var expansionStep = new Vector3
        (
            MathF.Max(halfExtent.X, MathF.Max(options.PathTolerance, float.Epsilon)),
            MathF.Max(halfExtent.Y, MathF.Max(options.PathTolerance, float.Epsilon)),
            MathF.Max(halfExtent.Z, MathF.Max(options.PathTolerance, float.Epsilon))
        );
        var previousSearchRadius = expandedHalfExtent.Length();

        while (previousSearchRadius < searchLimit)
        {
            expandedHalfExtent += expansionStep;
            voxel              =  VoxelSearch.FindNearestEmptyVoxel(volume, searchCenter, expandedHalfExtent, preferNonBelow, minCandidateY);

            if (voxel == VoxelMap.INVALID_VOXEL)
            {
                previousSearchRadius = expandedHalfExtent.Length();
                continue;
            }

            return voxel;
        }

        return VoxelMap.INVALID_VOXEL;
    }

    private bool IsVoxelLikelyBelowSurface
    (
        ulong voxel,
        float minCandidateY
    )
    {
        if (volumeQuery() is not { } query ||
            voxel == VoxelMap.INVALID_VOXEL)
            return true;

        var bounds     = query.Volume.VoxelBounds(voxel, 0);
        var leafCellY  = query.Volume.Levels[^1].CellSize.Y;
        var floorSlack = MathF.Max(leafCellY * 0.5f, 0.25f);
        return bounds.min.Y + floorSlack < minCandidateY;
    }
}
