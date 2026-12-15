using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Navigation.Flight.Utils;
using vnavmesh.Core.Navigation.Flight.Models;

namespace vnavmesh.Core.Navigation.Flight;

public partial class VoxelPathfind
{
    private int EnumerateL1Neighbours
    (
        ulong             voxel,
        Span<L1Neighbour> output
    )
    {
        var t     = voxel;
        var l0Idx = VoxelMap.DecodeIndex(ref t);
        var l1Idx = VoxelMap.DecodeIndex(ref t);
        var l0C   = l0Desc.IndexToVoxel(l0Idx);
        var l1C   = l1Desc.IndexToVoxel(l1Idx);
        var count = 0;

        for (var dir = 0; dir < 6; dir++)
        {
            var dx = dir switch { 2 => -1, 3 => 1, _ => 0 };
            var dy = dir switch { 0 => -1, 1 => 1, _ => 0 };
            var dz = dir switch { 4 => -1, 5 => 1, _ => 0 };

            var nl1X = l1C.x + dx;
            var nl1Y = l1C.y + dy;
            var nl1Z = l1C.z + dz;
            var nl0X = l0C.x;
            var nl0Y = l0C.y;
            var nl0Z = l0C.z;

            if (nl1X < 0)
            {
                nl0X--;
                nl1X = l1Desc.NumCellsX - 1;
            }
            else if (nl1X >= l1Desc.NumCellsX)
            {
                nl0X++;
                nl1X = 0;
            }

            if (nl1Y < 0)
            {
                nl0Y--;
                nl1Y = l1Desc.NumCellsY - 1;
            }
            else if (nl1Y >= l1Desc.NumCellsY)
            {
                nl0Y++;
                nl1Y = 0;
            }

            if (nl1Z < 0)
            {
                nl0Z--;
                nl1Z = l1Desc.NumCellsZ - 1;
            }
            else if (nl1Z >= l1Desc.NumCellsZ)
            {
                nl0Z++;
                nl1Z = 0;
            }

            if (!l0Desc.InBounds(nl0X, nl0Y, nl0Z))
                continue;

            var neighbour = VoxelMap.EncodeIndex(l1Desc.VoxelToIndex(nl1X, nl1Y, nl1Z));
            neighbour       = VoxelMap.EncodeIndex(l0Desc.VoxelToIndex(nl0X, nl0Y, nl0Z), neighbour);
            output[count++] = new(neighbour, dir, dx, dy, dz, nl0X, nl0Y, nl0Z, nl1X, nl1Y, nl1Z);
        }

        return count;
    }

    private void ComputeL1DistanceField
    (
        ulong             goalVoxel,
        Vector3           goalPoint,
        CancellationToken cancel,
        int               budget = L1_DISTANCE_FIELD_BUDGET
    )
    {
        var goalL1 = ResolveRepresentativeL1Voxel(goalVoxel, goalPoint);
        l1DistanceField = new() { [goalL1] = 0 };
        var frontier = new Queue<ulong>();
        frontier.Enqueue(goalL1);
        var               expanded = 0;
        Span<L1Neighbour> buffer   = stackalloc L1Neighbour[6];

        while (frontier.TryDequeue(out var current) && expanded < budget)
        {
            expanded++;
            if ((expanded & 0xff) == 0)
                cancel.ThrowIfCancellationRequested();
            var currentDist = l1DistanceField[current];

            var count = EnumerateL1Neighbours(current, buffer);

            for (var i = 0; i < count; i++)
            {
                ref readonly var n = ref buffer[i];
                if (!Volume.IsEmpty(n.Voxel) || l1DistanceField.ContainsKey(n.Voxel))
                    continue;
                if (!HasTraversableL1FaceTransition(current, n.Voxel, n.Dx, n.Dy, n.Dz))
                    continue;

                var edgeCost = n.Dx != 0 ? l1Desc.CellSize.X : n.Dy != 0 ? l1Desc.CellSize.Y : l1Desc.CellSize.Z;
                l1DistanceField[n.Voxel] = currentDist + edgeCost;
                frontier.Enqueue(n.Voxel);
            }
        }

        l0DistanceField = new();

        foreach (var (l1Voxel, l1Dist) in l1DistanceField)
        {
            var l0Index = VoxelIndexUtil.ExtractL0Index(l1Voxel);
            if (!l0DistanceField.TryGetValue(l0Index, out var existing) || l1Dist < existing)
                l0DistanceField[l0Index] = l1Dist;
        }
    }

    private void ComputeL1DistanceFieldFromCoarsePath
    (
        IReadOnlyList<ulong> orderedPath,
        float                terminalDistance,
        CancellationToken    cancel
    )
    {
        l1DistanceField = new();

        if (orderedPath.Count == 0)
        {
            l0DistanceField = null;
            return;
        }

        var remainingDistance = MathF.Max(terminalDistance, 0f);
        var lastIndex         = orderedPath.Count - 1;
        l1DistanceField[orderedPath[lastIndex]] = remainingDistance;

        for (var i = lastIndex - 1; i >= 0; --i)
        {
            remainingDistance += CalculateL1TransitionCost(orderedPath[i], orderedPath[i + 1]);
            var voxel = orderedPath[i];
            if (!l1DistanceField.TryGetValue(voxel, out var existing) || remainingDistance < existing)
                l1DistanceField[voxel] = remainingDistance;
        }

        var frontier = new PriorityQueue<ulong, float>();
        foreach (var (seedVoxel, seedDistance) in l1DistanceField)
            frontier.Enqueue(seedVoxel, seedDistance);

        var               expanded = 0;
        Span<L1Neighbour> buffer   = stackalloc L1Neighbour[6];

        while (frontier.TryDequeue(out var current, out var queuedDistance) && expanded < L1_DISTANCE_FIELD_BUDGET)
        {
            if (!l1DistanceField.TryGetValue(current, out var currentDistance) || queuedDistance > currentDistance + SCORE_EPSILON)
                continue;
            expanded++;
            if ((expanded & 0xff) == 0)
                cancel.ThrowIfCancellationRequested();

            var count = EnumerateL1Neighbours(current, buffer);

            for (var i = 0; i < count; i++)
            {
                ref readonly var n = ref buffer[i];
                if (l1CorridorDistance is not null && !l1CorridorDistance.ContainsKey(n.Voxel))
                    continue;
                if (l1PathSet is not null && !l1PathSet.Contains(n.Voxel))
                    continue;
                if (!Volume.IsEmpty(n.Voxel))
                    continue;
                if (!HasTraversableL1FaceTransition(current, n.Voxel, n.Dx, n.Dy, n.Dz))
                    continue;

                var edgeCost          = n.Dx != 0 ? l1Desc.CellSize.X : n.Dy != 0 ? l1Desc.CellSize.Y : l1Desc.CellSize.Z;
                var neighbourDistance = currentDistance + edgeCost;
                if (l1DistanceField.TryGetValue(n.Voxel, out var existingDistance) && existingDistance <= neighbourDistance + SCORE_EPSILON)
                    continue;

                l1DistanceField[n.Voxel] = neighbourDistance;
                frontier.Enqueue(n.Voxel, neighbourDistance);
            }
        }

        l0DistanceField = new();

        foreach (var (l1Voxel, l1Dist) in l1DistanceField)
        {
            var l0Index = VoxelIndexUtil.ExtractL0Index(l1Voxel);
            if (!l0DistanceField.TryGetValue(l0Index, out var existing) || l1Dist < existing)
                l0DistanceField[l0Index] = l1Dist;
        }
    }

    private float CalculateL1TransitionCost
    (
        ulong fromL1,
        ulong toL1
    )
    {
        var fromTemp = fromL1;
        var fromL0   = l0Desc.IndexToVoxel(VoxelMap.DecodeIndex(ref fromTemp));
        var fromL1C  = l1Desc.IndexToVoxel(VoxelMap.DecodeIndex(ref fromTemp));
        var toTemp   = toL1;
        var toL0     = l0Desc.IndexToVoxel(VoxelMap.DecodeIndex(ref toTemp));
        var toL1C    = l1Desc.IndexToVoxel(VoxelMap.DecodeIndex(ref toTemp));

        var globalFromX = (fromL0.x * l1Desc.NumCellsX) + fromL1C.x;
        var globalFromY = (fromL0.y * l1Desc.NumCellsY) + fromL1C.y;
        var globalFromZ = (fromL0.z * l1Desc.NumCellsZ) + fromL1C.z;
        var globalToX   = (toL0.x   * l1Desc.NumCellsX) + toL1C.x;
        var globalToY   = (toL0.y   * l1Desc.NumCellsY) + toL1C.y;
        var globalToZ   = (toL0.z   * l1Desc.NumCellsZ) + toL1C.z;

        return (MathF.Abs(globalFromX - globalToX) * l1Desc.CellSize.X) +
               (MathF.Abs(globalFromY - globalToY) * l1Desc.CellSize.Y) +
               (MathF.Abs(globalFromZ - globalToZ) * l1Desc.CellSize.Z);
    }

    private HashSet<ulong>? SearchL1CoarsePath
    (
        ulong             fromVoxel,
        Vector3           fromPoint,
        ulong             toVoxel,
        Vector3           toPoint,
        CancellationToken cancel
    )
    {
        var fromL1 = ResolveRepresentativeL1Voxel(fromVoxel, fromPoint);
        var toL1   = ResolveRepresentativeL1Voxel(toVoxel,   toPoint);
        if (fromL1 == toL1)
            return [fromL1];

        return TrySearchL1Path(fromL1, toL1, !Volume.IsEmpty(toL1), cancel);
    }

    private L1BestEffortSearchResult SearchL1BestEffortPath
    (
        ulong             fromVoxel,
        Vector3           fromPoint,
        ulong             toVoxel,
        Vector3           toPoint,
        CancellationToken cancel
    )
    {
        var fromL1    = ResolveRepresentativeL1Voxel(fromVoxel, fromPoint);
        var toL1      = ResolveRepresentativeL1Voxel(toVoxel,   toPoint);
        var mixedGoal = !Volume.IsEmpty(toL1);
        return TrySearchL1BestEffortPath(fromL1, toL1, fromVoxel, fromPoint, toVoxel, toPoint, mixedGoal, cancel);
    }

    private void BuildL1Corridor
    (
        HashSet<ulong>    pathSet,
        int               corridorRadius,
        CancellationToken cancel
    )
    {
        currentL1CorridorRadius = corridorRadius;
        l0PathSet               = [];
        foreach (var l1Voxel in pathSet)
            l0PathSet.Add(VoxelIndexUtil.ExtractL0Index(l1Voxel));

        if (corridorRadius <= 0)
        {
            l1PathSet          = pathSet;
            l1CorridorDistance = null;
            l0CorridorDistance = null;
            return;
        }

        l1PathSet = null;
        var distances = new Dictionary<ulong, int>(pathSet.Count * 2);
        var frontier  = new Queue<ulong>();

        foreach (var pathVoxel in pathSet)
        {
            if (!distances.TryAdd(pathVoxel, 0))
                continue;

            frontier.Enqueue(pathVoxel);
        }

        Span<L1Neighbour> buffer = stackalloc L1Neighbour[6];

        while (frontier.TryDequeue(out var current))
        {
            if ((distances.Count & 0xff) == 0)
                cancel.ThrowIfCancellationRequested();
            var currentDistance = distances[current];
            if (currentDistance >= corridorRadius)
                continue;

            var count = EnumerateL1Neighbours(current, buffer);

            for (var i = 0; i < count; ++i)
            {
                var neighbour = buffer[i].Voxel;
                if (!distances.TryAdd(neighbour, currentDistance + 1))
                    continue;

                frontier.Enqueue(neighbour);
            }
        }

        l1CorridorDistance = distances;
        l0CorridorDistance = new();

        foreach (var (l1Voxel, distance) in distances)
        {
            var l0Index = VoxelIndexUtil.ExtractL0Index(l1Voxel);
            if (!l0CorridorDistance.TryGetValue(l0Index, out var existing) || distance < existing)
                l0CorridorDistance[l0Index] = distance;
        }
    }

    private void ClearL1AreaConstraint()
    {
        currentL1CorridorRadius = 0;
        l1PathSet               = null;
        l0PathSet               = null;
        l1CorridorDistance      = null;
        l0CorridorDistance      = null;
    }

    private LongRangeLateralBias BuildLongRangeLateralBias
    (
        Vector3 fromPos,
        Vector3 toPos,
        int     attempt
    )
    {
        var horizontalDelta    = new Vector2(toPos.X - fromPos.X, toPos.Z - fromPos.Z);
        var horizontalDistance = horizontalDelta.Length();
        var forward = VoxelMathUtil.TryNormalize(horizontalDelta, out var normalizedForward) ?
                          normalizedForward :
                          Vector2.UnitX;
        var right            = new Vector2(-forward.Y, forward.X);
        var verticalDrop     = MathF.Max(fromPos.Y - toPos.Y, 0f);
        var leafVertical     = MathF.Max(l2Desc.CellSize.Y,   SCORE_EPSILON);
        var preferDescending = verticalDrop >= leafVertical * LONG_RANGE_LATERAL_DESCENT_ENABLE_MIN_DROP_LEAF_CELLS;
        var heightPriority =
            1f + Math.Clamp(verticalDrop / (leafVertical * LONG_RANGE_LATERAL_DESCENT_PRIORITY_DROP_LEAF_CELLS), 0f, LONG_RANGE_LATERAL_DESCENT_PRIORITY_MAX_BONUS);
        var directionalPenalty = MathF.Max(LONG_RANGE_LATERAL_DIRECTIONAL_PENALTY_MIN, 1f - (attempt * LONG_RANGE_LATERAL_DIRECTIONAL_PENALTY_ATTEMPT_STEP));
        return new(true, fromPos, forward, right, horizontalDistance, preferDescending, heightPriority, directionalPenalty);
    }

    private int ResolveLongRangeL1BestEffortStepBudget
    (
        Vector3 fromPos,
        Vector3 toPos,
        bool    mixedGoal
    )
    {
        var horizontalL1Cells = VoxelMathUtil.HorizontalDistanceXZ(fromPos, toPos) / MathF.Max(MathF.Max(l1Desc.CellSize.X, l1Desc.CellSize.Z), SCORE_EPSILON);
        var verticalL1Cells   = MathF.Abs(fromPos.Y - toPos.Y)                     / MathF.Max(l1Desc.CellSize.Y,                               SCORE_EPSILON);
        var estimatedCells    = horizontalL1Cells + (verticalL1Cells * LONG_RANGE_L1_BEST_EFFORT_VERTICAL_DISTANCE_BUDGET_SCALE);
        var distanceBudget    = (int)(estimatedCells                 * LONG_RANGE_L1_BEST_EFFORT_DISTANCE_BUDGET_PER_CELL);
        var budget            = LONG_RANGE_L1_BEST_EFFORT_STEP_BUDGET + distanceBudget;

        if (mixedGoal)
            budget = (int)(budget * LONG_RANGE_L1_BEST_EFFORT_RELAXED_BUDGET_SCALE);

        return Math.Clamp(budget, LONG_RANGE_L1_BEST_EFFORT_STEP_BUDGET, LONG_RANGE_L1_BEST_EFFORT_MAX_STEP_BUDGET);
    }

    private float ResolveLongRangeL1GoalCaptureDistanceThreshold
    (
        Vector3 fromPos,
        Vector3 toPos
    )
    {
        var maxL1Extent    = MathF.Max(l1Desc.CellSize.X, MathF.Max(l1Desc.CellSize.Y, l1Desc.CellSize.Z));
        var directDistance = Vector3.Distance(fromPos, toPos);
        return MathF.Max(maxL1Extent * LONG_RANGE_L1_GOAL_CAPTURE_DISTANCE_THRESHOLD_L1_CELLS, directDistance * LONG_RANGE_L1_GOAL_CAPTURE_DIRECT_DISTANCE_RATIO);
    }

    private int ResolveLongRangeL1GoalCaptureStepBudget
    (
        float bestDistance
    )
    {
        var maxL1Extent    = MathF.Max(l1Desc.CellSize.X, MathF.Max(l1Desc.CellSize.Y, l1Desc.CellSize.Z));
        var estimatedCells = bestDistance / MathF.Max(maxL1Extent, SCORE_EPSILON);
        var budget         = LONG_RANGE_L1_GOAL_CAPTURE_BASE_STEP_BUDGET + (int)(estimatedCells * LONG_RANGE_L1_GOAL_CAPTURE_BUDGET_PER_CELL);
        return Math.Clamp(budget, LONG_RANGE_L1_GOAL_CAPTURE_BASE_STEP_BUDGET, LONG_RANGE_L1_GOAL_CAPTURE_MAX_STEP_BUDGET);
    }

    private L1BestEffortSearchResult TrySearchL1BestEffortPath
    (
        ulong             fromL1,
        ulong             toL1,
        ulong             fromVoxel,
        Vector3           fromPoint,
        ulong             toVoxel,
        Vector3           toPoint,
        bool              mixedGoal,
        CancellationToken cancel
    )
    {
        var tGoal               = toL1;
        var gL0                 = VoxelMap.DecodeIndex(ref tGoal);
        var gL1                 = VoxelMap.DecodeIndex(ref tGoal);
        var gL0c                = l0Desc.IndexToVoxel(gL0);
        var gL1c                = l1Desc.IndexToVoxel(gL1);
        var rootMin             = Volume.BoundsMin;
        var coarseBias          = BuildLongRangeLateralBias(fromPoint, toPoint, 0);
        var stepBudget          = ResolveLongRangeL1BestEffortStepBudget(fromPoint, toPoint, mixedGoal);
        var totalBudget         = stepBudget;
        var startReachableFaces = GetReachableL1FacesFromPoint(fromL1, fromVoxel, fromPoint);
        var goalReachableFaces  = GetReachableL1FacesFromPoint(toL1,   toVoxel,   toPoint);
        var directGoalConnected = fromL1 == toL1 && ArePointsConnectedWithinL1(fromL1, fromVoxel, fromPoint, toVoxel, toPoint);
        var goalFacePenalty     = MathF.Min(l1Desc.CellSize.X, MathF.Min(l1Desc.CellSize.Y, l1Desc.CellSize.Z));

        Vector3 CoarseCellCenter
        (
            (int x, int y, int z) l0c,
            (int x, int y, int z) l1c
        ) =>
            rootMin                                                                                                                 +
            new Vector3(l0c.x          * l0Desc.CellSize.X, l0c.y          * l0Desc.CellSize.Y, l0c.z          * l0Desc.CellSize.Z) +
            new Vector3((l1c.x + 0.5f) * l1Desc.CellSize.X, (l1c.y + 0.5f) * l1Desc.CellSize.Y, (l1c.z + 0.5f) * l1Desc.CellSize.Z);

        float H
        (
            (int x, int y, int z) l0c,
            (int x, int y, int z) l1c
        )
        {
            var dx = ((l0c.x - gL0c.x) * l0Desc.CellSize.X) + ((l1c.x - gL1c.x) * l1Desc.CellSize.X);
            var dy = ((l0c.y - gL0c.y) * l0Desc.CellSize.Y) + ((l1c.y - gL1c.y) * l1Desc.CellSize.Y);
            var dz = ((l0c.z - gL0c.z) * l0Desc.CellSize.Z) + ((l1c.z - gL1c.z) * l1Desc.CellSize.Z);
            return MathF.Sqrt((dx      * dx)                + (dy               * dy) + (dz * dz));
        }

        float StateHeuristic
        (
            L1TraversalState state
        )
        {
            var temp  = state.Voxel;
            var l0Idx = VoxelMap.DecodeIndex(ref temp);
            var l1Idx = VoxelMap.DecodeIndex(ref temp);
            var l0c   = l0Desc.IndexToVoxel(l0Idx);
            var l1c   = l1Desc.IndexToVoxel(l1Idx);
            var position = state.Voxel   == fromL1 ? fromPoint
                           : state.Voxel == toL1   ? toPoint
                                                     : CoarseCellCenter(l0c, l1c);
            var baseH = coarseBias.Enabled ?
                            ComputeLongRangeLateralHeuristic(position, state.Voxel, coarseBias, toPoint) :
                            H(l0c, l1c);
            if (state.Voxel != toL1)
                return baseH;

            if (state.EntryFace == L1_FACE_INSIDE)
            {
                return directGoalConnected ?
                           0f :
                           goalFacePenalty;
            }

            return VoxelIndexUtil.HasL1Face(goalReachableFaces, state.EntryFace) ?
                       0f :
                       goalFacePenalty;
        }

        var startState = new L1TraversalState(fromL1, L1_FACE_INSIDE);
        var searchNodes = new Dictionary<L1TraversalState, L1BestEffortNode>
        {
            [startState] = new(0, startState, 1)
        };
        var closed = new HashSet<L1TraversalState>();
        var openQ  = new PriorityQueue<L1TraversalState, float>();
        openQ.Enqueue(startState, StateHeuristic(startState));

        var bestState       = startState;
        var bestGScore      = 0f;
        var initialDistance = Vector3.Distance(fromPoint, toPoint);
        var bestDistance    = initialDistance;
        var bestPathCells   = 1;
        var lastImprovement = 0;
        var expanded        = 0;
        var maxL1Extent     = MathF.Max(l1Desc.CellSize.X, MathF.Max(l1Desc.CellSize.Y, l1Desc.CellSize.Z));
        var minProxyProgress = MathF.Max
        (
            maxL1Extent     * LONG_RANGE_L1_PROXY_MIN_PROGRESS_CELLS,
            initialDistance * LONG_RANGE_L1_PROXY_MIN_PROGRESS_RATIO
        );

        bool TryRunSearchPhase
        (
            int                          phaseBudget,
            out L1BestEffortSearchResult result
        )
        {
            Span<L1Neighbour> nbBuffer      = stackalloc L1Neighbour[6];
            var               phaseExpanded = 0;

            while (openQ.TryDequeue(out var current, out _) && phaseExpanded < phaseBudget)
            {
                if (!closed.Add(current))
                    continue;
                expanded++;
                phaseExpanded++;
                if ((expanded & 0xff) == 0)
                    cancel.ThrowIfCancellationRequested();

                var t                = current.Voxel;
                var l0Idx            = VoxelMap.DecodeIndex(ref t);
                var l1Idx            = VoxelMap.DecodeIndex(ref t);
                var l0c              = l0Desc.IndexToVoxel(l0Idx);
                var l1c              = l1Desc.IndexToVoxel(l1Idx);
                var currentNode      = searchNodes[current];
                var cg               = currentNode.GScore;
                var currentPathCells = currentNode.Depth;
                var currentPosition = current.Voxel   == fromL1 ? fromPoint
                                      : current.Voxel == toL1   ? toPoint
                                                                  : CoarseCellCenter(l0c, l1c);
                var distanceToGoal = Vector3.Distance(currentPosition, toPoint);

                if (distanceToGoal + SCORE_EPSILON < bestDistance ||
                    (MathF.Abs(distanceToGoal - bestDistance) <= SCORE_EPSILON && cg < bestGScore))
                {
                    bestState       = current;
                    bestGScore      = cg;
                    bestDistance    = distanceToGoal;
                    bestPathCells   = currentPathCells;
                    lastImprovement = expanded;
                }

                var reachedGoal = current.Voxel == toL1 &&
                                  (current.EntryFace == L1_FACE_INSIDE ?
                                       directGoalConnected :
                                       VoxelIndexUtil.HasL1Face(goalReachableFaces, current.EntryFace));

                if (reachedGoal)
                {
                    var orderedPath = ReconstructL1OrderedPath(searchNodes, current);
                    result = new([.. orderedPath], orderedPath, true, mixedGoal, expanded, 0f, totalBudget);
                    return true;
                }

                if (expanded                   >= LONG_RANGE_L1_PROXY_MIN_EXPANSIONS &&
                    expanded - lastImprovement >= LONG_RANGE_L1_PROXY_STALL_WINDOW   &&
                    (initialDistance - bestDistance >= minProxyProgress || bestPathCells >= LONG_RANGE_L1_PROXY_MIN_PATH_CELLS))
                {
                    var orderedPath = ReconstructL1OrderedPath(searchNodes, bestState);
                    result = new([.. orderedPath], orderedPath, false, mixedGoal, expanded, bestDistance, totalBudget);
                    return true;
                }

                var exitFaceMask = current.EntryFace == L1_FACE_INSIDE ?
                                       startReachableFaces :
                                       GetReachableL1FacesFromEntry(current.Voxel, current.EntryFace);
                if (exitFaceMask == 0)
                    continue;

                var nbCount = EnumerateL1Neighbours(current.Voxel, nbBuffer);

                for (var i = 0; i < nbCount; i++)
                {
                    ref readonly var n = ref nbBuffer[i];
                    if (!VoxelIndexUtil.HasL1Face(exitFaceMask, n.Dir))
                        continue;

                    var nextState = new L1TraversalState(n.Voxel, (byte)(n.Dir ^ 1));
                    if (closed.Contains(nextState))
                        continue;
                    if (!HasTraversableL1FaceTransition(current.Voxel, n.Voxel, n.Dx, n.Dy, n.Dz))
                        continue;

                    var isEmpty = Volume.IsEmpty(n.Voxel);
                    if (!isEmpty && (!mixedGoal || n.Voxel != toL1))
                        continue;

                    if (!isEmpty)
                    {
                        var entryReachableFaces = GetReachableL1FacesFromEntry(n.Voxel, nextState.EntryFace);
                        var canReachGoal        = n.Voxel == toL1 && VoxelIndexUtil.HasL1Face(goalReachableFaces, nextState.EntryFace);
                        if (entryReachableFaces == 0 && !canReachGoal)
                            continue;
                    }

                    var neighbourPosition = n.Voxel == toL1 ?
                                                toPoint :
                                                CoarseCellCenter((n.L0X, n.L0Y, n.L0Z), (n.L1X, n.L1Y, n.L1Z));
                    var edgeCost = n.Dx != 0 ? l1Desc.CellSize.X : n.Dy != 0 ? l1Desc.CellSize.Y : l1Desc.CellSize.Z;
                    var mixedPenalty = isEmpty ?
                                           0f :
                                           edgeCost * LONG_RANGE_L1_BEST_EFFORT_MIXED_CELL_PENALTY_SCALE;
                    var traversalPenalty = coarseBias.Enabled ?
                                               CalculateLongRangeLateralTraversalPenalty
                                                   (current.Voxel, currentPosition, n.Voxel, neighbourPosition, coarseBias, toPoint) :
                                               0f;
                    var tentativeG = cg + edgeCost + mixedPenalty + traversalPenalty;

                    if (searchNodes.TryGetValue(nextState, out var existingNode) && tentativeG >= existingNode.GScore)
                        continue;

                    searchNodes[nextState] = new(tentativeG, current, currentPathCells + 1);
                    openQ.Enqueue(nextState, tentativeG + StateHeuristic(nextState));
                }
            }

            result = default;
            return false;
        }

        if (TryRunSearchPhase(stepBudget, out var phaseResult))
        {
            coarseExpandedNodes += expanded;
            return phaseResult;
        }

        var goalCaptureThreshold = ResolveLongRangeL1GoalCaptureDistanceThreshold(fromPoint, toPoint);

        if (mixedGoal && expanded >= stepBudget && openQ.Count > 0 && bestDistance <= goalCaptureThreshold)
        {
            var extraBudget = ResolveLongRangeL1GoalCaptureStepBudget(bestDistance);
            totalBudget += extraBudget;
            logger.Debug($"[算路] 飞行体素粗层 best-effort 触发近终点续搜：最佳粗距离 = {bestDistance:f3}，附加预算 = {extraBudget}");

            if (TryRunSearchPhase(extraBudget, out phaseResult))
            {
                coarseExpandedNodes += expanded;
                logger.Debug($"[算路] 飞行体素粗层 best-effort 近终点续搜命中终点：总扩展节点 = {expanded}/{totalBudget}");
                return phaseResult;
            }

            logger.Debug($"[算路] 飞行体素粗层 best-effort 近终点续搜仍未达终点：总扩展节点 = {expanded}/{totalBudget}，最佳粗距离 = {bestDistance:f3}");
        }

        var bestOrderedPath = ReconstructL1OrderedPath(searchNodes, bestState);
        coarseExpandedNodes += expanded;
        return new([.. bestOrderedPath], bestOrderedPath, false, mixedGoal, expanded, bestDistance, totalBudget);
    }

    private static List<ulong> ReconstructL1OrderedPath
    (
        Dictionary<L1TraversalState, L1BestEffortNode> searchNodes,
        L1TraversalState                               endState
    )
    {
        List<ulong> path  = [];
        var         state = endState;

        while (true)
        {
            if (path.Count == 0 || path[^1] != state.Voxel)
                path.Add(state.Voxel);
            var parent = searchNodes[state].Parent;
            if (parent == state)
                break;
            state = parent;
        }

        path.Reverse();
        return path;
    }

    private HashSet<ulong>? TrySearchL1Path
    (
        ulong             fromL1,
        ulong             toL1,
        bool              mixedGoal,
        CancellationToken cancel
    )
    {
        var tGoal = toL1;
        var gL0   = VoxelMap.DecodeIndex(ref tGoal);
        var gL1   = VoxelMap.DecodeIndex(ref tGoal);
        var gL0C  = l0Desc.IndexToVoxel(gL0);
        var gL1C  = l1Desc.IndexToVoxel(gL1);

        var searchNodes = new Dictionary<ulong, L1PathNode> { [fromL1] = new(0, fromL1) };
        var closed      = new HashSet<ulong>();
        var openQ       = new PriorityQueue<ulong, float>();
        openQ.Enqueue(fromL1, 0);
        var               expanded = 0;
        Span<L1Neighbour> buffer   = stackalloc L1Neighbour[6];

        while (openQ.TryDequeue(out var current, out _) && expanded < L1_A_STAR_MAX_EXPANSIONS)
        {
            if (!closed.Add(current))
                continue;
            expanded++;
            if ((expanded & 0xff) == 0)
                cancel.ThrowIfCancellationRequested();

            if (current == toL1)
            {
                var pathSet = new HashSet<ulong>();
                var node    = toL1;

                while (true)
                {
                    pathSet.Add(node);
                    var parent = searchNodes[node].Parent;
                    if (parent == node)
                        break;
                    node = parent;
                }

                coarseExpandedNodes += expanded;
                return pathSet;
            }

            var cg = searchNodes[current].GScore;

            var count = EnumerateL1Neighbours(current, buffer);

            for (var i = 0; i < count; i++)
            {
                ref readonly var n = ref buffer[i];
                if (closed.Contains(n.Voxel))
                    continue;
                if (!HasTraversableL1FaceTransition(current, n.Voxel, n.Dx, n.Dy, n.Dz))
                    continue;
                var isEmpty = Volume.IsEmpty(n.Voxel);
                if (!isEmpty && (!mixedGoal || n.Voxel != toL1))
                    continue;

                var edgeCost   = n.Dx != 0 ? l1Desc.CellSize.X : n.Dy != 0 ? l1Desc.CellSize.Y : l1Desc.CellSize.Z;
                var tentativeG = cg + edgeCost;

                if (searchNodes.TryGetValue(n.Voxel, out var existingNode) && tentativeG >= existingNode.GScore)
                    continue;

                searchNodes[n.Voxel] = new(tentativeG, current);
                openQ.Enqueue(n.Voxel, tentativeG + H((n.L0X, n.L0Y, n.L0Z), (n.L1X, n.L1Y, n.L1Z)));
            }
        }

        coarseExpandedNodes += expanded;
        return null;

        float H
        (
            (int x, int y, int z) l0C,
            (int x, int y, int z) l1C
        )
        {
            var dx = ((l0C.x - gL0C.x) * l0Desc.CellSize.X) + ((l1C.x - gL1C.x) * l1Desc.CellSize.X);
            var dy = ((l0C.y - gL0C.y) * l0Desc.CellSize.Y) + ((l1C.y - gL1C.y) * l1Desc.CellSize.Y);
            var dz = ((l0C.z - gL0C.z) * l0Desc.CellSize.Z) + ((l1C.z - gL1C.z) * l1Desc.CellSize.Z);
            return MathF.Sqrt((dx      * dx)                + (dy               * dy) + (dz * dz));
        }
    }
}

public partial class VoxelPathfind
{
    private List<(ulong voxel, Vector3 p)> RunIntervalSearch(Vector3 from, Vector3 to, CancellationToken cancel)
    {
        lock (sync)
        {
            ResetSearchState();
            lastSearchAttempts = 1;
            var source               = LocateInterval(from);
            var destination          = LocateInterval(to);
            var requestedDestination = destination;
            var corridor             = BuildIntervalCorridor(source, from, ref destination, ref to, cancel);
            var sourceFrontier       = new PriorityQueue<IntervalKey, float>();
            var destinationFrontier  = new PriorityQueue<IntervalKey, float>();
            var sourceRecords        = new Dictionary<IntervalKey, IntervalVisit>();
            var destinationRecords   = new Dictionary<IntervalKey, IntervalVisit>();
            var sourceBounds         = IntervalBounds(source);
            var sourcePosition       = (sourceBounds.Min + sourceBounds.Max) * 0.5f;
            sourcePosition.Y = from.Y;
            var destinationBounds   = IntervalBounds(destination);
            var destinationPosition = (destinationBounds.Min + destinationBounds.Max) * 0.5f;
            destinationPosition.Y = to.Y;
            sourceRecords.Add(source, new(0, sourcePosition, source));
            destinationRecords.Add(destination, new(0, destinationPosition, destination));
            sourceFrontier.Enqueue(source, Vector3.Distance(sourcePosition,                to));
            destinationFrontier.Enqueue(destination, Vector3.Distance(destinationPosition, from));
            if (corridor.Count == 0)
                destinationFrontier.Clear();
            var best         = source;
            var bestDistance = float.PositiveInfinity;
            var bestMeet     = source;
            var bestMeetCost = float.PositiveInfinity;
            var joined       = false;

            while (sourceFrontier.Count > 0 && destinationFrontier.Count > 0)
            {
                if (joined                                                   &&
                    sourceFrontier.TryPeek(out _, out var minForwardF)       &&
                    destinationFrontier.TryPeek(out _, out var minBackwardF) &&
                    (minForwardF >= bestMeetCost || minBackwardF >= bestMeetCost))
                    break;

                var forward = sourceFrontier.Count <= destinationFrontier.Count;
                var frontier = forward ?
                                   sourceFrontier :
                                   destinationFrontier;
                var records = forward ?
                                  sourceRecords :
                                  destinationRecords;
                var opposite = forward ?
                                   destinationRecords :
                                   sourceRecords;
                var target = forward ?
                                 to :
                                 from;
                if (!frontier.TryDequeue(out var current, out var currentPriority))
                    break;

                if (joined &&
                    currentPriority >= bestMeetCost)
                    break;

                ref var visitRef = ref CollectionsMarshal.GetValueRefOrNullRef(records, current);
                if (Unsafe.IsNullRef(ref visitRef) ||
                    visitRef.Closed)
                    continue;

                visitRef.Closed = true;
                var visit = visitRef;
                visitedNodes++;
                if ((visitedNodes & 0xff) == 0)
                    cancel.ThrowIfCancellationRequested();

                var distance = Vector3.DistanceSquared(visit.Position, to);

                if (forward && distance < bestDistance)
                {
                    best         = current;
                    bestDistance = distance;
                }

                if (opposite.TryGetValue(current, out var oppositeVisit))
                {
                    var totalCost = visit.Cost + oppositeVisit.Cost + MathF.Abs(visit.Position.Y - oppositeVisit.Position.Y);

                    if (totalCost < bestMeetCost)
                    {
                        bestMeetCost = totalCost;
                        bestMeet     = current;
                        joined       = true;
                        goalReached  = destination == requestedDestination;
                    }
                }

                if (sourceRecords.Count + destinationRecords.Count >= MAX_NODE_COUNT)
                    break;

                var bounds = IntervalBounds(current);

                for (var direction = 0; direction < 6; direction++)
                {
                    var offsetX = direction switch { L1_FACE_NEG_X => -1, L1_FACE_POS_X => 1, _ => 0 };
                    var offsetZ = direction switch { L1_FACE_NEG_Z => -1, L1_FACE_POS_Z => 1, _ => 0 };
                    var offsetY = direction switch { L1_FACE_NEG_Y => -1, L1_FACE_POS_Y => 1, _ => 0 };
                    var tile    = Topology.Tiles[current.Tile];
                    var nextX   = (current.Column % tile.SizeX) + offsetX;
                    var nextZ   = (current.Column / tile.SizeX) + offsetZ;
                    var root    = l0Desc.IndexToVoxel(current.Tile);

                    if (nextX < 0)
                    {
                        root.x--;
                        nextX += tile.SizeX;
                    }
                    else if (nextX >= tile.SizeX)
                    {
                        root.x++;
                        nextX -= tile.SizeX;
                    }

                    if (nextZ < 0)
                    {
                        root.z--;
                        nextZ += tile.SizeZ;
                    }
                    else if (nextZ >= tile.SizeZ)
                    {
                        root.z++;
                        nextZ -= tile.SizeZ;
                    }

                    var reachesFace = offsetY switch
                    {
                        < 0 => tile.Runs[current.Run].Start == 0,
                        > 0 => tile.Runs[current.Run].End   == tile.SizeY,
                        _   => true
                    };
                    if (!reachesFace)
                        continue;
                    root.y += offsetY;

                    if (!l0Desc.InBounds(root))
                        continue;

                    var nextTileIndex = l0Desc.VoxelToIndex(root);
                    var nextTile      = GetTopologyTile(nextTileIndex);
                    var column        = (nextZ * nextTile.SizeX) + nextX;
                    var first = nextTile.Columns.Length == 0 ?
                                    0 :
                                    nextTile.Columns[column];
                    var end = nextTile.Columns.Length == 0 ?
                                  nextTile.Runs.Length :
                                  nextTile.Columns[column + 1];

                    for (var run = first; run < end; run++)
                    {
                        if (!corridor.Contains(new(nextTileIndex, nextTile.Runs[run].Component)))
                            continue;

                        var next       = new IntervalKey(nextTileIndex, column, run);
                        var nextBounds = IntervalBounds(next);
                        var minY       = MathF.Max(bounds.Min.Y, nextBounds.Min.Y);
                        var maxY       = MathF.Min(bounds.Max.Y, nextBounds.Max.Y);
                        var connected = offsetY switch
                        {
                            < 0 => nextTile.Runs[run].End   == nextTile.SizeY,
                            > 0 => nextTile.Runs[run].Start == 0,
                            _   => minY                     < maxY
                        };
                        if (!connected)
                            continue;

                        var position = (nextBounds.Min + nextBounds.Max) * 0.5f;
                        var margin   = l2Desc.CellSize.Y                 * 0.25f;
                        var clampMinY = (offsetY == 0 ?
                                             minY :
                                             nextBounds.Min.Y) +
                                        margin;
                        var clampMaxY = (offsetY == 0 ?
                                             maxY :
                                             nextBounds.Max.Y) -
                                        margin;
                        var stepXZ   = Vector2.Distance(new(position.X, position.Z),             new(visit.Position.X, visit.Position.Z));
                        var remXZ    = Vector2.Distance(new(visit.Position.X, visit.Position.Z), new(target.X, target.Z));
                        var targetDy = target.Y - visit.Position.Y;
                        var desiredDy = remXZ > stepXZ && stepXZ > 0 ?
                                            Math.Clamp(targetDy * (stepXZ / remXZ), -stepXZ, stepXZ) :
                                            targetDy;
                        var desiredY = visit.Position.Y + desiredDy;
                        position.Y = clampMinY <= clampMaxY ?
                                         Math.Clamp(desiredY, clampMinY, clampMaxY) :
                                         (clampMinY + clampMaxY) * 0.5f;

                        var cost = visit.Cost + Vector3.Distance(position, visit.Position);

                        if (joined &&
                            cost + Vector3.Distance(position, target) >= bestMeetCost)
                            continue;

                        if (records.TryGetValue(next, out var previous) &&
                            previous.Cost <= cost)
                            continue;

                        records[next] = new(cost, position, current);
                        frontier.Enqueue(next, cost + Vector3.Distance(position, target));

                        if (opposite.TryGetValue(next, out var oppositeNextVisit))
                        {
                            var totalCost = cost + oppositeNextVisit.Cost + MathF.Abs(position.Y - oppositeNextVisit.Position.Y);

                            if (totalCost < bestMeetCost)
                            {
                                bestMeetCost = totalCost;
                                bestMeet     = next;
                                joined       = true;
                                goalReached  = destination == requestedDestination;
                            }
                        }
                    }
                }

                peakOpenListSize = Math.Max(peakOpenListSize, sourceFrontier.Count + destinationFrontier.Count);
            }

            if (joined)
                best = bestMeet;

            generatedNodes = sourceRecords.Count + destinationRecords.Count;
            if (goalReached)
                lastTermination = VolumeSearchTermination.ReachedGoal;
            else if (joined || sourceFrontier.Count == 0 || destinationFrontier.Count == 0)
                lastTermination = VolumeSearchTermination.SearchExhausted;
            else
                lastTermination = VolumeSearchTermination.StepBudgetReached;
            var positions = BuildIntervalBranch(sourceRecords, best);
            positions.Add(from);
            positions.Reverse();

            if (joined)
            {
                positions.AddRange(BuildIntervalBranch(destinationRecords, best));
                positions.Add(to);
            }

            List<(ulong voxel, Vector3 p)> path = new(positions.Count);
            foreach (var position in positions)
                path.Add((Volume.FindLeafVoxel(position).voxel, position));
            logger.Debug($"[算路] 飞行体素双向区间搜索完成：访问区间 = {visitedNodes}，生成区间 = {generatedNodes}，到达终点 = {goalReached}");
            return path;
        }
    }

    private HashSet<VoxelTopologyIndex.TopologyRegion> BuildIntervalCorridor
    (
        IntervalKey       source,
        Vector3           sourcePoint,
        ref IntervalKey   destination,
        ref Vector3       target,
        CancellationToken cancel
    )
    {
        var first    = new VoxelTopologyIndex.TopologyRegion(source.Tile,      Topology.Tiles[source.Tile].Runs[source.Run].Component);
        var last     = new VoxelTopologyIndex.TopologyRegion(destination.Tile, Topology.Tiles[destination.Tile].Runs[destination.Run].Component);
        var frontier = new PriorityQueue<VoxelTopologyIndex.TopologyRegion, float>();
        var parents  = new Dictionary<VoxelTopologyIndex.TopologyRegion, VoxelTopologyIndex.TopologyRegion> { [first] = first };
        var costs    = new Dictionary<VoxelTopologyIndex.TopologyRegion, float> { [first]                             = 0 };
        var anchors  = new Dictionary<VoxelTopologyIndex.TopologyRegion, Vector3> { [first]                           = sourcePoint };
        var closed   = new HashSet<VoxelTopologyIndex.TopologyRegion>();
        frontier.Enqueue(first, Vector3.Distance(sourcePoint, target));

        while (frontier.TryDequeue(out var current, out _))
        {
            if (!closed.Add(current))
                continue;

            cancel.ThrowIfCancellationRequested();
            coarseExpandedNodes++;

            if (current == last)
                break;

            var currentAnchor = anchors[current];

            foreach (var neighbour in GetTopologyNeighbours(current))
            {
                if (closed.Contains(neighbour))
                    continue;

                var other      = Topology.Tiles[neighbour.Tile].Regions[neighbour.Component];
                var nextAnchor = Vector3.Clamp(currentAnchor, other.Min, other.Max);
                var cost       = costs[current] + Vector3.Distance(currentAnchor, nextAnchor);
                if (costs.TryGetValue(neighbour, out var previous) &&
                    previous <= cost)
                    continue;

                costs[neighbour]   = cost;
                parents[neighbour] = current;
                anchors[neighbour] = nextAnchor;
                frontier.Enqueue(neighbour, cost + Vector3.Distance(nextAnchor, target));
            }
        }

        if (!closed.Contains(last))
        {
            var bounds      = IntervalBounds(source);
            var seedPoint   = (bounds.Min + bounds.Max) * 0.5f;
            var sourceVoxel = Volume.FindLeafVoxel(seedPoint).voxel;
            var extent      = Vector3.Max(Vector3.Abs(Volume.BoundsMin - target), Vector3.Abs(Volume.BoundsMax - target));
            var nearest     = FindNearestConnectedPoint(sourceVoxel, target, extent, closed);
            if (!nearest.HasValue)
                return [];

            logger.Debug($"[算路] 飞行终点与起点不连通：最近可达终点 = {nearest.Value:f3}，距请求终点 = {Vector3.Distance(nearest.Value, target):f3}，可达连通分量 = {closed.Count}");
            target      = nearest.Value;
            destination = LocateInterval(target);
            last        = new(destination.Tile, Topology.Tiles[destination.Tile].Runs[destination.Run].Component);
        }

        HashSet<VoxelTopologyIndex.TopologyRegion> spine = [last];

        while (last != first)
        {
            last = parents[last];
            spine.Add(last);
        }

        var corridor = new HashSet<VoxelTopologyIndex.TopologyRegion>(spine);
        foreach (var region in spine)
            corridor.UnionWith(GetTopologyNeighbours(region));

        return corridor;
    }

    private static List<Vector3> BuildIntervalBranch(Dictionary<IntervalKey, IntervalVisit> records, IntervalKey current)
    {
        List<Vector3> positions = [];

        while (true)
        {
            var visit = records[current];
            positions.Add(visit.Position);
            if (visit.Parent == current)
                return positions;

            var departure = records[visit.Parent].Position;
            departure.Y = visit.Position.Y;
            if (Vector2.DistanceSquared(new(departure.X, departure.Z), new(visit.Position.X, visit.Position.Z)) > 0)
                positions.Add(departure);
            current = visit.Parent;
        }
    }

    private IntervalKey LocateInterval(Vector3 point)
    {
        var root   = l0Desc.VoxelToIndex(Volume.WorldToRootVoxel(point));
        var tile   = GetTopologyTile(root);
        var cell   = (point - tile.Min) * l2Desc.InvCellSize;
        var column = ((int)cell.Z * tile.SizeX) + (int)cell.X;
        var first = tile.Columns.Length == 0 ?
                        0 :
                        tile.Columns[column];
        var end = tile.Columns.Length == 0 ?
                      tile.Runs.Length :
                      tile.Columns[column + 1];
        for (var run = first; run < end; run++)
            if (cell.Y >= tile.Runs[run].Start && cell.Y < tile.Runs[run].End)
                return new(root, column, run);

        throw new InvalidOperationException("路径端点未包含在空体素区间中");
    }

    private (Vector3 Min, Vector3 Max) IntervalBounds(IntervalKey key)
    {
        var tile  = Topology.Tiles[key.Tile];
        var run   = tile.Runs[key.Run];
        var cellX = key.Column % tile.SizeX;
        var cellZ = key.Column / tile.SizeX;
        return (tile.Min    + (new Vector3(cellX,     run.Start, cellZ)     * l2Desc.CellSize),
                   tile.Min + (new Vector3(cellX + 1, run.End,   cellZ + 1) * l2Desc.CellSize));
    }

    private readonly record struct IntervalKey
    (
        ushort Tile,
        int    Column,
        int    Run
    );

    private struct IntervalVisit
    (
        float       cost,
        Vector3     position,
        IntervalKey parent
    )
    {
        public float       Cost     = cost;
        public Vector3     Position = position;
        public IntervalKey Parent   = parent;
        public bool        Closed;
    }
}
