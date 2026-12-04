using System.Diagnostics;
using System.Numerics;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Navigation.Flight.Models;
using vnavmesh.Core.Navigation.Flight.Utils;
using System.Runtime.CompilerServices;

namespace vnavmesh.Core.Navigation.Flight;

public partial class VoxelPathfind
{
    private void Start
    (
        ulong   fromVoxel,
        ulong   toVoxel,
        Vector3 fromPos,
        Vector3 toPos
    )
    {
        if (fromVoxel == VoxelMap.INVALID_VOXEL || toVoxel == VoxelMap.INVALID_VOXEL)
        {
            logger.Error($"输入体素非法：{fromVoxel:X} -> {toVoxel:X}");
            return;
        }

        goalVoxel = toVoxel;
        goalPos   = toPos;

        nodes.Add
        (
            new()
            {
                GScore        = 0,
                HScore        = HeuristicDistance(fromPos, fromVoxel),
                Voxel         = fromVoxel,
                ParentIndex   = 0,
                OpenHeapIndex = -1,
                Closed        = false,
                Position      = fromPos
            }
        );
        nodeLookup.SetOrUpdate(fromVoxel, 0);
        generatedNodes                      = 1;
        guidedCorridorInitialGoalDistance   = Vector3.Distance(fromPos, toPos);
        guidedCorridorInitialAboveGoal      = MathF.Max(fromPos.Y - toPos.Y, 0f);
        guidedCorridorLastProgressDistance  = guidedCorridorInitialGoalDistance;
        guidedCorridorLastProgressAboveGoal = guidedCorridorInitialAboveGoal;
        guidedCorridorLastProgressVisited   = 0;
        AddToOpen(0);
    }

    private VolumeSearchTermination Execute
    (
        CancellationToken cancel,
        int               maxSteps = DEFAULT_MAX_SEARCH_STEPS
    )
    {
        for (var i = 0; i < maxSteps; ++i)
        {
            if (nodes.Count >= MAX_NODE_COUNT)
                return VolumeSearchTermination.StepBudgetReached;

            if (!ExecuteStep())
            {
                return goalReached ?
                           VolumeSearchTermination.ReachedGoal :
                           VolumeSearchTermination.SearchExhausted;
            }

            if (ShouldAbortGuidedCorridorEarly())
                return VolumeSearchTermination.SearchExhausted;

            if ((i & 0xff) == 0)
            {
                cancel.ThrowIfCancellationRequested();

                if (ShouldAbortSearchOnTimeout())
                    return VolumeSearchTermination.StepBudgetReached;
            }
        }

        return VolumeSearchTermination.StepBudgetReached;
    }

    private bool ShouldAbortGuidedCorridorEarly()
    {
        if (!useGuidedCorridor                                      ||
            goalReached                                             ||
            visitedNodes  < GUIDED_CORRIDOR_EARLY_ABORT_MIN_VISITED ||
            bestNodeIndex < 0                                       ||
            bestNodeIndex >= nodes.Count)
            return false;

        var bestNode      = NodeSpan[bestNodeIndex];
        var bestDistance  = bestNode.HScore;
        var bestAboveGoal = MathF.Max(bestNode.Position.Y - goalPos.Y, 0f);

        var horizontalProgressThreshold = MathF.Max
        (
            GUIDED_CORRIDOR_EARLY_ABORT_PROGRESS_MIN_DISTANCE,
            guidedCorridorInitialGoalDistance * GUIDED_CORRIDOR_EARLY_ABORT_PROGRESS_RATIO
        );
        var verticalProgressThreshold = MathF.Max
        (
            l2Desc.CellSize.Y * GUIDED_CORRIDOR_EARLY_ABORT_VERTICAL_PROGRESS_LEAF_CELLS,
            GUIDED_CORRIDOR_EARLY_ABORT_VERTICAL_PROGRESS_MIN_DISTANCE
        );

        var horizontalProgress = guidedCorridorLastProgressDistance  - bestDistance;
        var verticalProgress   = guidedCorridorLastProgressAboveGoal - bestAboveGoal;

        if (horizontalProgress >= horizontalProgressThreshold || verticalProgress >= verticalProgressThreshold)
        {
            guidedCorridorLastProgressDistance  = bestDistance;
            guidedCorridorLastProgressAboveGoal = bestAboveGoal;
            guidedCorridorLastProgressVisited   = visitedNodes;
            return false;
        }

        if (bestDistance <= guidedCorridorInitialGoalDistance * GUIDED_CORRIDOR_EARLY_ABORT_SUFFICIENT_PROGRESS_RATIO)
            return false;

        if (visitedNodes < GUIDED_CORRIDOR_EARLY_ABORT_HARD_VISITED_THRESHOLD)
            return false;

        if (visitedNodes - guidedCorridorLastProgressVisited < GUIDED_CORRIDOR_EARLY_ABORT_STALL_WINDOW)
            return false;

        guidedCorridorEarlyAbortTriggered = true;
        return true;
    }

    // 终点被体积图隔离时，搜索会一路穷尽可达空间；这里在长时间没能更靠近目标时收手
    private bool ShouldAbortSearchOnTimeout()
    {
        var now = Stopwatch.GetTimestamp();

        if (bestNodeIndex >= 0 && bestNodeIndex < nodes.Count)
        {
            var bestDistance = NodeSpan[bestNodeIndex].HScore;

            if (bestDistance < progressBestDistance - QUERY_PROGRESS_MIN_IMPROVEMENT)
            {
                progressBestDistance = bestDistance;
                progressTimestamp    = now;
            }
        }

        return Stopwatch.GetElapsedTime(progressTimestamp, now).TotalSeconds > QUERY_STALL_TIMEOUT_SECONDS;
    }

    private List<(ulong voxel, Vector3 p)> RunSearchAttempt
    (
        ulong                 fromVoxel,
        ulong                 toVoxel,
        Vector3               fromPos,
        Vector3               toPos,
        bool                  returnIntermediatePoints,
        int                   maxSteps,
        CancellationToken     cancel,
        GuidedSearchCorridor? corridor                    = null,
        float?                heuristicWeightOverride     = null,
        LongRangeLateralBias  lateralBias                 = default,
        bool                  disableAncestorLookBack     = false,
        bool?                 allowCoarseSteppingOverride = null
    )
    {
        ResetSearchState();
        longRangeLateralBias  = lateralBias;
        allowCoarseL1Stepping = allowCoarseSteppingOverride ?? maxSteps > RAYCAST_SEARCH_STEP_BUDGET;
        allowAncestorLookBack = !disableAncestorLookBack;
        useGuidedCorridor     = corridor.HasValue;
        guidedCorridor        = corridor.GetValueOrDefault();
        heuristicWeight       = heuristicWeightOverride ?? SHORT_RANGE_HEURISTIC_WEIGHT;
        lastSearchAttempts    = 1;
        Start(fromVoxel, toVoxel, fromPos, toPos);
        lastTermination = Execute(cancel, maxSteps);
        return BuildPathToVisitedNode(bestNodeIndex, returnIntermediatePoints);
    }

    private bool TryConnectGoal
    (
        int currentIndex
    )
    {
        var     nodeSpan = NodeSpan;
        ref var current  = ref nodeSpan[currentIndex];
        if (current.HScore > goalVisibilityProbeDistance)
            return false;
        if (!TryLineOfSight(currentIndex, goalVoxel, goalPos))
            return false;

        var goalScore = current.GScore + Vector3.Distance(current.Position, goalPos);
        var goalIndex = GetOrCreateNode(goalVoxel, currentIndex);
        nodeSpan = NodeSpan;
        ref var goal = ref nodeSpan[goalIndex];
        if (goal.Closed || goalScore + SCORE_EPSILON >= goal.GScore)
            return false;

        goal.GScore      = goalScore;
        goal.HScore      = 0;
        goal.ParentIndex = currentIndex;
        goal.Position    = goalPos;

        unchecked
        {
            ++goal.Revision;
        }

        bestNodeIndex = goalIndex;
        goalReached   = true;
        return true;
    }

    public bool ExecuteStep()
    {
        if (openList.Count == 0)
            return false;

        var     currentIndex = PopMinOpen();
        var     nodeSpan     = NodeSpan;
        ref var current      = ref nodeSpan[currentIndex];
        current.Closed = true;
        ++visitedNodes;
        UpdateBestNode(currentIndex);

        if (current.Voxel == goalVoxel)
        {
            bestNodeIndex = currentIndex;
            goalReached   = true;
            return false;
        }

        if (TryConnectGoal(currentIndex))
            return false;

        var savedCoarseStepping = allowCoarseL1Stepping;
        if (allowCoarseL1Stepping && current.HScore <= goalVisibilityProbeDistance)
            allowCoarseL1Stepping = false;

        var neighbours = CollectNeighbours(current.Voxel);

        allowCoarseL1Stepping = savedCoarseStepping;

        if (neighbours.Count >= RAYCAST_PARALLEL_NEIGHBOUR_THRESHOLD && Environment.ProcessorCount > 1)
        {
            if (parallelEvaluationBuffer.Length < neighbours.Count)
                parallelEvaluationBuffer = new VolumeNeighbourEvaluation?[neighbours.Count];
            else
                Array.Clear(parallelEvaluationBuffer, 0, neighbours.Count);

            var evaluations = parallelEvaluationBuffer;
            Parallel.For
            (
                0,
                neighbours.Count,
                parallelOptions,
                i =>
                {
                    if (TryGetBestCandidate(currentIndex, neighbours[i], out var bestParentIndex, out var bestPosition, out var bestScore))
                        evaluations[i] = new(neighbours[i], bestParentIndex, bestPosition, bestScore);
                }
            );

            for (var i = 0; i < neighbours.Count; ++i)
                if (evaluations[i] is { } resolved)
                    ApplyNeighbourEvaluation(resolved);
        }
        else
        {
            foreach (var neighbourVoxel in neighbours)
            {
                if (!TryGetBestCandidate(currentIndex, neighbourVoxel, out var bestParentIndex, out var bestPosition, out var bestScore))
                    continue;

                ApplyNeighbourEvaluation(new(neighbourVoxel, bestParentIndex, bestPosition, bestScore));
            }
        }

        return true;
    }

    private void BeginQuery()
    {
        completedVisitedNodes      = 0;
        completedGeneratedNodes    = 0;
        completedLineOfSightChecks = 0;
        completedLineOfSightHits   = 0;
        completedPeakOpenListSize  = 0;
        completedSearchAttempts    = 0;
        coarseExpandedNodes        = 0;
        ResetSearchState(false);
        pathLoSCache.Clear();
        clearanceCache.Clear();
    }

    private void ResetSearchState
    (
        bool commitTelemetry = true
    )
    {
        if (commitTelemetry)
        {
            completedVisitedNodes      += visitedNodes;
            completedGeneratedNodes    += generatedNodes;
            completedLineOfSightChecks += lineOfSightChecks;
            completedLineOfSightHits   += lineOfSightHits;
            completedPeakOpenListSize  =  Math.Max(completedPeakOpenListSize, peakOpenListSize);
            completedSearchAttempts    += lastSearchAttempts;
        }

        nodes.Clear();
        nodeLookup.Clear();
        openList.Clear();
        TrimCachesIfNeeded();
        bestNodeIndex                       = 0;
        goalReached                         = false;
        visitedNodes                        = 0;
        generatedNodes                      = 0;
        lineOfSightChecks                   = 0;
        lineOfSightHits                     = 0;
        peakOpenListSize                    = 0;
        heuristicWeight                     = 1;
        allowAncestorLookBack               = true;
        useGuidedCorridor                   = false;
        guidedCorridor                      = default;
        longRangeLateralBias                = default;
        guidedCorridorEarlyAbortTriggered   = false;
        lastTermination                     = VolumeSearchTermination.SearchExhausted;
        lastSearchAttempts                  = 0;
        guidedCorridorInitialAboveGoal      = 0;
        guidedCorridorInitialGoalDistance   = 0;
        guidedCorridorLastProgressAboveGoal = 0;
        guidedCorridorLastProgressDistance  = 0;
        guidedCorridorLastProgressVisited   = 0;
    }

    private void TrimCachesIfNeeded()
    {
        lock (cacheLock)
        {
            if (voxelWallMaskCache.Count > WALL_MASK_CACHE_MAX_SIZE)
                voxelWallMaskCache.Clear();
            if (verifiedDownwardOpeningCache.Count > VERTICAL_ACCESS_CACHE_MAX_SIZE)
                verifiedDownwardOpeningCache.Clear();
            if (verifiedTopEntryCache.Count > VERTICAL_ACCESS_CACHE_MAX_SIZE)
                verifiedTopEntryCache.Clear();
            if (l1FaceConnectivityCache.Count > L1_FACE_CACHE_MAX_SIZE)
                l1FaceConnectivityCache.Clear();
            if (l1FaceTransitionCache.Count > L1_FACE_TRANSITION_CACHE_MAX_SIZE)
                l1FaceTransitionCache.Clear();
        }

        var totalVisibility = 0;

        for (var i = 0; i < VISIBILITY_CACHE_STRIPES; ++i)
            lock (visibilityLocks[i])
            {
                totalVisibility += visibilityCaches[i].Count;
            }

        if (totalVisibility > VISIBILITY_CACHE_MAX_SIZE)
            ClearVisibilityCaches();
    }

    private void ClearVisibilityCaches()
    {
        for (var i = 0; i < VISIBILITY_CACHE_STRIPES; ++i)
            lock (visibilityLocks[i])
            {
                visibilityCaches[i].Clear();
            }
    }

    private void RetainClosedSetKnowledge()
    {
        previouslyVisitedVoxels ??= new(Math.Min(nodeLookup.Count, MAX_PREVIOUSLY_VISITED));
        if (previouslyVisitedVoxels.Count >= MAX_PREVIOUSLY_VISITED)
            return;

        var nodeSpan   = NodeSpan;
        var enumerator = nodeLookup.GetClosedEnumerator(nodeSpan);

        while (enumerator.MoveNext())
        {
            previouslyVisitedVoxels.Add(enumerator.Current);
            if (previouslyVisitedVoxels.Count >= MAX_PREVIOUSLY_VISITED)
                break;
        }
    }

    internal void ReleaseRetainedState()
    {
        ResetSearchState(false);
        neighbourScratch.Clear();
        neighbourScratch.TrimExcess();
        nodes.TrimExcess();
        nodeLookup.TrimExcess();
        openList.TrimExcess();
        l1PathSet                = null;
        l0PathSet                = null;
        l1CorridorDistance       = null;
        l0CorridorDistance       = null;
        l1DistanceField          = null;
        l0DistanceField          = null;
        l1FloodFillVisited       = null;
        l1BfsQueue               = null;
        parallelEvaluationBuffer = [];
        ClearVisibilityCaches();

        lock (cacheLock)
        {
            voxelWallMaskCache.Clear();
            verifiedDownwardOpeningCache.Clear();
            verifiedTopEntryCache.Clear();
            l1FaceConnectivityCache.Clear();
            l1FaceTransitionCache.Clear();
            pathLoSCache.Clear();
            clearanceCache.Clear();
        }

        lock (sync)
        {
            regionByTile.Clear();
            regionCells.Clear();
            regionFaces.Clear();
        }

        Topology.Clear();
    }

    private bool TryBuildDirectPath
    (
        ulong                              fromVoxel,
        ulong                              toVoxel,
        Vector3                            fromPos,
        Vector3                            toPos,
        out List<(ulong voxel, Vector3 p)> path
    )
    {
        if (!TryLineOfSight(fromVoxel, fromPos, toVoxel, toPos))
        {
            path = [];
            return false;
        }

        goalVoxel          = toVoxel;
        goalPos            = toPos;
        bestNodeIndex      = 0;
        goalReached        = true;
        visitedNodes       = Math.Max(visitedNodes,   1);
        generatedNodes     = Math.Max(generatedNodes, 1);
        lastTermination    = VolumeSearchTermination.ReachedGoal;
        lastSearchAttempts = Math.Max(lastSearchAttempts, 1);
        path               = [(toVoxel, toPos)];
        return true;
    }

    private bool ShouldUseShortRangeExploratoryHeuristic
    (
        Vector3 fromPos,
        Vector3 toPos
    )
    {
        var leafHorizontalSize = MathF.Max(l2Desc.CellSize.X, l2Desc.CellSize.Z);
        var leafVerticalSize   = l2Desc.CellSize.Y;
        var horizontalDistance = VoxelMathUtil.HorizontalDistanceXZ(fromPos, toPos);
        var verticalDrop       = fromPos.Y - toPos.Y;
        var minHorizontal      = MathF.Max(leafHorizontalSize * SHORT_RANGE_EXPLORATION_MIN_HORIZONTAL_LEAF_CELLS, SHORT_RANGE_EXPLORATION_MIN_HORIZONTAL_DISTANCE);
        var minDrop            = MathF.Max(leafVerticalSize   * SHORT_RANGE_EXPLORATION_MIN_DROP_LEAF_CELLS,       SHORT_RANGE_EXPLORATION_MIN_DROP_DISTANCE);
        return horizontalDistance >= minHorizontal && verticalDrop >= minDrop;
    }

    private int ResolveShortRangeFastSearchStepBudget
    (
        float distance
    )
    {
        var minLeafExtent = MathF.Min(l2Desc.CellSize.X, MathF.Min(l2Desc.CellSize.Y, l2Desc.CellSize.Z));
        var leafCells     = distance / MathF.Max(minLeafExtent, SCORE_EPSILON);
        var budget        = SHORT_RANGE_FAST_SEARCH_BASE_STEP_BUDGET + (int)(leafCells * SHORT_RANGE_FAST_SEARCH_STEP_BUDGET_PER_LEAF_CELL);
        return Math.Min(budget, SHORT_RANGE_FAST_SEARCH_MAX_STEP_BUDGET);
    }
}

public partial class VoxelPathfind
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private float TotalScore
    (
        float gScore,
        float hScore
    ) => gScore + (hScore * heuristicWeight);

    private void UpdateBestNode
    (
        int nodeIndex
    )
    {
        if (nodes.Count == 0 || IsBetterBestNode(nodeIndex, bestNodeIndex))
            bestNodeIndex = nodeIndex;
    }

    private bool IsBetterBestNode
    (
        int candidateIndex,
        int currentIndex
    )
    {
        var     nodeSpan  = NodeSpan;
        ref var candidate = ref nodeSpan[candidateIndex];
        ref var current   = ref nodeSpan[currentIndex];

        var candidateH = candidate.HScore;
        var currentH   = current.HScore;

        if (candidateH + bestNodeRelativeHTolerance < currentH)
            return true;
        if (currentH + bestNodeRelativeHTolerance < candidateH)
            return false;

        return candidate.GScore + SCORE_EPSILON < current.GScore;
    }

    private void AddToOpen
    (
        int nodeIndex
    )
    {
        ref var node = ref NodeSpan[nodeIndex];

        if (node.OpenHeapIndex < 0)
        {
            node.OpenHeapIndex = openList.Count;
            openList.Add(nodeIndex);
            if (openList.Count > peakOpenListSize)
                peakOpenListSize = openList.Count;
        }

        PercolateUp(node.OpenHeapIndex);
    }

    private int PopMinOpen()
    {
        var nodeSpan  = NodeSpan;
        var nodeIndex = openList[0];
        openList[0] = openList[^1];
        openList.RemoveAt(openList.Count - 1);
        nodeSpan[nodeIndex].OpenHeapIndex = -1;

        if (openList.Count > 0)
        {
            nodeSpan[openList[0]].OpenHeapIndex = 0;
            PercolateDown(0);
        }

        return nodeIndex;
    }

    private void PercolateUp
    (
        int heapIndex
    )
    {
        var nodeSpan  = NodeSpan;
        var nodeIndex = openList[heapIndex];
        var parent    = (heapIndex - 1) >> 2;

        while (heapIndex > 0 && HeapLess(ref nodeSpan[nodeIndex], ref nodeSpan[openList[parent]]))
        {
            openList[heapIndex]                         = openList[parent];
            nodeSpan[openList[heapIndex]].OpenHeapIndex = heapIndex;
            heapIndex                                   = parent;
            parent                                      = (heapIndex - 1) >> 2;
        }

        openList[heapIndex]               = nodeIndex;
        nodeSpan[nodeIndex].OpenHeapIndex = heapIndex;
    }

    private void PercolateDown
    (
        int heapIndex
    )
    {
        var nodeSpan  = NodeSpan;
        var nodeIndex = openList[heapIndex];
        var maxSize   = openList.Count;

        while (true)
        {
            var firstChild = (heapIndex << 2) + 1;
            if (firstChild >= maxSize)
                break;

            var bestChild = firstChild;
            var lastChild = Math.Min(firstChild + 4, maxSize);
            for (var c = firstChild + 1; c < lastChild; ++c)
                if (HeapLess(ref nodeSpan[openList[c]], ref nodeSpan[openList[bestChild]]))
                    bestChild = c;

            if (!HeapLess(ref nodeSpan[openList[bestChild]], ref nodeSpan[nodeIndex]))
                break;

            openList[heapIndex]                         = openList[bestChild];
            nodeSpan[openList[heapIndex]].OpenHeapIndex = heapIndex;
            heapIndex                                   = bestChild;
        }

        openList[heapIndex]               = nodeIndex;
        nodeSpan[nodeIndex].OpenHeapIndex = heapIndex;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool HeapLess
    (
        ref VolumePathfindNode left,
        ref VolumePathfindNode right
    )
    {
        var leftF  = TotalScore(left.GScore,  left.HScore);
        var rightF = TotalScore(right.GScore, right.HScore);
        if (leftF + SCORE_EPSILON < rightF)
            return true;
        if (rightF + SCORE_EPSILON < leftF)
            return false;
        if (left.HScore + SCORE_EPSILON < right.HScore)
            return true;
        if (right.HScore + SCORE_EPSILON < left.HScore)
            return false;
        return left.GScore > right.GScore;
    }
}

public partial class VoxelPathfind
{
    internal List<ulong> CollectNeighbours
    (
        ulong voxel
    )
    {
        neighbourScratch.Clear();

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

        CollectDirection(l0Index, l1Index, l2Index, l0Coords, l1Coords, l2Coords, 0,  -1, 0);
        CollectDirection(l0Index, l1Index, l2Index, l0Coords, l1Coords, l2Coords, 0,  +1, 0);
        CollectDirection(l0Index, l1Index, l2Index, l0Coords, l1Coords, l2Coords, -1, 0,  0);
        CollectDirection(l0Index, l1Index, l2Index, l0Coords, l1Coords, l2Coords, +1, 0,  0);
        CollectDirection(l0Index, l1Index, l2Index, l0Coords, l1Coords, l2Coords, 0,  0,  -1);
        CollectDirection(l0Index, l1Index, l2Index, l0Coords, l1Coords, l2Coords, 0,  0,  +1);

        return neighbourScratch;
    }

    private void CollectDirection
    (
        ushort                l0Index,
        ushort                l1Index,
        ushort                l2Index,
        (int x, int y, int z) l0Coords,
        (int x, int y, int z) l1Coords,
        (int x, int y, int z) l2Coords,
        int                   dx,
        int                   dy,
        int                   dz
    )
    {
        if (TryAddPreferredCoarseNeighbour(l0Index, l1Index, l0Coords, l1Coords, dx, dy, dz))
            return;

        if (allowCoarseL1Stepping && !longRangeLateralBias.Enabled && l1Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l1Neighbour = (l1Coords.x + dx, l1Coords.y + dy, l1Coords.z + dz);

            if (l1Desc.InBounds(l1Neighbour))
            {
                var l1NeighbourVoxel = VoxelMap.EncodeIndex(l1Desc.VoxelToIndex(l1Neighbour));
                l1NeighbourVoxel = VoxelMap.EncodeIndex(l0Index, l1NeighbourVoxel);

                if (Volume.IsEmpty(l1NeighbourVoxel))
                    AddNeighbourIfEmpty(l1NeighbourVoxel);
            }
            else
            {
                var coarseL0Neighbour = (l0Coords.x + dx, l0Coords.y + dy, l0Coords.z + dz);

                if (l0Desc.InBounds(coarseL0Neighbour))
                {
                    var coarseL0NeighbourVoxel = VoxelMap.EncodeIndex(l0Desc.VoxelToIndex(coarseL0Neighbour));

                    if (Volume.IsEmpty(coarseL0NeighbourVoxel))
                        AddNeighbourIfEmpty(coarseL0NeighbourVoxel);
                    else
                    {
                        var l1X          = dx == 0 ? l1Coords.x : dx > 0 ? 0 : l1Desc.NumCellsX - 1;
                        var l1Y          = dy == 0 ? l1Coords.y : dy > 0 ? 0 : l1Desc.NumCellsY - 1;
                        var l1Z          = dz == 0 ? l1Coords.z : dz > 0 ? 0 : l1Desc.NumCellsZ - 1;
                        var crossL1Voxel = VoxelMap.EncodeSubIndex(coarseL0NeighbourVoxel, l1Desc.VoxelToIndex(l1X, l1Y, l1Z), 1);

                        if (Volume.IsEmpty(crossL1Voxel))
                            AddNeighbourIfEmpty(crossL1Voxel);
                    }
                }
            }
        }

        if (!longRangeLateralBias.Enabled && l2Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l2Neighbour = (l2Coords.x + dx, l2Coords.y + dy, l2Coords.z + dz);

            if (l2Desc.InBounds(l2Neighbour))
            {
                var neighbourVoxel = VoxelMap.EncodeIndex(l2Desc.VoxelToIndex(l2Neighbour));
                neighbourVoxel = VoxelMap.EncodeIndex(l1Index, neighbourVoxel);
                neighbourVoxel = VoxelMap.EncodeIndex(l0Index, neighbourVoxel);
                AddNeighbourIfEmpty(neighbourVoxel);
                return;
            }
        }

        if (l1Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l1Neighbour = (l1Coords.x + dx, l1Coords.y + dy, l1Coords.z + dz);

            if (l1Desc.InBounds(l1Neighbour))
            {
                var neighbourVoxel = VoxelMap.EncodeIndex(l1Desc.VoxelToIndex(l1Neighbour));
                neighbourVoxel = VoxelMap.EncodeIndex(l0Index, neighbourVoxel);

                if (Volume.IsEmpty(neighbourVoxel)) AddNeighbourIfEmpty(neighbourVoxel);
                else
                {
                    switch (longRangeLateralBias.Enabled)
                    {
                        case false when l2Index != VoxelMap.INDEX_LEVEL_MASK:
                        {
                            var l2X              = dx == 0 ? l2Coords.x : dx > 0 ? 0 : l2Desc.NumCellsX - 1;
                            var l2Y              = dy == 0 ? l2Coords.y : dy > 0 ? 0 : l2Desc.NumCellsY - 1;
                            var l2Z              = dz == 0 ? l2Coords.z : dz > 0 ? 0 : l2Desc.NumCellsZ - 1;
                            var l2NeighbourVoxel = VoxelMap.EncodeSubIndex(neighbourVoxel, l2Desc.VoxelToIndex(l2X, l2Y, l2Z), 2);
                            AddNeighbourIfEmpty(l2NeighbourVoxel);
                            break;
                        }
                        case false:
                            CollectBorder(neighbourVoxel, l2Desc, 2, dx, dy, dz);
                            break;
                    }
                }

                return;
            }
        }

        var l0Neighbour = (l0Coords.x + dx, l0Coords.y + dy, l0Coords.z + dz);
        if (!l0Desc.InBounds(l0Neighbour))
            return;

        var l0NeighbourVoxel = VoxelMap.EncodeIndex(l0Desc.VoxelToIndex(l0Neighbour));

        if (Volume.IsEmpty(l0NeighbourVoxel))
        {
            AddNeighbourIfEmpty(l0NeighbourVoxel);
            return;
        }

        if (l1Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l1X              = dx == 0 ? l1Coords.x : dx > 0 ? 0 : l1Desc.NumCellsX - 1;
            var l1Y              = dy == 0 ? l1Coords.y : dy > 0 ? 0 : l1Desc.NumCellsY - 1;
            var l1Z              = dz == 0 ? l1Coords.z : dz > 0 ? 0 : l1Desc.NumCellsZ - 1;
            var l1NeighbourVoxel = VoxelMap.EncodeSubIndex(l0NeighbourVoxel, l1Desc.VoxelToIndex(l1X, l1Y, l1Z), 1);

            if (Volume.IsEmpty(l1NeighbourVoxel)) AddNeighbourIfEmpty(l1NeighbourVoxel);
            else
            {
                switch (longRangeLateralBias.Enabled)
                {
                    case false when l2Index != VoxelMap.INDEX_LEVEL_MASK:
                    {
                        var l2X              = dx == 0 ? l2Coords.x : dx > 0 ? 0 : l2Desc.NumCellsX - 1;
                        var l2Y              = dy == 0 ? l2Coords.y : dy > 0 ? 0 : l2Desc.NumCellsY - 1;
                        var l2Z              = dz == 0 ? l2Coords.z : dz > 0 ? 0 : l2Desc.NumCellsZ - 1;
                        var l2NeighbourVoxel = VoxelMap.EncodeSubIndex(l1NeighbourVoxel, l2Desc.VoxelToIndex(l2X, l2Y, l2Z), 2);
                        AddNeighbourIfEmpty(l2NeighbourVoxel);
                        break;
                    }
                    case false:
                        CollectBorder(l1NeighbourVoxel, l2Desc, 2, dx, dy, dz);
                        break;
                }
            }

            return;
        }

        if (longRangeLateralBias.Enabled)
            CollectBorderWithSubdivisionsL1Only(l0NeighbourVoxel, dx, dy, dz);
        else
            CollectBorderWithSubdivisions(l0NeighbourVoxel, dx, dy, dz);
    }

    private bool TryAddPreferredCoarseNeighbour
    (
        ushort                l0Index,
        ushort                l1Index,
        (int x, int y, int z) l0Coords,
        (int x, int y, int z) l1Coords,
        int                   dx,
        int                   dy,
        int                   dz
    )
    {
        if (!ShouldPreferCoarseDescentNeighbour(dx, dy, dz))
            return false;

        if (l1Index != VoxelMap.INDEX_LEVEL_MASK)
        {
            var l1Neighbour = (l1Coords.x + dx, l1Coords.y + dy, l1Coords.z + dz);

            if (l1Desc.InBounds(l1Neighbour))
            {
                var l1NeighbourVoxel = VoxelMap.EncodeIndex(l1Desc.VoxelToIndex(l1Neighbour));
                l1NeighbourVoxel = VoxelMap.EncodeIndex(l0Index, l1NeighbourVoxel);

                if (CanUsePreferredCoarseNeighbour(l1NeighbourVoxel, dy))
                {
                    AddNeighbourIfEmpty(l1NeighbourVoxel);
                    return true;
                }
            }
        }

        var l0Neighbour = (l0Coords.x + dx, l0Coords.y + dy, l0Coords.z + dz);
        if (!l0Desc.InBounds(l0Neighbour))
            return false;

        var l0NeighbourVoxel = VoxelMap.EncodeIndex(l0Desc.VoxelToIndex(l0Neighbour));
        if (!CanUsePreferredCoarseNeighbour(l0NeighbourVoxel, dy))
            return false;

        AddNeighbourIfEmpty(l0NeighbourVoxel);
        return true;
    }

    private bool ShouldPreferCoarseDescentNeighbour
    (
        int dx,
        int dy,
        int dz
    )
    {
        if (!longRangeLateralBias.Enabled || !longRangeLateralBias.PreferDescending || dy > 0)
            return false;

        if (dy < 0)
            return true;

        var horizontal = new Vector2(dx, dz);
        if (!VoxelMathUtil.TryNormalize(horizontal, out var direction))
            return false;

        return Vector2.Dot(direction, longRangeLateralBias.Forward) >= LONG_RANGE_LATERAL_COARSE_PROMOTION_MIN_FORWARD_DOT;
    }

    private bool CanUsePreferredCoarseNeighbour
    (
        ulong voxel,
        int   dy
    )
    {
        if (!Volume.IsEmpty(voxel))
            return false;

        return dy < 0 ?
                   HasVerifiedTopEntry(voxel) :
                   HasDownwardOpening(voxel);
    }

    private void CollectBorder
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
            AddNeighbourIfEmpty(VoxelMap.EncodeSubIndex(voxel, levelDesc.VoxelToIndex(x, y, z), level));
    }

    private void CollectBorderWithSubdivisions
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
            if (Volume.IsEmpty(l1Voxel)) AddNeighbourIfEmpty(l1Voxel);
            else CollectBorder(l1Voxel, l2Desc, 2, dx, dy, dz);
        }
    }

    private void CollectBorderWithSubdivisionsL1Only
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
            if (Volume.IsEmpty(l1Voxel))
                AddNeighbourIfEmpty(l1Voxel);
        }
    }

    private void AddNeighbourIfEmpty
    (
        ulong voxel
    )
    {
        if (l1CorridorDistance is not null)
        {
            if (!TryGetVoxelCorridorDistance(voxel, out var distance) || distance > currentL1CorridorRadius)
                return;
        }
        else if (!IsVoxelInsidePathConstraint(voxel))
            return;

        if (Volume.IsEmpty(voxel))
            neighbourScratch.Add(voxel);
    }
}

public partial class VoxelPathfind
{
    private void ApplyNeighbourEvaluation
    (
        VolumeNeighbourEvaluation evaluation
    )
    {
        var     nodeIndex = GetOrCreateNode(evaluation.Voxel, evaluation.BestParentIndex);
        var     nodeSpan  = NodeSpan;
        ref var node      = ref nodeSpan[nodeIndex];
        if (node.Closed || evaluation.BestScore + SCORE_EPSILON >= node.GScore)
            return;

        node.GScore      = evaluation.BestScore;
        node.HScore      = HeuristicDistance(evaluation.BestPosition, evaluation.Voxel);
        node.ParentIndex = evaluation.BestParentIndex;
        node.Position    = evaluation.BestPosition;

        unchecked
        {
            ++node.Revision;
        }

        AddToOpen(nodeIndex);
        UpdateBestNode(nodeIndex);
    }

    private int GetOrCreateNode
    (
        ulong voxel,
        int   fallbackParentIndex
    )
    {
        if (nodeLookup.TryGetValue(voxel, out var nodeIndex))
            return nodeIndex;

        nodeIndex = nodes.Count;
        nodes.Add
        (
            new()
            {
                GScore        = float.MaxValue,
                HScore        = float.MaxValue,
                Voxel         = voxel,
                ParentIndex   = fallbackParentIndex,
                OpenHeapIndex = -1,
                Closed        = false
            }
        );
        nodeLookup.Set(voxel, nodeIndex);
        ++generatedNodes;
        return nodeIndex;
    }

    private bool TryGetBestCandidate
    (
        int         currentIndex,
        ulong       neighbourVoxel,
        out int     bestParentIndex,
        out Vector3 bestPosition,
        out float   bestScore
    )
    {
        bestParentIndex = -1;
        bestPosition    = default;
        bestScore       = float.MaxValue;

        // 预计算邻居位置，避免祖先链中重复调用 ResolveVoxelCenter
        var neighbourPosition = neighbourVoxel == goalVoxel ?
                                    goalPos :
                                    ResolveVoxelCenter(neighbourVoxel);

        var     nodeSpan      = NodeSpan;
        ref var current       = ref nodeSpan[currentIndex];
        var     currentGScore = current.GScore;
        var     edgeCost      = Vector3.Distance(current.Position, neighbourPosition);

        // 预检：邻居已关闭则直接跳过（ApplyNeighbourEvaluation 也会跳过，提前省掉 LoS）
        if (nodeLookup.TryGetValue(neighbourVoxel, out var existingIndex))
        {
            ref var existing = ref nodeSpan[existingIndex];
            if (existing.Closed)
                return false;
        }

        var requireDirectVisibility = VoxelIndexUtil.IsCoarseNeighbour(neighbourVoxel);
        if (!TryEvaluateCandidate
                (currentIndex, neighbourVoxel, neighbourPosition, edgeCost, requireDirectVisibility, ref bestParentIndex, ref bestPosition, ref bestScore))
            return false;

        var earlyStopThreshold = currentGScore + (edgeCost * 0.8f);
        if (bestScore <= earlyStopThreshold)
            return true;

        if (!allowAncestorLookBack)
            return bestParentIndex >= 0;

        // 预取祖先索引链，避免评估循环中反复 nodeSpan[...].ParentIndex 指针追逐
        Span<int> ancestorChain = stackalloc int[MAX_ANCESTOR_LOOK_BACK];
        var       ancestorCount = 0;
        var       walkIndex     = nodeSpan[currentIndex].ParentIndex;

        while (ancestorCount < MAX_ANCESTOR_LOOK_BACK && walkIndex >= 0)
        {
            ancestorChain[ancestorCount++] = walkIndex;
            ref var node = ref nodeSpan[walkIndex];
            if (node.ParentIndex == walkIndex)
                break;
            walkIndex = node.ParentIndex;
        }

        var effectiveLookBack = VoxelPathUtil.DetermineEffectiveLookBackDepth(bestScore, currentGScore, SCORE_EPSILON);
        var lookBackCount     = 0;
        var lastEvaluated     = -1;

        for (var i = 0; i < ancestorCount && lookBackCount < effectiveLookBack; ++i)
        {
            var ancestorIndex    = ancestorChain[i];
            var ancestorEdgeCost = Vector3.Distance(nodeSpan[ancestorIndex].Position, neighbourPosition);

            if (!TryEvaluateCandidate
                    (ancestorIndex, neighbourVoxel, neighbourPosition, ancestorEdgeCost, true, ref bestParentIndex, ref bestPosition, ref bestScore))
            {
                ++lookBackCount;
                continue;
            }

            lastEvaluated = ancestorIndex;

            if (i == ancestorCount - 1)
            {
                ref var ancestor = ref nodeSpan[ancestorIndex];
                if (ancestor.ParentIndex == ancestorIndex)
                    return bestParentIndex >= 0;
            }

            if (bestScore <= earlyStopThreshold)
                return true;

            ++lookBackCount;
        }

        if (ancestorCount > 0 && effectiveLookBack >= MAX_ANCESTOR_LOOK_BACK)
        {
            var rootIndex = ancestorChain[ancestorCount - 1];

            ref var rootNode = ref nodeSpan[rootIndex];

            if (rootNode.ParentIndex != rootIndex)
            {
                while (true)
                {
                    ref var node = ref nodeSpan[rootIndex];
                    if (node.ParentIndex == rootIndex)
                        break;
                    rootIndex = node.ParentIndex;
                }
            }

            if (rootIndex != lastEvaluated)
            {
                var rootEdgeCost = Vector3.Distance(nodeSpan[rootIndex].Position, neighbourPosition);
                TryEvaluateCandidate(rootIndex, neighbourVoxel, neighbourPosition, rootEdgeCost, true, ref bestParentIndex, ref bestPosition, ref bestScore);
            }
        }

        return bestParentIndex >= 0;
    }

    private bool TryEvaluateCandidate
    (
        int         parentIndex,
        ulong       voxel,
        Vector3     position,
        float       edgeCost,
        bool        requireVisibility,
        ref int     bestParentIndex,
        ref Vector3 bestPosition,
        ref float   bestScore
    )
    {
        var     nodeSpan = NodeSpan;
        ref var parent   = ref nodeSpan[parentIndex];

        if (avoidRadius > 0 && voxel != goalVoxel && FlatDistSq(position) + 1e-3f < minAvoidDistSq)
            return false;

        // 预 LoS 分数下界过滤：parentGScore + 直线距离是分数下界（所有惩罚项 ≥ 0）
        // 如果下界已不优于当前最优，跳过昂贵的 LoS 检查
        if (parent.GScore + edgeCost >= bestScore)
            return false;

        if (requireVisibility && !TryLineOfSight(parentIndex, voxel, position))
            return false;

        // 快路径：无横向偏置且无重访集合时，score = parentGScore + edgeCost + corridorPenalty
        var score = parent.GScore + edgeCost;

        if (useGuidedCorridor && voxel != goalVoxel)
            score += CalculateCorridorOverflowPenalty(position);

        if (longRangeLateralBias.Enabled)
            score += CalculateLongRangeLateralTraversalPenalty(parent.Voxel, parent.Position, voxel, position);

        if (previouslyVisitedVoxels is { } visited && visited.Contains(voxel))
            score += edgeCost * REVISIT_PENALTY_SCALE;

        if (!IsBetterCandidate(parentIndex, score, bestParentIndex, bestScore))
            return false;

        bestParentIndex = parentIndex;
        bestPosition    = position;
        bestScore       = score;
        return true;
    }

    private static bool IsBetterCandidate
    (
        int   candidateParentIndex,
        float candidateScore,
        int   currentBestParentIndex,
        float currentBestScore
    )
    {
        if (candidateScore + SCORE_EPSILON < currentBestScore)
            return true;
        if (currentBestScore + SCORE_EPSILON < candidateScore)
            return false;
        return candidateParentIndex < currentBestParentIndex;
    }

    private bool TryLineOfSight
    (
        int     fromNodeIndex,
        ulong   toVoxel,
        Vector3 toPosition
    )
    {
        var     nodeSpan = NodeSpan;
        ref var fromNode = ref nodeSpan[fromNodeIndex];
        return TryLineOfSight(fromNode.Voxel, fromNode.Position, toVoxel, toPosition);
    }

    private bool TryLineOfSight
    (
        ulong   fromVoxel,
        Vector3 fromPosition,
        ulong   toVoxel,
        Vector3 toPosition
    )
    {
        if (SegmentViolatesAvoid(fromPosition, toPosition))
            return false;

        var cacheKey = new VolumeVisibilityKey(fromVoxel, toVoxel, fromPosition, toPosition);
        var stripe   = (int)((uint)cacheKey.GetHashCode() & (VISIBILITY_CACHE_STRIPES - 1));

        lock (visibilityLocks[stripe])
        {
            if (visibilityCaches[stripe].TryGetValue(cacheKey, out var cached))
                return cached;
        }

        Interlocked.Increment(ref lineOfSightChecks);
        var visible = VoxelSearch.LineOfSight(Volume, fromVoxel, toVoxel, fromPosition, toPosition);

        lock (visibilityLocks[stripe])
        {
            visibilityCaches[stripe].TryAdd(cacheKey, visible);
        }

        if (visible)
            Interlocked.Increment(ref lineOfSightHits);
        return visible;
    }
}
