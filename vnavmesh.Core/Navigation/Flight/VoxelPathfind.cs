using System.Diagnostics;
using System.Numerics;
using System.Runtime.InteropServices;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Logging;
using vnavmesh.Core.Navigation.Flight.Models;
using vnavmesh.Core.Navigation.Flight.Utils;
using System.Runtime.CompilerServices;

namespace vnavmesh.Core.Navigation.Flight;

public partial class VoxelPathfind
{
    private readonly VolumeLevel l0Desc;
    private readonly VolumeLevel l1Desc;
    private readonly VolumeLevel l2Desc;

    private readonly float       maxSearchRaycastDistance;
    private readonly float       goalVisibilityProbeDistance;
    private readonly float       bestNodeRelativeHTolerance;
    private readonly List<ulong> neighbourScratch = new(64);

    private readonly List<VolumePathfindNode>                nodes = new(1024);
    private          VoxelNodeLookup                         nodeLookup = new(2048);
    private readonly Dictionary<ulong, byte>                 voxelWallMaskCache = new(4096);
    private readonly Dictionary<ulong, byte>                 verifiedDownwardOpeningCache = new(2048);
    private readonly Dictionary<ulong, byte>                 verifiedTopEntryCache = new(2048);
    private readonly Dictionary<ulong, ulong>                l1FaceConnectivityCache = new(2048);
    private readonly Dictionary<(ulong, ulong), bool>        l1FaceTransitionCache = new(2048);
    private readonly List<int>                               openList = new(256);
    private readonly Dictionary<VolumeVisibilityKey, bool>[] visibilityCaches;
    private readonly object[]                                visibilityLocks;
    private readonly Dictionary<VolumeVisibilityKey, bool>   pathLoSCache = new(1024);
    private readonly Dictionary<(ulong, int), float>         clearanceCache = new(1024);
    private readonly object                                  cacheLock = new();
    private          VolumeNeighbourEvaluation?[]            parallelEvaluationBuffer = [];
    private readonly ParallelOptions                         parallelOptions = new() { MaxDegreeOfParallelism = Math.Clamp(Environment.ProcessorCount / 2, 1, 4) };
    private          bool[]?                                 l1FloodFillVisited;
    private          Queue<ushort>?                          l1BfsQueue;

    private int                        bestNodeIndex;
    private ulong                      goalVoxel;
    private Vector3                    goalPos;
    private bool                       goalReached;
    private bool                       useGuidedCorridor;
    private float                      heuristicWeight;
    private int                        visitedNodes;
    private int                        generatedNodes;
    private int                        lineOfSightChecks;
    private int                        lineOfSightHits;
    private int                        peakOpenListSize;
    private VolumeSearchTermination    lastTermination;
    private int                        lastSearchAttempts;
    private bool                       guidedCorridorEarlyAbortTriggered;
    private int                        currentL1CorridorRadius;
    private HashSet<ulong>?            l1PathSet;
    private HashSet<ushort>?           l0PathSet;
    private Dictionary<ulong, int>?    l1CorridorDistance;
    private Dictionary<ushort, int>?   l0CorridorDistance;
    private Dictionary<ulong, float>?  l1DistanceField;
    private Dictionary<ushort, float>? l0DistanceField;
    private GuidedSearchCorridor       guidedCorridor;
    private LongRangeLateralBias       longRangeLateralBias;
    private float                      guidedCorridorInitialGoalDistance;
    private float                      guidedCorridorInitialAboveGoal;
    private float                      guidedCorridorLastProgressDistance;
    private float                      guidedCorridorLastProgressAboveGoal;
    private int                        guidedCorridorLastProgressVisited;
    private bool                       allowCoarseL1Stepping;
    private bool                       allowAncestorLookBack = true;
    private HashSet<ulong>?            previouslyVisitedVoxels;
    private int                        completedVisitedNodes;
    private int                        completedGeneratedNodes;
    private int                        completedLineOfSightChecks;
    private int                        completedLineOfSightHits;
    private int                        completedPeakOpenListSize;
    private int                        completedSearchAttempts;
    private long                       progressTimestamp;
    private float                      progressBestDistance;
    private int                        coarseExpandedNodes;
    private Vector3                    avoidCenter;
    private float                      avoidRadius;
    private float                      avoidRadiusSq;
    private float                      minAvoidDistSq;

    private readonly INavigationLogger logger;

    public VoxelMap Volume { get; }

    public VoxelTopologyIndex Topology { get; }

    public Span<VolumePathfindNode> NodeSpan => CollectionsMarshal.AsSpan(nodes);

    public VolumeSearchTelemetry LastTelemetry => new
    (
        completedVisitedNodes      + visitedNodes,
        completedGeneratedNodes    + generatedNodes,
        completedLineOfSightChecks + lineOfSightChecks,
        completedLineOfSightHits   + lineOfSightHits,
        Math.Max(completedPeakOpenListSize, peakOpenListSize),
        coarseExpandedNodes,
        lastTermination,
        completedSearchAttempts + lastSearchAttempts,
        heuristicWeight
    );

    public VoxelPathfind
    (
        VoxelMap           volume,
        INavigationLogger? logger = null
    )
    {
        this.logger                 = logger ?? NullNavigationLogger.Instance;
        Volume                      = volume;
        Topology                    = new(volume, sync);
        l0Desc                      = volume.Levels[0];
        l1Desc                      = volume.Levels[1];
        l2Desc                      = volume.Levels[2];
        maxSearchRaycastDistance    = MathF.Max(l2Desc.CellSize.X, MathF.Max(l2Desc.CellSize.Y, l2Desc.CellSize.Z)) * MAX_SEARCH_RAYCAST_DISTANCE_IN_LEAF_CELLS;
        goalVisibilityProbeDistance = MathF.Max(l2Desc.CellSize.X, MathF.Max(l2Desc.CellSize.Y, l2Desc.CellSize.Z)) * GOAL_VISIBILITY_PROBE_DISTANCE_IN_LEAF_CELLS;
        bestNodeRelativeHTolerance  = MathF.Max(l2Desc.CellSize.X, MathF.Max(l2Desc.CellSize.Y, l2Desc.CellSize.Z)) * BEST_NODE_RELATIVE_H_TOLERANCE_LEAF_CELLS;

        visibilityCaches = new Dictionary<VolumeVisibilityKey, bool>[VISIBILITY_CACHE_STRIPES];
        visibilityLocks  = new object[VISIBILITY_CACHE_STRIPES];

        for (var i = 0; i < VISIBILITY_CACHE_STRIPES; ++i)
        {
            visibilityCaches[i] = new(256);
            visibilityLocks[i]  = new();
        }
    }

    public List<(ulong voxel, Vector3 p)> FindPath
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        CancellationToken cancel,
        Vector3?          avoidCenter = null,
        float             avoidRadius = 0
    )
    {
        this.avoidCenter = avoidCenter ?? default;
        this.avoidRadius = avoidRadius > 0 && avoidCenter.HasValue ?
                               avoidRadius :
                               0;
        avoidRadiusSq = this.avoidRadius * this.avoidRadius;
        minAvoidDistSq = this.avoidRadius > 0 ?
                             MathF.Min(avoidRadiusSq, FlatDistSq(fromPos)) :
                             0;

        BeginQuery();

        if (this.avoidRadius > 0)
        {
            if (!SegmentViolatesAvoid(fromPos, toPos))
                return FindPathUnavoided(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel);

            if (TryFindPathAroundAvoid(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel) is { Count: > 0 } around)
                return around;

            return FindPathAvoided(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel);
        }

        return FindPathInternal(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, QUERY_RELAY_BUDGET, cancel);
    }

    // 在体积索引图上洪泛给定空体素所在的空腔，用于不寻路地判断两处是否连通。
    // 只有在上限内穷尽才给出结论：分量含参照体素即连通，不含即被隔离；超限则无从判断。
    internal VolumeFloodResult FloodEmptyRegion
    (
        ulong   seedVoxel,
        ulong   referenceVoxel,
        int     limit,
        out int cells
    )
    {
        cells = 0;

        if (seedVoxel == VoxelMap.INVALID_VOXEL || referenceVoxel == VoxelMap.INVALID_VOXEL || !Volume.IsEmpty(seedVoxel) || !Volume.IsEmpty(referenceVoxel))
            return VolumeFloodResult.Unknown;

        lock (sync)
        {
            var seed      = ResolveTopologyRegion(seedVoxel);
            var reference = ResolveTopologyRegion(referenceVoxel);
            var visited   = new HashSet<VoxelTopologyIndex.TopologyRegion> { seed };
            var queue     = new Queue<VoxelTopologyIndex.TopologyRegion>();
            queue.Enqueue(seed);

            while (queue.TryDequeue(out var voxel))
            {
                if (voxel == reference)
                    return VolumeFloodResult.Connected;

                cells += Topology.Tiles[voxel.Tile].Regions[voxel.Component].Cells;
                if (cells > limit)
                    return VolumeFloodResult.Unknown;

                foreach (var neighbour in GetTopologyNeighbours(voxel))
                {
                    if (visited.Add(neighbour))
                        queue.Enqueue(neighbour);
                }
            }

            return VolumeFloodResult.Sealed;
        }
    }

    private List<(ulong voxel, Vector3 p)> FindPathInternal
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        int               relayBudget,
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

        // 每层接力各自从起点重新计时，否则前一层停滞满后，后面的接力一上来就会被收手
        progressTimestamp    = Stopwatch.GetTimestamp();
        progressBestDistance = float.MaxValue;

        if (fromVoxel == toVoxel)
        {
            ResetSearchState();
            goalVoxel          = toVoxel;
            goalPos            = toPos;
            bestNodeIndex      = 0;
            goalReached        = true;
            visitedNodes       = 1;
            generatedNodes     = 1;
            lastTermination    = VolumeSearchTermination.ReachedGoal;
            lastSearchAttempts = 1;
            nodes.Add
            (
                new()
                {
                    GScore        = 0,
                    HScore        = 0,
                    Voxel         = toVoxel,
                    ParentIndex   = 0,
                    OpenHeapIndex = -1,
                    Closed        = true,
                    Position      = toPos
                }
            );
            nodeLookup.SetOrUpdate(toVoxel, 0);
            return [(toVoxel, toPos)];
        }

        if (TryBuildDirectPath(fromVoxel, toVoxel, fromPos, toPos, out var directPath))
            return directPath;

        var straightLineDistance = Vector3.Distance(fromPos, toPos);
        var searchRaycast        = straightLineDistance <= maxSearchRaycastDistance;

        if (searchRaycast)
        {
            var fastSearchBudget = ResolveShortRangeFastSearchStepBudget(straightLineDistance);
            var path = RunSearchAttempt
            (
                fromVoxel,
                toVoxel,
                fromPos,
                toPos,
                returnIntermediatePoints,
                fastSearchBudget,
                cancel,
                heuristicWeightOverride: SHORT_RANGE_FAST_HEURISTIC_WEIGHT,
                disableAncestorLookBack: true,
                allowCoarseSteppingOverride: true
            );

            if (lastTermination == VolumeSearchTermination.ReachedGoal)
                return RefineSimplifiedPath(path, cancel);

            if (avoidRadius <= 0)
                return RefineSimplifiedPath(RunIntervalSearch(fromPos, toPos, cancel), cancel);

            RetainClosedSetKnowledge();
            path = RunSearchAttempt(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, RAYCAST_SEARCH_STEP_BUDGET, cancel);

            if (lastTermination != VolumeSearchTermination.ReachedGoal)
            {
                RetainClosedSetKnowledge();
                path = RunShortRangeFallback(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel);
            }

            return RefineSimplifiedPath(path, cancel);
        }

        if (TryCreateGuidedCorridor(fromPos, toPos, out var corridor))
        {
            var corridorPath = RunSearchAttempt
            (
                fromVoxel,
                toVoxel,
                fromPos,
                toPos,
                returnIntermediatePoints,
                LONG_RANGE_GUIDED_PROBE_STEP_BUDGET,
                cancel,
                corridor,
                SHORT_RANGE_FAST_HEURISTIC_WEIGHT,
                disableAncestorLookBack: true,
                allowCoarseSteppingOverride: true
            );

            if (lastTermination == VolumeSearchTermination.ReachedGoal)
            {
                logger.Debug
                (
                    $"[算路] 飞行体素定向走廊搜索完成：访问节点 = {visitedNodes}，走廊半径 = {corridor.HorizontalRadius:f3}，上抬余量 = {corridor.UpwardAllowance:f3}"
                );
                return RefineSimplifiedPath(corridorPath, cancel);
            }

            logger.Debug
            (
                guidedCorridorEarlyAbortTriggered ?
                    $"[算路] 飞行体素定向走廊搜索提前回退（进展停滞），访问节点 = {visitedNodes}，最佳距离 = {NodeSpan[bestNodeIndex].HScore:f3}，当前高差余量 = {MathF.Max(NodeSpan[bestNodeIndex].Position.Y - goalPos.Y, 0f):f3}" :
                    $"[算路] 飞行体素定向走廊搜索未达终点（{lastTermination}），切换后续搜索"
            );
        }

        if (avoidRadius <= 0)
            return RefineSimplifiedPath(RunIntervalSearch(fromPos, toPos, cancel), cancel);

        RetainClosedSetKnowledge();
        var longRangePath = RunLongRangeFallback(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel);

        if (lastTermination == VolumeSearchTermination.ReachedGoal)
            return RefineSimplifiedPath(longRangePath, cancel);

        if (longRangePath.Count == 0)
            return [];

        // Partial 接力：从上次的停点续算，每次都要比接力前更靠近目标，否则立即停止推进
        var relayPath           = longRangePath;
        var relayVoxel          = fromVoxel;
        var relayOriginDistance = straightLineDistance;
        var relayDistance       = Vector3.Distance(longRangePath[^1].p, toPos);

        for (var attempt = 0; attempt < relayBudget; ++attempt)
        {
            if (relayDistance >= relayOriginDistance)
            {
                logger.Debug($"[算路] 飞行体素 Partial 接力打断：接力点 = {relayPath[^1].p:f3}，剩余距离 = {relayDistance:f3}，未比上一次接力点 {relayOriginDistance:f3} 更近");
                break;
            }

            var relayPoint = relayPath[^1];
            var (nextVoxel, nextEmpty) = Volume.FindLeafVoxel(relayPoint.p);

            if (!nextEmpty || nextVoxel == VoxelMap.INVALID_VOXEL || nextVoxel == relayVoxel)
                break;

            logger.Debug($"[算路] 飞行体素 Partial 接力搜索：接力点 = {relayPoint.p:f3}，剩余距离 = {relayDistance:f3}，剩余接力次数 = {relayBudget - attempt - 1}");

            var nextPath = FindPathInternal(nextVoxel, toVoxel, relayPoint.p, toPos, returnIntermediatePoints, 0, cancel);

            if (nextPath.Count == 0)
                break;

            var nextDistance = Vector3.Distance(nextPath[^1].p, toPos);

            if (nextDistance >= relayDistance)
            {
                logger.Debug($"[算路] 飞行体素 Partial 接力打断：接力末端 = {nextPath[^1].p:f3}，距离 = {nextDistance:f3}，未比接力点 {relayDistance:f3} 更近");
                break;
            }

            relayPath           = VoxelPathUtil.MergePathSegments(relayPath, nextPath, SCORE_EPSILON);
            relayVoxel          = nextVoxel;
            relayOriginDistance = relayDistance;
            relayDistance       = nextDistance;
        }

        return relayPath.Count > 0 ?
                   RefineSimplifiedPath(relayPath, cancel) :
                   [];
    }

    internal bool IsConnected
    (
        ulong source,
        ulong destination
    ) =>
        Topology.IsConnected(source, destination);

    private VoxelTopologyIndex.TopologyTile GetTopologyTile(ushort rootIndex) =>
        Topology.GetTopologyTile(rootIndex);

    private VoxelTopologyIndex.TopologyRegion ResolveTopologyRegion(ulong voxel) =>
        Topology.ResolveTopologyRegion(voxel);

    private bool AreTopologyRegionsConnected
    (
        VoxelTopologyIndex.TopologyRegion source,
        VoxelTopologyIndex.TopologyRegion destination,
        Vector3                           sourcePoint,
        Vector3                           destinationPoint
    ) =>
        Topology.AreTopologyRegionsConnected(source, destination, sourcePoint, destinationPoint);

    private VoxelTopologyIndex.TopologyRegion[] GetTopologyNeighbours(VoxelTopologyIndex.TopologyRegion region) =>
        Topology.GetTopologyNeighbours(region);
}

public partial class VoxelPathfind
{
    private const  float  SCORE_EPSILON                                                   = 0.00001f;
    private const  int    DEFAULT_MAX_SEARCH_STEPS                                        = 1_0000_0000;
    private const  int    RAYCAST_SEARCH_STEP_BUDGET                                      = 400000;
    private const  int    LONG_RANGE_GUIDED_PROBE_STEP_BUDGET                             = 60_000;
    private const  int    GUIDED_CORRIDOR_EARLY_ABORT_MIN_VISITED                         = 100_000;
    private const  int    GUIDED_CORRIDOR_EARLY_ABORT_HARD_VISITED_THRESHOLD              = 150_000;
    private const  int    GUIDED_CORRIDOR_EARLY_ABORT_STALL_WINDOW                        = 80_000;
    private const  int    MAX_ANCESTOR_LOOK_BACK                                          = 6;
    private const  int    RAYCAST_PARALLEL_NEIGHBOUR_THRESHOLD                            = 12;
    private const  float  MAX_SEARCH_RAYCAST_DISTANCE_IN_LEAF_CELLS                       = 96f;
    private const  int    QUERY_RELAY_BUDGET                                              = 3;
    private const  float  QUERY_PROGRESS_MIN_IMPROVEMENT                                  = 1f;
    private const  float  QUERY_STALL_TIMEOUT_SECONDS                                     = 5f;
    private const  float  SHORT_RANGE_HEURISTIC_WEIGHT                                    = 1.0f;
    private const  float  SHORT_RANGE_FAST_HEURISTIC_WEIGHT                               = 1.35f;
    private const  int    SHORT_RANGE_FAST_SEARCH_BASE_STEP_BUDGET                        = 4_096;
    private const  int    SHORT_RANGE_FAST_SEARCH_STEP_BUDGET_PER_LEAF_CELL               = 256;
    private const  int    SHORT_RANGE_FAST_SEARCH_MAX_STEP_BUDGET                         = 50_000;
    private const  float  LONG_RANGE_HEURISTIC_WEIGHT                                     = 0.85f;
    private const  float  GOAL_VISIBILITY_PROBE_DISTANCE_IN_LEAF_CELLS                    = 48f;
    private const  float  BEST_NODE_RELATIVE_H_TOLERANCE_LEAF_CELLS                       = 2.50f;
    private const  int    L1_A_STAR_MAX_EXPANSIONS                                        = 200_000;
    private const  int    L1_DISTANCE_FIELD_BUDGET                                        = 500_000;
    private const  int    LONG_RANGE_L1_BEST_EFFORT_STEP_BUDGET                           = 750_000;
    private const  int    LONG_RANGE_L1_BEST_EFFORT_MAX_STEP_BUDGET                       = 2_500_000;
    private const  int    LONG_RANGE_L1_GOAL_CAPTURE_BASE_STEP_BUDGET                     = 300_000;
    private const  int    LONG_RANGE_L1_GOAL_CAPTURE_MAX_STEP_BUDGET                      = 1_200_000;
    private const  int    LONG_RANGE_L1_PROXY_MIN_EXPANSIONS                              = 100_000;
    private const  int    LONG_RANGE_L1_PROXY_STALL_WINDOW                                = 40_000;
    private const  int    LONG_RANGE_L1_PROXY_MIN_PATH_CELLS                              = 24;
    private const  int    LONG_RANGE_L1_PROXY_MIN_PROGRESS_CELLS                          = 12;
    private const  float  LONG_RANGE_L1_PROXY_MIN_PROGRESS_RATIO                          = 0.12f;
    private const  int    LONG_RANGE_L1_GUIDED_FULL_SEARCH_CORRIDOR_RADIUS                = 2;
    private const  int    LONG_RANGE_PROXY_COARSE_REENTRY_MAX_DEPTH                       = 4;
    private const  int    LONG_RANGE_GLOBAL_SEARCH_STEP_BUDGET                            = 1_500_000;
    private const  float  LONG_RANGE_LATERAL_DESCENT_ENABLE_MIN_DROP_LEAF_CELLS           = 2f;
    private const  float  LONG_RANGE_LATERAL_DESCENT_PRIORITY_DROP_LEAF_CELLS             = 18f;
    private const  float  LONG_RANGE_LATERAL_DESCENT_PRIORITY_MAX_BONUS                   = 1.40f;
    private const  float  LONG_RANGE_LATERAL_DIRECTIONAL_PENALTY_ATTEMPT_STEP             = 0.18f;
    private const  float  LONG_RANGE_LATERAL_DIRECTIONAL_PENALTY_MIN                      = 0.50f;
    private const  float  LONG_RANGE_LATERAL_GOAL_DISTANCE_HEURISTIC_WEIGHT               = 0.32f;
    private const  float  LONG_RANGE_LATERAL_FORWARD_REMAINING_HEURISTIC_WEIGHT           = 0.70f;
    private const  float  LONG_RANGE_LATERAL_SIDE_OFFSET_HEURISTIC_WEIGHT                 = 0.16f;
    private const  float  LONG_RANGE_LATERAL_DESCENT_ABOVE_GOAL_HEURISTIC_WEIGHT          = 1.85f;
    private const  float  LONG_RANGE_LATERAL_DESCENT_BELOW_GOAL_HEURISTIC_WEIGHT          = 0.55f;
    private const  float  LONG_RANGE_LATERAL_ASCENT_BELOW_GOAL_HEURISTIC_WEIGHT           = 1.35f;
    private const  float  LONG_RANGE_LATERAL_ASCENT_ABOVE_GOAL_HEURISTIC_WEIGHT           = 0.65f;
    private const  float  LONG_RANGE_LATERAL_REVERSE_STEP_PENALTY                         = 0.80f;
    private const  float  LONG_RANGE_LATERAL_LATERAL_STALL_PENALTY                        = 0.48f;
    private const  float  LONG_RANGE_LATERAL_FORWARD_PROGRESS_CREDIT                      = 0.70f;
    private const  float  LONG_RANGE_LATERAL_DESCENT_PROGRESS_CREDIT                      = 0.95f;
    private const  float  LONG_RANGE_LATERAL_NON_DESCENT_STALL_SCALE                      = 0.60f;
    private const  float  LONG_RANGE_L1_BEST_EFFORT_MIXED_CELL_PENALTY_SCALE              = 8.00f;
    private const  float  LONG_RANGE_L1_BEST_EFFORT_DISTANCE_BUDGET_PER_CELL              = 3200f;
    private const  float  LONG_RANGE_L1_BEST_EFFORT_VERTICAL_DISTANCE_BUDGET_SCALE        = 1.50f;
    private const  float  LONG_RANGE_L1_BEST_EFFORT_RELAXED_BUDGET_SCALE                  = 1.10f;
    private const  float  LONG_RANGE_L1_GOAL_CAPTURE_DISTANCE_THRESHOLD_L1_CELLS          = 18f;
    private const  float  LONG_RANGE_L1_GOAL_CAPTURE_DIRECT_DISTANCE_RATIO                = 0.18f;
    private const  float  LONG_RANGE_L1_GOAL_CAPTURE_BUDGET_PER_CELL                      = 16000f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_MIN_ABOVE_GOAL_LEAF_CELLS   = 1.5f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_HORIZONTAL_HEURISTIC_SCALE  = 0.82f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_VERTICAL_HEURISTIC_SCALE    = 0.50f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_DESTINATION_PENALTY_SCALE   = 0.72f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_REQUIRED_DESCENT_LEAF_CELLS = 1.25f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_MISSED_DESCENT_PENALTY      = 0.95f;
    private const  float  LONG_RANGE_LATERAL_DOWNWARD_OPENING_VERTICAL_MISS_PENALTY       = 1.35f;
    private const  float  LONG_RANGE_LATERAL_COARSE_PROMOTION_MIN_FORWARD_DOT             = -0.15f;
    private const  float  LONG_RANGE_LATERAL_VERTICAL_ACCESS_PROBE_LEAF_CELLS             = 3.0f;
    private const  float  LONG_RANGE_LATERAL_VERTICAL_ACCESS_PROBE_HEIGHT_SCALE           = 0.35f;
    private const  int    MAX_NODE_COUNT                                                  = 3_000_000;
    private const  int    WALL_MASK_CACHE_MAX_SIZE                                        = 500_000;
    private const  int    VERTICAL_ACCESS_CACHE_MAX_SIZE                                  = 200_000;
    private const  int    L1_FACE_CACHE_MAX_SIZE                                          = 200_000;
    private const  int    L1_FACE_TRANSITION_CACHE_MAX_SIZE                               = 200_000;
    private const  int    VISIBILITY_CACHE_MAX_SIZE                                       = 1_000_000;
    private const  int    VISIBILITY_CACHE_STRIPES                                        = 16;
    private const  float  REVISIT_PENALTY_SCALE                                           = 0.5f;
    private const  int    MAX_PREVIOUSLY_VISITED                                          = 500_000;
    private const  float  SHORT_RANGE_EXPLORATION_MIN_HORIZONTAL_LEAF_CELLS               = 8f;
    private const  float  SHORT_RANGE_EXPLORATION_MIN_HORIZONTAL_DISTANCE                 = 4f;
    private const  float  SHORT_RANGE_EXPLORATION_MIN_DROP_LEAF_CELLS                     = 4f;
    private const  float  SHORT_RANGE_EXPLORATION_MIN_DROP_DISTANCE                       = 2f;
    private const  float  GUIDED_CORRIDOR_MIN_HORIZONTAL_DISTANCE                         = 4.00f;
    private const  float  GUIDED_CORRIDOR_HORIZONTAL_RADIUS_SCALE                         = 0.18f;
    private const  float  GUIDED_CORRIDOR_HORIZONTAL_RADIUS_MAX_DISTANCE_SCALE            = 0.35f;
    private const  float  GUIDED_CORRIDOR_HORIZONTAL_RADIUS_MIN_LEAF_CELLS                = 6.00f;
    private const  float  GUIDED_CORRIDOR_HORIZONTAL_RADIUS_MAX_LEAF_CELLS                = 20.00f;
    private const  float  GUIDED_CORRIDOR_UPWARD_ALLOWANCE_DISTANCE_SCALE                 = 0.40f;
    private const  float  GUIDED_CORRIDOR_DOWNWARD_ALLOWANCE_DISTANCE_SCALE               = 0.40f;
    private const  float  GUIDED_CORRIDOR_UPWARD_ALLOWANCE_MIN_LEAF_CELLS                 = 12.00f;
    private const  float  GUIDED_CORRIDOR_DOWNWARD_ALLOWANCE_MIN_LEAF_CELLS               = 12.00f;
    private const  float  GUIDED_CORRIDOR_ENDPOINT_SLACK_RADIUS_SCALE                     = 0.65f;
    private const  float  GUIDED_CORRIDOR_ENDPOINT_SLACK_MIN_LEAF_CELLS                   = 3.00f;
    private const  float  GUIDED_CORRIDOR_OVERFLOW_PENALTY_SCALE                          = 4.0f;
    private const  float  GUIDED_CORRIDOR_EARLY_ABORT_PROGRESS_RATIO                      = 0.04f;
    private const  float  GUIDED_CORRIDOR_EARLY_ABORT_PROGRESS_MIN_DISTANCE               = 8.00f;
    private const  float  GUIDED_CORRIDOR_EARLY_ABORT_SUFFICIENT_PROGRESS_RATIO           = 0.55f;
    private const  float  GUIDED_CORRIDOR_EARLY_ABORT_VERTICAL_PROGRESS_LEAF_CELLS        = 2.0f;
    private const  float  GUIDED_CORRIDOR_EARLY_ABORT_VERTICAL_PROGRESS_MIN_DISTANCE      = 1.0f;
    internal const byte   L1_FACE_NEG_Y                                                   = 0;
    internal const byte   L1_FACE_POS_Y                                                   = 1;
    internal const byte   L1_FACE_NEG_X                                                   = 2;
    internal const byte   L1_FACE_POS_X                                                   = 3;
    internal const byte   L1_FACE_NEG_Z                                                   = 4;
    internal const byte   L1_FACE_POS_Z                                                   = 5;
    private const  byte   L1_FACE_INSIDE                                                  = byte.MaxValue;
    private const  ushort L1_ALL_FACES_MASK                                               = 0x3f;
    private const  byte   SEARCH_WALL_NEG_X                                               = 1 << 0;
    private const  byte   SEARCH_WALL_POS_X                                               = 1 << 1;
    private const  byte   SEARCH_WALL_NEG_Y                                               = 1 << 2;
    private const  byte   SEARCH_WALL_POS_Y                                               = 1 << 3;
    private const  byte   SEARCH_WALL_NEG_Z                                               = 1 << 4;
    private const  byte   SEARCH_WALL_POS_Z                                               = 1 << 5;
    private const  float  FLIGHT_PUSH_SCAN_DISTANCE_SCALE                                 = 6.00f;
    private const  float  FLIGHT_PUSH_SCAN_DISTANCE_MAX_IN_LEAF_CELLS                     = 18.00f;
    private const  float  FLIGHT_PUSH_SCAN_PUSH_FRACTION                                  = 0.62f;
    private const  float  FLIGHT_PUSH_MAX_CLEARANCE_FRACTION                              = 0.72f;
    private const  float  FLIGHT_PUSH_MIN_DISTANCE                                        = 0.02f;
    private const  float  FLIGHT_PUSH_VOXEL_INSET_RATIO                                   = 0.10f;
    private const  float  FLIGHT_PUSH_VOXEL_INSET_MIN                                     = 0.01f;
    private const  float  FLIGHT_PUSH_VOXEL_INSET_MAX                                     = 0.08f;
    private const  float  FLIGHT_PUSH_PREFERRED_CLEARANCE_VOXEL_SCALE                     = 0.85f;
    private const  float  FLIGHT_PUSH_PREFERRED_CLEARANCE_LEAF_SCALE                      = 1.60f;
    private const  float  FLIGHT_PUSH_PREFERRED_FLOOR_CLEARANCE_VOXEL_SCALE               = 0.85f;
    private const  float  FLIGHT_PUSH_PREFERRED_FLOOR_CLEARANCE_LEAF_SCALE                = 1.60f;
    private const  float  FLIGHT_PUSH_RELIEF_SCALE                                        = 0.90f;
    private const  float  FLIGHT_PUSH_MAX_LOCAL_LENGTH_INCREASE_RATIO                     = 0.01f;
    private const  int    REFINE_RELAX_ITERATION_LIMIT                                    = 6;
    private const  float  FLIGHT_DESCENT_SMOOTHING_MAX_SLOPE                              = 0.90f;
    private const  float  FLIGHT_DESCENT_SMOOTHING_MIN_DROP_LEAF_SCALE                    = 2.50f;
    private const  float  FLIGHT_DESCENT_SMOOTHING_MIN_DROP_MIN                           = 1.00f;
    private const  float  FLIGHT_DESCENT_SMOOTHING_NEAR_VERTICAL_LEAF_SCALE               = 2.00f;
    private const  float  FLIGHT_DESCENT_SMOOTHING_NEAR_VERTICAL_MIN                      = 1.20f;
    private const  float  FLIGHT_DESCENT_PRESERVE_MIN_DROP                                = 1.00f;
    private const  float  FLIGHT_DESCENT_PRESERVE_NEAR_VERTICAL_HORIZONTAL                = 1.20f;
    private const  float  FLIGHT_DESCENT_PRESERVE_MAX_SLOPE                               = 0.90f;
    private const  float  DUPLICATE_WAYPOINT_DISTANCE_SQ                                  = 0.000001f;
    private const  float  COLLINEAR_WAYPOINT_TOLERANCE                                    = 0.01f;
    private const  int    PATH_LOS_CACHE_MAX_SIZE                                         = 200_000;
    private const  int    CLEARANCE_CACHE_MAX_SIZE                                        = 100_000;

    private readonly record struct GuidedSearchCorridor
    (
        Vector3 Start,
        Vector2 HorizontalDirection,
        float   HorizontalLength,
        float   VerticalDelta,
        float   HorizontalRadius,
        float   UpwardAllowance,
        float   DownwardAllowance,
        float   EndpointSlack
    );

    private readonly record struct LongRangeLateralBias
    (
        bool    Enabled,
        Vector3 Start,
        Vector2 Forward,
        Vector2 Right,
        float   HorizontalDistance,
        bool    PreferDescending,
        float   HeightPriority,
        float   DirectionalPenaltyScale
    );

    private readonly record struct L1TraversalState
    (
        ulong Voxel,
        byte  EntryFace
    );

    private readonly record struct L1BestEffortNode
    (
        float            GScore,
        L1TraversalState Parent,
        int              Depth
    );

    private readonly record struct L1PathNode
    (
        float GScore,
        ulong Parent
    );

    private readonly record struct L1BestEffortSearchResult
    (
        HashSet<ulong>       PathSet,
        IReadOnlyList<ulong> OrderedPath,
        bool                 ReachedGoal,
        bool                 MixedGoal,
        int                  ExpandedNodes,
        float                BestDistance,
        int                  StepBudget
    );

    private readonly record struct L1Neighbour
    (
        ulong Voxel,
        int   Dir,
        int   Dx,
        int   Dy,
        int   Dz,
        int   L0X,
        int   L0Y,
        int   L0Z,
        int   L1X,
        int   L1Y,
        int   L1Z
    );

    private struct VoxelNodeLookup
    {
        private ulong[] keys;
        private int[]   values;
        private int     mask;

        public int Count { get; private set; }

        public VoxelNodeLookup
        (
            int capacity
        )
        {
            var size = VoxelMathUtil.RoundUpPowerOf2(Math.Max(capacity, 16));
            keys   = new ulong[size];
            values = new int[size];
            mask   = size - 1;
            Array.Fill(keys,   VoxelMap.INVALID_VOXEL);
            Array.Fill(values, -1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool TryGetValue
        (
            ulong   key,
            out int value
        )
        {
            var idx = (int)(Mix(key) & (uint)mask);

            while (true)
            {
                var k = keys[idx];

                if (k == key)
                {
                    value = values[idx];
                    return true;
                }

                if (k == VoxelMap.INVALID_VOXEL)
                {
                    value = -1;
                    return false;
                }

                idx = (idx + 1) & mask;
            }
        }

        public void Set
        (
            ulong key,
            int   value
        )
        {
            if (Count >= (keys.Length * 3) >> 2)
                Grow();
            SetInternal(keys, values, mask, key, value);
            ++Count;
        }

        public void SetOrUpdate
        (
            ulong key,
            int   value
        )
        {
            if (Count >= (keys.Length * 3) >> 2)
                Grow();
            var idx = (int)(Mix(key) & (uint)mask);

            while (true)
            {
                var k = keys[idx];

                if (k == key)
                {
                    values[idx] = value;
                    return;
                }

                if (k == VoxelMap.INVALID_VOXEL)
                {
                    keys[idx]   = key;
                    values[idx] = value;
                    ++Count;
                    return;
                }

                idx = (idx + 1) & mask;
            }
        }

        public void Clear()
        {
            if (Count == 0) return;
            Array.Fill(keys,   VoxelMap.INVALID_VOXEL);
            Array.Fill(values, -1);
            Count = 0;
        }

        public void TrimExcess()
        {
            if (keys.Length <= 2048) return;
            var size = VoxelMathUtil.RoundUpPowerOf2(Math.Max(Count * 2, 16));
            if (size >= keys.Length) return;
            var newKeys   = new ulong[size];
            var newValues = new int[size];
            var newMask   = size - 1;
            Array.Fill(newKeys,   VoxelMap.INVALID_VOXEL);
            Array.Fill(newValues, -1);
            for (var i = 0; i < keys.Length; ++i)
                if (keys[i] != VoxelMap.INVALID_VOXEL)
                    SetInternal(newKeys, newValues, newMask, keys[i], values[i]);
            keys   = newKeys;
            values = newValues;
            mask   = newMask;
        }

        public ClosedVoxelEnumerator GetClosedEnumerator
        (
            Span<VolumePathfindNode> nodeSpan
        ) => new(keys, values, nodeSpan);

        private void Grow()
        {
            var newSize   = keys.Length << 1;
            var newKeys   = new ulong[newSize];
            var newValues = new int[newSize];
            var newMask   = newSize - 1;
            Array.Fill(newKeys,   VoxelMap.INVALID_VOXEL);
            Array.Fill(newValues, -1);
            for (var i = 0; i < keys.Length; ++i)
                if (keys[i] != VoxelMap.INVALID_VOXEL)
                    SetInternal(newKeys, newValues, newMask, keys[i], values[i]);
            keys   = newKeys;
            values = newValues;
            mask   = newMask;
        }

        private static void SetInternal
        (
            ulong[] keys,
            int[]   values,
            int     mask,
            ulong   key,
            int     value
        )
        {
            var idx = (int)(Mix(key) & (uint)mask);
            while (keys[idx] != VoxelMap.INVALID_VOXEL)
                idx = (idx + 1) & mask;
            keys[idx]   = key;
            values[idx] = value;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static uint Mix
        (
            ulong key
        )
        {
            key ^= key >> 33;
            key *= 0xff51afd7ed558ccdUL;
            key ^= key >> 33;
            return (uint)key;
        }

        public ref struct ClosedVoxelEnumerator
        (
            ulong[]                  keys,
            int[]                    values,
            Span<VolumePathfindNode> nodeSpan
        )
        {
            private readonly Span<VolumePathfindNode> nodeSpan = nodeSpan;
            private          int                      index    = -1;

            public ulong Current => keys[index];

            public bool MoveNext()
            {
                while (++index < keys.Length)
                {
                    if (keys[index] != VoxelMap.INVALID_VOXEL && nodeSpan[values[index]].Closed)
                        return true;
                }

                return false;
            }
        }
    }
}

public partial class VoxelPathfind
{
    private List<(ulong voxel, Vector3 p)> RunLongRangeFallback
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        CancellationToken cancel,
        int               recursionDepth = 0
    )
    {
        var coarseExpandedBefore = coarseExpandedNodes;
        var coarsePath           = SearchL1BestEffortPath(fromVoxel, fromPos, toVoxel, toPos, cancel);
        var coarsePhaseExpanded  = coarseExpandedNodes - coarseExpandedBefore;

        if (coarsePath.PathSet.Count == 0)
        {
            ClearL1AreaConstraint();
            logger.Debug("[算路] 飞行体素粗层 best-effort 搜索未产出有效路径");
            return [];
        }

        logger.Debug
        (
            $"[算路] 飞行体素粗层 best-effort 完成：到达终点 = {(coarsePath.ReachedGoal ? 1 : 0)}，目标单元 = {(coarsePath.MixedGoal ? "混合" : "全空")}，粗路径单元 = {coarsePath.PathSet.Count}，扩展节点 = {coarsePath.ExpandedNodes}/{coarsePath.StepBudget}，本轮总扩展 = {coarsePhaseExpanded}，最佳粗距离 = {coarsePath.BestDistance:f3}"
        );

        var guidedCorridorRadius = LONG_RANGE_L1_GUIDED_FULL_SEARCH_CORRIDOR_RADIUS;
        var proxyGoalVoxel = coarsePath.ReachedGoal ?
                                 toVoxel :
                                 coarsePath.OrderedPath[^1];
        var proxyGoalPos = ResolveVoxelCenter(proxyGoalVoxel);

        // 粗搜索未达终点时，尝试把 L1-only 代理目标解析为真实 L2 体素
        if (!coarsePath.ReachedGoal)
        {
            var (resolvedLeaf, leafEmpty) = Volume.FindLeafVoxel(proxyGoalPos);
            if (leafEmpty)
                proxyGoalVoxel = resolvedLeaf;
        }

        BuildL1Corridor(coarsePath.PathSet, guidedCorridorRadius, cancel);
        ComputeL1DistanceFieldFromCoarsePath(coarsePath.OrderedPath, 0f, cancel);

        var proxySearchBudget = LONG_RANGE_GLOBAL_SEARCH_STEP_BUDGET;
        var proxyPath = RunSearchAttempt
        (
            fromVoxel,
            proxyGoalVoxel,
            fromPos,
            proxyGoalPos,
            returnIntermediatePoints,
            proxySearchBudget,
            cancel,
            heuristicWeightOverride: SHORT_RANGE_HEURISTIC_WEIGHT,
            disableAncestorLookBack: true
        );

        if (lastTermination == VolumeSearchTermination.ReachedGoal)
        {
            logger.Debug
            (
                $"[算路] 飞行体素粗层代理搜索完成：访问节点 = {visitedNodes}，粗路径单元 = {coarsePath.PathSet.Count}，引导半径 = {guidedCorridorRadius}，启发式权重 = {heuristicWeight:f2}"
            );
            ClearL1AreaConstraint();

            if (proxyPath.Count == 0)
                return proxyPath;

            var proxyEndpoint = proxyPath[^1];

            if (TryBuildDirectPath(proxyEndpoint.voxel, toVoxel, proxyEndpoint.p, toPos, out var directTail))
            {
                logger.Debug("[算路] 飞行体素粗层代理搜索后直连终点成功");
                return VoxelPathUtil.MergePathSegments(proxyPath, directTail, SCORE_EPSILON);
            }

            var tailPath = RunTailSearchFromProxy
            (
                proxyEndpoint.voxel,
                toVoxel,
                proxyEndpoint.p,
                toPos,
                returnIntermediatePoints,
                coarsePath.ReachedGoal,
                recursionDepth,
                Vector3.DistanceSquared(fromPos, proxyEndpoint.p) > l1Desc.CellSize.LengthSquared(),
                out var usedLongRangeReentry,
                cancel
            );

            if (lastTermination == VolumeSearchTermination.ReachedGoal)
            {
                logger.Debug
                (
                    usedLongRangeReentry ?
                        $"[算路] 飞行体素粗层代理搜索后二次粗搜接力完成：访问节点 = {visitedNodes}，路径点 = {tailPath.Count}" :
                        $"[算路] 飞行体素粗层代理搜索后短程接力完成：访问节点 = {visitedNodes}，路径点 = {tailPath.Count}"
                );
                return VoxelPathUtil.MergePathSegments(proxyPath, tailPath, SCORE_EPSILON);
            }

            logger.Debug
            (
                usedLongRangeReentry ?
                    $"[算路] 飞行体素粗层代理搜索后二次粗搜接力未达终点（{lastTermination}），访问节点 = {visitedNodes}" :
                    $"[算路] 飞行体素粗层代理搜索后短程接力未达终点（{lastTermination}），访问节点 = {visitedNodes}"
            );
            return VoxelPathUtil.MergePathSegments(proxyPath, tailPath, SCORE_EPSILON);
        }

        logger.Debug
        (
            $"[算路] 飞行体素粗层代理搜索未达终点（{lastTermination}），粗路径单元 = {coarsePath.PathSet.Count}，引导半径 = {guidedCorridorRadius}，访问节点 = {visitedNodes}"
        );
        ClearL1AreaConstraint();

        // 最终兜底：代理搜索穷尽时，去掉走廊约束用真实目标做全搜索
        if (!coarsePath.ReachedGoal && lastTermination == VolumeSearchTermination.SearchExhausted)
        {
            logger.Debug("[算路] 飞行体素兜底全搜索：代理搜索穷尽，回退无约束距离场全搜索");
            RetainClosedSetKnowledge();
            ComputeL1DistanceField(toVoxel, toPos, cancel);
            var fallbackPath = RunSearchAttempt
            (
                fromVoxel,
                toVoxel,
                fromPos,
                toPos,
                returnIntermediatePoints,
                LONG_RANGE_GLOBAL_SEARCH_STEP_BUDGET,
                cancel,
                heuristicWeightOverride: LONG_RANGE_HEURISTIC_WEIGHT,
                disableAncestorLookBack: true
            );
            return fallbackPath.Count > 0 ?
                       fallbackPath :
                       proxyPath;
        }

        return proxyPath;
    }

    private List<(ulong voxel, Vector3 p)> RunTailSearchFromProxy
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        bool              coarseReachedGoal,
        int               recursionDepth,
        bool              madeProxyProgress,
        out bool          usedLongRangeReentry,
        CancellationToken cancel
    )
    {
        usedLongRangeReentry = false;
        ClearL1AreaConstraint();
        l1DistanceField = null;
        l0DistanceField = null;

        if (TryBuildDirectPath(fromVoxel, toVoxel, fromPos, toPos, out var directPath))
            return directPath;

        var remainingDistance           = Vector3.Distance(fromPos, toPos);
        var searchRaycast               = remainingDistance <= maxSearchRaycastDistance;
        var allowLongRangeCoarseReentry = madeProxyProgress && recursionDepth < LONG_RANGE_PROXY_COARSE_REENTRY_MAX_DEPTH && !searchRaycast;

        if (searchRaycast)
        {
            var path = RunSearchAttempt(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, RAYCAST_SEARCH_STEP_BUDGET, cancel);
            if (lastTermination != VolumeSearchTermination.ReachedGoal)
                path = RunShortRangeFallback(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel);
            return path;
        }

        if (!coarseReachedGoal)
        {
            logger.Debug
            (
                $"[算路] 飞行体素粗层未触达终点，代理尾段跳过定向走廊：剩余直线距离 = {remainingDistance:f3}，直接回退{(allowLongRangeCoarseReentry ? "二次粗搜" : "真实终点距离场全搜索")}"
            );
        }
        else if (TryCreateGuidedCorridor(fromPos, toPos, out var corridor))
        {
            var corridorPath = RunSearchAttempt
            (
                fromVoxel,
                toVoxel,
                fromPos,
                toPos,
                returnIntermediatePoints,
                LONG_RANGE_GUIDED_PROBE_STEP_BUDGET,
                cancel,
                corridor,
                SHORT_RANGE_FAST_HEURISTIC_WEIGHT,
                disableAncestorLookBack: true,
                allowCoarseSteppingOverride: true
            );

            if (lastTermination == VolumeSearchTermination.ReachedGoal)
            {
                logger.Debug
                (
                    $"[算路] 飞行体素粗层代理后定向走廊搜索完成：访问节点 = {visitedNodes}，走廊半径 = {corridor.HorizontalRadius:f3}，上抬余量 = {corridor.UpwardAllowance:f3}"
                );
                return corridorPath;
            }

            logger.Debug
            (
                guidedCorridorEarlyAbortTriggered ?
                    $"[算路] 飞行体素粗层代理后定向走廊提前回退（进展停滞），访问节点 = {visitedNodes}，最佳距离 = {NodeSpan[bestNodeIndex].HScore:f3}，当前高差余量 = {MathF.Max(NodeSpan[bestNodeIndex].Position.Y - goalPos.Y, 0f):f3}" :
                    $"[算路] 飞行体素粗层代理后定向走廊未达终点（{lastTermination}），回退{(allowLongRangeCoarseReentry ? "二次粗搜" : "真实终点距离场全搜索")}"
            );
        }

        if (allowLongRangeCoarseReentry)
        {
            usedLongRangeReentry = true;
            logger.Debug
            (
                $"[算路] 飞行体素粗层代理后触发二次粗搜：剩余直线距离 = {remainingDistance:f3}，递归深度 = {recursionDepth + 1}/{LONG_RANGE_PROXY_COARSE_REENTRY_MAX_DEPTH}"
            );

            var reentryPath = RunLongRangeFallback(fromVoxel, toVoxel, fromPos, toPos, returnIntermediatePoints, cancel, recursionDepth + 1);
            if (lastTermination == VolumeSearchTermination.ReachedGoal)
                return reentryPath;

            if (reentryPath.Count > 0)
            {
                logger.Debug($"[算路] 飞行体素粗层代理后二次粗搜未达终点（{lastTermination}），返回其最佳结果：路径点 = {reentryPath.Count}");
                return reentryPath;
            }

            logger.Debug("[算路] 飞行体素粗层代理后二次粗搜未产出有效路径，回退真实终点距离场全搜索");
            usedLongRangeReentry = false;
        }

        ComputeL1DistanceField(toVoxel, toPos, cancel);
        return RunSearchAttempt
        (
            fromVoxel,
            toVoxel,
            fromPos,
            toPos,
            returnIntermediatePoints,
            LONG_RANGE_GLOBAL_SEARCH_STEP_BUDGET,
            cancel,
            heuristicWeightOverride: LONG_RANGE_HEURISTIC_WEIGHT
        );
    }

    private List<(ulong voxel, Vector3 p)> RunShortRangeFallback
    (
        ulong             fromVoxel,
        ulong             toVoxel,
        Vector3           fromPos,
        Vector3           toPos,
        bool              returnIntermediatePoints,
        CancellationToken cancel
    )
    {
        var useExploratoryHeuristic = ShouldUseShortRangeExploratoryHeuristic(fromPos, toPos);
        var fallbackHeuristicWeight = useExploratoryHeuristic ?
                                          LONG_RANGE_HEURISTIC_WEIGHT :
                                          SHORT_RANGE_HEURISTIC_WEIGHT;

        logger.Debug
        (
            $"[算路] 飞行体素短距搜索进入拓扑回退：直线距离 = {Vector3.Distance(fromPos, toPos):f3}，首轮终止 = {lastTermination}，首轮访问节点 = {visitedNodes}，LoS 检查 = {lineOfSightChecks}，探索式启发 = {(useExploratoryHeuristic ? "是" : "否")}"
        );

        var l1Path = SearchL1CoarsePath(fromVoxel, fromPos, toVoxel, toPos, cancel);

        switch (l1Path)
        {
            case { Count: > 1 }:
            {
                BuildL1Corridor(l1Path, 4, cancel);
                var constrainedPath = RunSearchAttempt
                (
                    fromVoxel,
                    toVoxel,
                    fromPos,
                    toPos,
                    returnIntermediatePoints,
                    DEFAULT_MAX_SEARCH_STEPS,
                    cancel,
                    heuristicWeightOverride: fallbackHeuristicWeight
                );

                if (lastTermination == VolumeSearchTermination.ReachedGoal)
                {
                    logger.Debug
                    (
                        $"[算路] 飞行体素短距 L1 约束搜索完成：访问节点 = {visitedNodes}，L1 路径单元 = {l1Path.Count}，启发式权重 = {heuristicWeight:f2}"
                    );
                    return constrainedPath;
                }

                logger.Debug
                (
                    $"[算路] 飞行体素短距 L1 约束搜索未达终点（{lastTermination}），回退 L1 距离场全搜索"
                );
                l1PathSet = null;
                l0PathSet = null;
                break;
            }
            case { Count: 1 }:
                logger.Debug("[算路] 飞行体素短距起终点位于同一 L1 单元，跳过 L1 约束，直接使用距离场回退");
                break;
            default:
                logger.Debug("[算路] 飞行体素短距 L1 粗搜索未找到路径，直接使用距离场回退");
                break;
        }

        if (l1DistanceField is not { Count: > 0 })
            ComputeL1DistanceField(toVoxel, toPos, cancel);

        return RunSearchAttempt
        (
            fromVoxel,
            toVoxel,
            fromPos,
            toPos,
            returnIntermediatePoints,
            DEFAULT_MAX_SEARCH_STEPS,
            cancel,
            heuristicWeightOverride: fallbackHeuristicWeight
        );
    }
}

public partial class VoxelPathfind
{
    private readonly Lock                            sync         = new();
    private readonly Dictionary<ulong, ulong[]>      regionByTile = [];
    private readonly Dictionary<ulong, List<ushort>> regionCells  = [];
    private readonly Dictionary<ulong, ushort>       regionFaces  = [];

    internal Vector3? FindNearestConnectedPoint
        (ulong source, Vector3 point, Vector3 halfExtent, IReadOnlySet<VoxelTopologyIndex.TopologyRegion>? reachableRegions = null)
    {
        lock (sync)
        {
            var searchMin    = point - halfExtent;
            var searchMax    = point + halfExtent;
            var sourceRegion = ResolveTopologyRegion(source);
            var sourceBounds = Volume.VoxelBounds(source, 0);
            var sourcePoint  = (sourceBounds.min + sourceBounds.max) * 0.5f;
            var candidates   = new PriorityQueue<TopologyCandidate, float>();

            foreach (var tileCandidate in EnumerateRootTiles(point, searchMin, searchMax))
            {
                var connected = TakeConnectedCandidate(sourceRegion, sourcePoint, candidates, tileCandidate.Distance, reachableRegions);
                if (connected.HasValue)
                    return connected;

                var tile      = GetTopologyTile(tileCandidate.Tile);
                var points    = new Vector3[tile.Regions.Length];
                var distances = new float[tile.Regions.Length];
                Array.Fill(distances, float.PositiveInfinity);

                if (tile.Columns.Length == 0)
                    AddCandidate(VoxelMap.EncodeIndex(tileCandidate.Tile), 0);
                else
                {
                    var inset     = l2Desc.CellSize * 0.25f;
                    var intervals = new Stack<(int Start, int End)>();

                    for (var column = 0; column < tile.Columns.Length - 1; column++)
                    for (var runIndex = tile.Columns[column]; runIndex < tile.Columns[column + 1]; runIndex++)
                    {
                        var run = tile.Runs[runIndex];
                        if (reachableRegions != null && !reachableRegions.Contains(new(tileCandidate.Tile, run.Component)))
                            continue;

                        var cellX = column % tile.SizeX;
                        var cellZ = column / tile.SizeX;
                        intervals.Push((run.Start, run.End));

                        while (intervals.TryPop(out var interval))
                        {
                            var runMin = tile.Min + (new Vector3(cellX,     interval.Start, cellZ)     * l2Desc.CellSize);
                            var runMax = tile.Min + (new Vector3(cellX + 1, interval.End,   cellZ + 1) * l2Desc.CellSize);
                            var min    = Vector3.Max(runMin, searchMin);
                            var max    = Vector3.Min(runMax, searchMax);
                            if (min.X > max.X || min.Y > max.Y || min.Z > max.Z)
                                continue;
                            var nearest = Vector3.Clamp(point, min, max);
                            if (Vector3.DistanceSquared(point, nearest) >= distances[run.Component])
                                continue;

                            var probe = Vector3.Clamp(nearest, runMin + inset, runMax - inset);
                            var voxel = Volume.FindLeafVoxel(probe).voxel;
                            AddCandidate(voxel, run.Component);
                            var bounds = Volume.VoxelBounds(voxel, 0);
                            var first  = Math.Clamp((int)MathF.Round((bounds.min.Y - tile.Min.Y) * l2Desc.InvCellSize.Y), interval.Start, interval.End);
                            var last   = Math.Clamp((int)MathF.Round((bounds.max.Y - tile.Min.Y) * l2Desc.InvCellSize.Y), interval.Start, interval.End);
                            if (first > interval.Start)
                                intervals.Push((interval.Start, first));
                            if (last < interval.End)
                                intervals.Push((last, interval.End));
                        }
                    }
                }

                for (var component = 0; component < distances.Length; component++)
                    if (float.IsFinite(distances[component]))
                        candidates.Enqueue(new(new(tileCandidate.Tile, component), points[component]), distances[component]);

                continue;

                void AddCandidate(ulong voxel, int component)
                {
                    var bounds = Volume.VoxelBounds(voxel, 0.1f);
                    var min    = Vector3.Max(bounds.min, searchMin);
                    var max    = Vector3.Min(bounds.max, searchMax);
                    if (min.X > max.X || min.Y > max.Y || min.Z > max.Z)
                        return;

                    var candidate = Vector3.Clamp(point, min, max);
                    var distance  = Vector3.DistanceSquared(point, candidate);
                    if (distance >= distances[component])
                        return;
                    distances[component] = distance;
                    points[component]    = candidate;
                }
            }

            return TakeConnectedCandidate(sourceRegion, sourcePoint, candidates, float.PositiveInfinity, reachableRegions);
        }
    }

    private Vector3? TakeConnectedCandidate
    (
        VoxelTopologyIndex.TopologyRegion                source,
        Vector3                                          sourcePoint,
        PriorityQueue<TopologyCandidate, float>          candidates,
        float                                            maxDistance,
        IReadOnlySet<VoxelTopologyIndex.TopologyRegion>? reachableRegions
    )
    {
        while (candidates.TryPeek(out var candidate, out var distance) && distance <= maxDistance)
        {
            candidates.Dequeue();
            var connected = reachableRegions?.Contains(candidate.Region) ??
                            AreTopologyRegionsConnected(source, candidate.Region, sourcePoint, candidate.Point);
            if (connected)
                return candidate.Point;
        }

        return null;
    }

    private IEnumerable<(ushort Tile, float Distance)> EnumerateRootTiles(Vector3 point, Vector3 searchMin, Vector3 searchMax)
    {
        Volume.EnsureMaterialized();
        var minCell  = l0Desc.ClampMin(Volume.WorldToRootVoxel(searchMin));
        var maxCell  = l0Desc.ClampMax(Volume.WorldToRootVoxel(searchMax));
        var frontier = new PriorityQueue<VoxelRange, float>();
        Enqueue(new(new(minCell.x, minCell.y, minCell.z), new(maxCell.x, maxCell.y, maxCell.z)));

        while (frontier.TryDequeue(out var current, out var distance))
        {
            if (current.Min == current.Max)
            {
                var index = l0Desc.VoxelToIndex((int)current.Min.X, (int)current.Min.Y, (int)current.Min.Z);
                yield return (index, distance);
                continue;
            }

            var extent   = (current.Max - current.Min) * l0Desc.CellSize;
            var lowerMax = current.Max;
            var upperMin = current.Min;

            if (extent.X >= extent.Y && extent.X >= extent.Z)
            {
                lowerMax.X = MathF.Floor((current.Min.X + current.Max.X) * 0.5f);
                upperMin.X = lowerMax.X + 1;
            }
            else if (extent.Y >= extent.Z)
            {
                lowerMax.Y = MathF.Floor((current.Min.Y + current.Max.Y) * 0.5f);
                upperMin.Y = lowerMax.Y + 1;
            }
            else
            {
                lowerMax.Z = MathF.Floor((current.Min.Z + current.Max.Z) * 0.5f);
                upperMin.Z = lowerMax.Z + 1;
            }

            Enqueue(current with { Max = lowerMax });
            Enqueue(current with { Min = upperMin });
        }

        yield break;

        void Enqueue(VoxelRange range)
        {
            if (range.Min.X > range.Max.X || range.Min.Y > range.Max.Y || range.Min.Z > range.Max.Z)
                return;

            var inset = Vector3.Zero;

            if (range.Min == range.Max)
            {
                var index = l0Desc.VoxelToIndex((int)range.Min.X, (int)range.Min.Y, (int)range.Min.Z);
                var cell  = Volume.GetL0Cell(index);
                if (cell == VoxelMap.CELL_SOLID)
                    return;

                if (cell == VoxelMap.CELL_EMPTY)
                    inset = new(0.1f);
            }

            var min = Vector3.Max(Volume.BoundsMin                                                 + (range.Min * l0Desc.CellSize) + inset, searchMin);
            var max = Vector3.Min(Volume.BoundsMin + ((range.Max + Vector3.One) * l0Desc.CellSize) - inset, searchMax);
            if (min.X > max.X || min.Y > max.Y || min.Z > max.Z)
                return;

            frontier.Enqueue(range, Vector3.DistanceSquared(point, Vector3.Clamp(point, min, max)));
        }
    }

    private ulong ResolveRegion(ulong voxel)
    {
        Volume.EnsureMaterialized();
        var encoded   = voxel;
        var rootIndex = VoxelMap.DecodeIndex(ref encoded);
        var tileIndex = VoxelMap.DecodeIndex(ref encoded);
        var l0Cell    = Volume.GetL0Cell(rootIndex);

        if (l0Cell == VoxelMap.CELL_EMPTY)
            return VoxelMap.EncodeIndex(rootIndex);

        var l1BlockIndex = l0Cell - 1;
        var parent       = VoxelMap.EncodeIndex(rootIndex, VoxelMap.EncodeIndex(tileIndex));
        var l1Cell       = Volume.GetL1Cell(l1BlockIndex, tileIndex);

        if (l1Cell == VoxelMap.CELL_EMPTY)
            return parent;

        var l2BlockIndex = l1Cell - 1;
        var level        = l2Desc;
        var seed         = VoxelMap.DecodeIndex(ref encoded);

        if (!regionByTile.TryGetValue(parent, out var labels))
        {
            labels = new ulong[level.NumCellsTotal];
            regionByTile.Add(parent, labels);
        }

        if (labels[seed] != 0)
            return labels[seed];

        var frontier = new Queue<ushort>();
        labels[seed] = voxel;
        var cells = new List<ushort>();
        regionCells.Add(voxel, cells);
        ushort faces = 0;
        frontier.Enqueue(seed);

        while (frontier.TryDequeue(out var current))
        {
            var coordinates = level.IndexToVoxel(current);
            cells.Add(current);
            if (coordinates.y == 0)
                faces |= 1 << L1_FACE_NEG_Y;
            if (coordinates.y == level.NumCellsY - 1)
                faces |= 1 << L1_FACE_POS_Y;
            if (coordinates.x == 0)
                faces |= 1 << L1_FACE_NEG_X;
            if (coordinates.x == level.NumCellsX - 1)
                faces |= 1 << L1_FACE_POS_X;
            if (coordinates.z == 0)
                faces |= 1 << L1_FACE_NEG_Z;
            if (coordinates.z == level.NumCellsZ - 1)
                faces |= 1 << L1_FACE_POS_Z;

            for (var direction = 0; direction < 6; direction++)
            {
                var offsetX = direction switch { 0 => -1, 1 => 1, _ => 0 };
                var offsetY = direction switch { 2 => -1, 3 => 1, _ => 0 };
                var offsetZ = direction switch { 4 => -1, 5 => 1, _ => 0 };
                var nextX   = coordinates.x + offsetX;
                var nextY   = coordinates.y + offsetY;
                var nextZ   = coordinates.z + offsetZ;

                if (!level.InBounds(nextX, nextY, nextZ))
                    continue;

                var index = level.VoxelToIndex(nextX, nextY, nextZ);
                if (Volume.IsL2CellSolid(l2BlockIndex, index))
                    continue;

                if (labels[index] != 0)
                    continue;

                labels[index] = voxel;
                frontier.Enqueue(index);
            }
        }

        regionFaces.Add(voxel, faces);
        return voxel;
    }

    private readonly record struct VoxelRange
    (
        Vector3 Min,
        Vector3 Max
    );

    private readonly record struct TopologyCandidate
    (
        VoxelTopologyIndex.TopologyRegion Region,
        Vector3                           Point
    );
}
