using System.Numerics;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Ground;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Build.Ground.Models;
using vnavmesh.Core.Extensions;
using vnavmesh.Core.Utils;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Logging;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Core.Navigation.Ground.Models;
using vnavmesh.Core.Navigation.Planning;

namespace vnavmesh.Core.Navigation.Ground;

using static DtDetour;

public sealed class NavmeshGroundQuery
(
    RoutePlanner query
)
{
    private readonly INavigationLogger logger = query.Logger;

    private const int MAX_STRAIGHT_PATH_POINTS = 256;

    private long groundQueryCount;
    private long failedGroundQueryCount;
    private long partialGroundQueryCount;
    private long reachedWithinRangeQueryCount;

    internal PlannerResult PlanMeshPathDetailed
    (
        Vector3           from,
        Vector3           to,
        float             range,
        CancellationToken cancel,
        Vector3?          avoidCenter = null,
        float             avoidRadius = 0
    )
    {
        Interlocked.Increment(ref groundQueryCount);
        query.LastPath.Clear();
        cancel.ThrowIfCancellationRequested();

        var timer    = StopWatchTimer.Create();
        var startRef = query.FindNearestMeshPoly(from, allowUnreachable: false);
        var endRef   = query.FindNearestMeshPoly(to,   allowUnreachable: false);

        if (startRef == 0 || endRef == 0)
            return LogMeshFailure(from, to, startRef, endRef, 0, range, "无法定位起点或终点的可达导航多边形");

        if (!TryClosestPointOnPolyWithFlags(from, startRef, out var projectedStart, out _))
            return LogMeshFailure(from, to, startRef, endRef, 0, range, "无法投影起点到导航多边形");

        if (!TryClosestPointOnPolyWithFlags(to, endRef, out var projectedEnd, out _))
            return LogMeshFailure(from, to, startRef, endRef, 0, range, "无法投影终点到导航多边形");

        cancel.ThrowIfCancellationRequested();

        var pathFilter = avoidRadius > 0 && avoidCenter is { } center && AvoidanceSphere.SegmentEntersAvoid(from, to, center, avoidRadius) ?
                             new GroundAreaCostFilter
                                 (query.NavmeshData, avoidCenter: center, avoidRadius: avoidRadius, allowedStartRef: startRef, allowedEndRef: endRef) :
                             query.GroundAreaFilter;
        var pathStatus = FindPath
        (
            query.MeshQuery,
            startRef,
            endRef,
            projectedStart.ToRecast(),
            projectedEnd.ToRecast(),
            pathFilter,
            out var corridor
        );
        if (pathStatus.Failed() || corridor.Count == 0)
            return LogMeshFailure(from, to, startRef, endRef, 0, range, $"FindPath 失败: {pathStatus}");

        cancel.ThrowIfCancellationRequested();

        if (!TryFindStraightPath
            (
                query.MeshQuery,
                projectedStart.ToRecast(),
                projectedEnd.ToRecast(),
                corridor,
                0,
                out var straightPath,
                out var straightPathCount
            ))
            return LogMeshFailure(from, to, startRef, endRef, corridor[^1], range, "FindStraightPath 失败");

        var lastPoly         = corridor[^1];
        var finalDestination = straightPath[straightPathCount - 1].pos.ToSystem();
        var resultStatus     = ResolveStatus(lastPoly, endRef, finalDestination, to, range);
        var segment          = BuildGroundMeshCorridorSegment(from, projectedStart, finalDestination, corridor);
        var plannerResult    = BuildGroundPlannerResult(to, range, resultStatus, finalDestination, [segment]);

        query.LastPath.AddRange(corridor);
        cancel.ThrowIfCancellationRequested();

        LogMeshResult(from, plannerResult, startRef, endRef, lastPoly, timer.Value());
        return plannerResult;
    }

    internal GroundPathDiagnosticsSnapshot GetGroundDiagnostics() =>
        new()
        {
            GroundQueries               = Interlocked.Read(ref groundQueryCount),
            FailedQueries               = Interlocked.Read(ref failedGroundQueryCount),
            PartialQueries              = Interlocked.Read(ref partialGroundQueryCount),
            ReachedWithinRangeQueries   = Interlocked.Read(ref reachedWithinRangeQueryCount),
            GeneratedClimbLinksAccepted = query.NavmeshData.GeneratedClimbDownLinkCount,
            GeneratedJumpLinksAccepted  = query.NavmeshData.GeneratedEdgeJumpLinkCount
        };

    private bool TryClosestPointOnPolyWithFlags
    (
        Vector3     point,
        long        poly,
        out Vector3 closestPoint,
        out bool    isOverPoly
    )
    {
        if (query.MeshQuery.ClosestPointOnPoly(poly, point.ToRecast(), out var closest, out isOverPoly).Succeeded())
        {
            closestPoint = closest.ToSystem();
            return true;
        }

        closestPoint = default;
        isOverPoly   = false;
        return false;
    }

    private void LogMeshResult
    (
        Vector3       from,
        PlannerResult result,
        long          startRef,
        long          endRef,
        long          lastPoly,
        TimeSpan      duration
    )
    {
        var message =
            $"地面算路完成："                                  +
            $"状态 = {result.Status}，"                    +
            $"起点 = {from:f3}，"                          +
            $"请求终点 = {result.RequestedDestination:f3}，" +
            $"实际终点 = {result.FinalDestination:f3}，"     +
            $"多边形 = {startRef:X} -> {endRef:X}，"        +
            $"最后可达 = {lastPoly:X}，"                     +
            $"容差 = {result.DestinationTolerance:f3}，"   +
            $"耗时 = {duration.TotalSeconds:f3} 秒，"       +
            $"粗路径段 = {result.Segments.Count}";

        switch (result.Status)
        {
            case PathfindStatus.Partial:
                Interlocked.Increment(ref partialGroundQueryCount);
                logger.Warning(message);
                break;
            case PathfindStatus.ReachedWithinRange:
                Interlocked.Increment(ref reachedWithinRangeQueryCount);
                logger.Debug(message);
                break;
            case PathfindStatus.Failed:
                Interlocked.Increment(ref failedGroundQueryCount);
                logger.Error(message);
                break;
            default:
                logger.Debug(message);
                break;
        }

        logger.Debug($"[算路] straight path corridor = {string.Join(", ", query.LastPath.Select(polyRef => polyRef.ToString("X")))}");
    }

    private PlannerResult LogMeshFailure
    (
        Vector3 from,
        Vector3 to,
        long    startRef,
        long    endRef,
        long    lastPoly,
        float   range,
        string  reason
    )
    {
        Interlocked.Increment(ref failedGroundQueryCount);
        var lastPolyText = lastPoly != 0 ?
                               lastPoly.ToString("X") :
                               "<none>";
        logger.Error
        (
            $"地面算路失败："                           +
            $"起点 = {from:f3}，"                   +
            $"请求终点 = {to:f3}，"                   +
            $"多边形 = {startRef:X} -> {endRef:X}，" +
            $"最后可达 = {lastPolyText}，"            +
            $"容差 = {range:f3}，"                  +
            $"原因 = {reason}"
        );
        return new()
        {
            Status               = PathfindStatus.Failed,
            RequestedMode        = NavigationMode.Ground,
            RequestedDestination = to,
            FinalDestination     = to,
            DestinationTolerance = range
        };
    }

    private static PathfindStatus ResolveStatus
    (
        long    lastPoly,
        long    endRef,
        Vector3 finalDestination,
        Vector3 requestedTarget,
        float   range
    )
    {
        if (lastPoly == endRef)
            return PathfindStatus.Complete;

        if (range > 0 && Vector3.Distance(finalDestination, requestedTarget) <= range)
            return PathfindStatus.ReachedWithinRange;

        return PathfindStatus.Partial;
    }

    private static bool TryFindStraightPath
    (
        DtNavMeshQuery       meshQuery,
        RcVec3f              startPos,
        RcVec3f              endPos,
        List<long>           corridor,
        int                  straightPathOptions,
        out DtStraightPath[] straightPath,
        out int              count
    )
    {
        straightPath = new DtStraightPath[MAX_STRAIGHT_PATH_POINTS];
        count        = 0;

        if (corridor.Count == 0)
            return false;

        var status = meshQuery.FindStraightPath(startPos, endPos, [.. corridor], corridor.Count, straightPath, out count, straightPath.Length, straightPathOptions);
        return status.Succeeded() && count > 0;
    }

    private static DtStatus FindPath
    (
        DtNavMeshQuery query,
        long           startRef,
        long           endRef,
        RcVec3f        startPos,
        RcVec3f        endPos,
        IDtQueryFilter filter,
        out List<long> corridor
    )
    {
        corridor = [];
        var scale = filter is GroundAreaCostFilter groundFilter && groundFilter.RequiresZeroHeuristic ?
                        0f :
                        DtDefaultQueryHeuristic.H_SCALE;
        return BidirectionalGroundPathSearch.FindPath
        (
            query,
            startRef,
            endRef,
            startPos,
            endPos,
            filter,
            scale,
            corridor
        );
    }

    private static PlannerResult BuildGroundPlannerResult
    (
        Vector3                           requestedTarget,
        float                             range,
        PathfindStatus                    status,
        Vector3                           finalDestination,
        IReadOnlyList<PlannerPathSegment> segments
    ) =>
        new()
        {
            Status               = status,
            RequestedMode        = NavigationMode.Ground,
            RequestedDestination = requestedTarget,
            FinalDestination     = finalDestination,
            DestinationTolerance = range,
            Segments             = segments
        };

    private static PlannerPathSegment BuildGroundMeshCorridorSegment
    (
        Vector3             traversalStartPosition,
        Vector3             projectedStart,
        Vector3             finalDestination,
        IReadOnlyList<long> corridor
    ) =>
        new()
        {
            NavigationMode           = NavigationMode.Ground,
            SegmentKind            = NavigationSegmentKind.GroundTraverse,
            AllowVerticalControl   = false,
            GeometryKind           = PlannerSegmentGeometryKind.MeshCorridor,
            TraversalStartPosition = traversalStartPosition,
            StartPosition          = projectedStart,
            EndPosition            = finalDestination,
            Corridor               = [.. corridor]
        };
}
