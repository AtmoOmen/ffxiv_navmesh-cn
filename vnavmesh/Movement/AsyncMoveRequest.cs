using System.Numerics;
using vnavmesh.Build;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Internal;
using vnavmesh.Movement.Execution;
using vnavmesh.Movement.Planning;
using vnavmesh.Query;

namespace vnavmesh.Movement;

public class AsyncMoveRequest : IDisposable
{
    private const float DUPLICATE_REQUEST_DISTANCE_SQ = 0.000001f;

    private readonly PluginConfig             config;
    private readonly NavmeshManager           manager;
    private readonly MovementPlanExecutor     executor;
    private readonly PathPlanStore            planStore;
    private readonly MovementPlanBuilder      planBuilder = new();
    private          Task<PostprocessedPath>? pendingTask;
    private          CancellationTokenSource? pendingTaskCancelSource;
    private          PendingMoveRequest?      pendingMoveRequest;
    private          ExternalMoveRequest?     activeExternalMoveRequest;
    private          RecoveryRetry?           recoveryRetry;

    public bool TaskInProgress => pendingTask != null;

    public bool IsBusy =>
        pendingTask   != null ||
        recoveryRetry != null ||
        executor.IsRunning;

    public AsyncMoveRequest
    (
        PluginConfig         config,
        NavmeshManager       manager,
        MovementPlanExecutor executor,
        PathPlanStore        planStore
    )
    {
        this.config    = config;
        this.manager   = manager;
        this.executor  = executor;
        this.planStore = planStore;
        this.executor.OnMovementFailure += failure =>
        {
            switch (failure.Reason)
            {
                case MovementFailureReason.RepathRequiredAfterUnstuck:
                    Service.Log.Information($"[自动防卡] 随机位移结束，开始重新算路：目标 = {failure.RequestedDestination:f3}");
                    MoveToInternal
                    (
                        failure.RequestedDestination,
                        failure.RequestedMode == NavigationMode.Flight,
                        failure.DestinationTolerance,
                        PathRequestOrigin.RepathAfterUnstuck
                    );
                    break;
                case MovementFailureReason.RepathRequired:
                    Service.Log.Information($"[自动算路] 检测到 ConditionFlag.Unknown101 消失，开始重新算路：目标 = {failure.RequestedDestination:f3}");
                    MoveToInternal
                    (
                        failure.RequestedDestination,
                        failure.RequestedMode == NavigationMode.Flight,
                        failure.DestinationTolerance,
                        PathRequestOrigin.RepathAfterConditionChange
                    );
                    break;
            }
        };
    }

    public void Dispose()
    {
        pendingTaskCancelSource?.Cancel();

        if (pendingTask != null)
        {
            if (!pendingTask.IsCompleted)
                pendingTask.Wait();
            pendingTask.Dispose();
            pendingTask = null;
        }

        pendingTaskCancelSource?.Dispose();
        pendingTaskCancelSource = null;
        GC.SuppressFinalize(this);
    }

    public void Update()
    {
        if (pendingTask == null && recoveryRetry == null && !executor.IsRunning)
        {
            activeExternalMoveRequest = null;
        }

        if (recoveryRetry is { } scheduled && pendingTask == null && DateTime.Now >= scheduled.ExecuteAt)
        {
            recoveryRetry = null;
            executor.Stop();
            Service.Log.Information($"[自动防卡] 随机位移完成，重新算路：目标 = {scheduled.Destination:f3}");
            MoveToInternal(scheduled.Destination, scheduled.Fly, scheduled.Range, PathRequestOrigin.RepathAfterUnstuck);
        }

        if (pendingTask is { IsCompleted: true })
        {
            Service.Log.Information("算路任务已完成");

            try
            {
                var result  = pendingTask.Result;
                var request = pendingMoveRequest;

                if (result.Succeeded)
                {
                    executor.Execute(BuildPlan(result));
                    activeExternalMoveRequest =
                        request is { Origin: PathRequestOrigin.Normal or PathRequestOrigin.RepathAfterConditionChange } ?
                            new(result.RequestedDestination, request.Value.Fly, request.Value.Range) :
                            null;
                    recoveryRetry = null;
                }
                else if (request is { Origin: PathRequestOrigin.RepathAfterUnstuck })
                {
                    HandleFailedRepathAfterUnstuck(request.Value);
                }
                else
                {
                    activeExternalMoveRequest = null;
                }
            }
            catch (OperationCanceledException)
            {
                activeExternalMoveRequest = null;
            }
            catch (Exception ex)
            {
                activeExternalMoveRequest = null;
                Plugin.DuoLog(ex, "算路失败");
            }

            pendingTask.Dispose();
            pendingTask = null;
            pendingTaskCancelSource?.Dispose();
            pendingTaskCancelSource = null;
            pendingMoveRequest      = null;
        }
    }

    public NavigationMoveState GetState()
    {
        if (!IsBusy)
            return NavigationMoveState.Idle;

        if (!executor.MovementAllowed)
            return NavigationMoveState.Paused;

        if (executor.IsUnstucking ||
            recoveryRetry != null)
            return NavigationMoveState.Unstucking;

        return pendingTask != null ?
                   NavigationMoveState.Planning :
                   NavigationMoveState.Moving;
    }

    public bool Execute
    (
        ulong planID
    )
    {
        if (!planStore.TryConsume(planID, out var path) ||
            !path.Succeeded)
            return false;

        recoveryRetry = null;
        CancelPendingPathfind();
        executor.Execute(BuildPlan(path));
        activeExternalMoveRequest = new(path.RequestedDestination, path.RequestedMode == NavigationMode.Flight, path.DestinationTolerance);
        return true;
    }

    public bool MoveTo
    (
        Vector3 dest,
        bool    fly,
        float   range = 0
    ) =>
        MoveToInternal(dest, fly, range, PathRequestOrigin.Normal);

    public bool MoveToFlag
    (
        bool  fly,
        float range = 0
    )
    {
        if (manager.Query == null ||
            !manager.Query.TryGetFlagMarker(out var from, out var flagMarker))
            return false;

        var resolvedDestinationTolerance = range > 0 ?
                                               range :
                                               config.PathTolerance;

        if (IsDuplicateExternalRequest(new(flagMarker, fly, resolvedDestinationTolerance)))
        {
            Service.Log.Debug($"忽略重复 {(fly ? "飞行" : "地面")} 旗标移动请求：坐标 = ({flagMarker.X:f1}, {flagMarker.Z:f1})");
            return true;
        }

        if (pendingTask != null)
            CancelPendingPathfind();

        recoveryRetry = null;
        var toleranceStr = resolvedDestinationTolerance > 0 ?
                               $"，终点容差 = {resolvedDestinationTolerance:f3}" :
                               "";
        Service.Log.Info($"已排队 {(fly ? "飞行" : "地面")} 旗标移动：坐标 = ({flagMarker.X:f1}, {flagMarker.Z:f1}){toleranceStr}");
        pendingTaskCancelSource = new();
        pendingTask             = manager.QueryFlagPathDetailed(from, flagMarker, fly, resolvedDestinationTolerance, pendingTaskCancelSource.Token);
        pendingMoveRequest      = new(flagMarker, fly, resolvedDestinationTolerance, PathRequestOrigin.Normal);
        return true;
    }

    public void Stop()
    {
        recoveryRetry             = null;
        pendingMoveRequest        = null;
        activeExternalMoveRequest = null;
        executor.Stop();
        CancelPendingPathfind();
    }

    private void CancelPendingPathfind()
    {
        var previousCancelSource = pendingTaskCancelSource;
        var previousTask         = pendingTask;

        pendingTaskCancelSource = null;
        pendingTask             = null;
        pendingMoveRequest      = null;

        previousCancelSource?.Cancel();

        if (previousTask is { IsCompleted: true })
            previousTask.Dispose();

        previousCancelSource?.Dispose();
    }

    private bool MoveToInternal
    (
        Vector3           dest,
        bool              fly,
        float             range,
        PathRequestOrigin origin
    )
    {
        var resolvedDestinationTolerance = range > 0 ?
                                               range :
                                               config.PathTolerance;
        var externalRequest = new ExternalMoveRequest(dest, fly, resolvedDestinationTolerance);

        if (origin == PathRequestOrigin.Normal &&
            IsDuplicateExternalRequest(externalRequest))
        {
            Service.Log.Debug($"忽略重复 {(fly ? "飞行" : "地面")} 移动请求：目标 = {dest:f3}");
            return true;
        }

        if (pendingTask != null)
            CancelPendingPathfind();

        recoveryRetry = null;
        var toleranceStr = resolvedDestinationTolerance > 0 ?
                               $"，终点容差 = {resolvedDestinationTolerance:f3}" :
                               "";
        Service.Log.Info($"已排队 {(fly ? "飞行" : "地面")} 移动：目标 = {dest:f3}{toleranceStr}");
        pendingTaskCancelSource = new();
        pendingTask = manager.QueryPathDetailed
            (NavmeshQuery.ReferencePosition, dest, fly, resolvedDestinationTolerance, externalCancel: pendingTaskCancelSource.Token);
        pendingMoveRequest = new(dest, fly, resolvedDestinationTolerance, origin);
        return true;
    }

    private MovementPlan BuildPlan
    (
        PostprocessedPath result
    )
        => planBuilder.Build(result);

    private bool IsDuplicateExternalRequest
    (
        ExternalMoveRequest request
    )
        => IsEquivalentExternalRequest(pendingMoveRequest, request) || IsEquivalentExternalRequest(activeExternalMoveRequest, request);

    private static bool IsEquivalentExternalRequest
    (
        PendingMoveRequest? existing,
        ExternalMoveRequest request
    )
    {
        if (existing is not { } current)
            return false;

        return current.Origin is PathRequestOrigin.Normal or PathRequestOrigin.RepathAfterConditionChange &&
               IsEquivalentExternalRequest(new ExternalMoveRequest(current.Destination, current.Fly, current.Range), request);
    }

    private static bool IsEquivalentExternalRequest
    (
        ExternalMoveRequest? existing,
        ExternalMoveRequest  request
    )
    {
        if (existing is not { } current)
            return false;

        return current.Fly                                                       == request.Fly   &&
               MathF.Abs(current.Range - request.Range)                          <= float.Epsilon &&
               Vector3.DistanceSquared(current.Destination, request.Destination) <= DUPLICATE_REQUEST_DISTANCE_SQ;
    }

    private void HandleFailedRepathAfterUnstuck
    (
        PendingMoveRequest request
    )
    {
        if (Service.ObjectTable.LocalPlayer is not { } player)
        {
            Service.Log.Warning("[自动防卡] 重新算路失败，且当前不存在本地玩家，无法继续执行随机位移");
            return;
        }

        if (manager.Query is not { } query)
        {
            Service.Log.Warning("[自动防卡] 重新算路失败，且导航查询不可用，无法继续执行随机位移");
            return;
        }

        if (!MovementUnstuckController.TryResolveRecoveryTarget(query, player.Position, request.Fly, out var recoveryTarget))
        {
            Service.Log.Warning("[自动防卡] 重新算路失败，且未找到新的随机位移目标点");
            return;
        }

        Service.Log.Warning($"[自动防卡] 新位置算路失败，继续随机位移 1 秒后再次重算：临时目标 = {recoveryTarget:f3}");
        executor.Move([recoveryTarget], !request.Fly, goalPosition: request.Destination, tolerance: request.Range);
        recoveryRetry = new(request.Destination, request.Fly, request.Range, DateTime.Now.AddSeconds(1));
    }

    private enum PathRequestOrigin
    {
        Normal,
        RepathAfterUnstuck,
        RepathAfterConditionChange
    }

    private readonly record struct ExternalMoveRequest
    (
        Vector3 Destination,
        bool    Fly,
        float   Range
    );

    private readonly record struct PendingMoveRequest
    (
        Vector3           Destination,
        bool              Fly,
        float             Range,
        PathRequestOrigin Origin
    );

    private readonly record struct RecoveryRetry
    (
        Vector3  Destination,
        bool     Fly,
        float    Range,
        DateTime ExecuteAt
    );
}
