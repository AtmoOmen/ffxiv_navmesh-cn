using System.Numerics;
using vnavmesh.Build;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Movement;
using vnavmesh.Movement.Execution;

namespace vnavmesh.Internal;

internal sealed class PluginIPC : IDisposable
{
    private const string IPC_PREFIX = "Navex.";

    private readonly NavmeshManager navmeshManager;
    private readonly PathPlanStore  planStore;
    private readonly List<Action>   disposeActions = [];

    public PluginIPC
    (
        NavmeshManager       navmeshManager,
        PathPlanStore        planStore,
        MovementPlanExecutor movementExecutor,
        AsyncMoveRequest     move
    )
    {
        this.navmeshManager = navmeshManager;
        this.planStore      = planStore;

        RegisterFunc("Mesh.IsReady",       () => navmeshManager.Navmesh != null);
        RegisterFunc("Mesh.BuildProgress", () => navmeshManager.LoadTaskProgress);
        RegisterFunc("Mesh.Reload",        () => navmeshManager.Reload(true));
        RegisterFunc("Mesh.Rebuild",       () => navmeshManager.Reload(false));

        RegisterFunc
        (
            "Query.Mesh.NearestPoint",
            (Vector3 p, Vector3 halfExtents, bool allowUnreachable) =>
                navmeshManager.Query?.FindNearestPointOnMesh(p, halfExtents, allowUnreachable)
        );
        RegisterFunc
        (
            "Query.Mesh.Contains",
            (Vector3 p, Vector3 halfExtents, bool allowUnreachable) =>
                navmeshManager.Query?.ContainsPointOnMesh(p, halfExtents, allowUnreachable) == true
        );
        RegisterFunc
        (
            "Query.Mesh.IsReachable",
            (Vector3 from, Vector3 to) =>
                navmeshManager.Query?.IsReachableOnMesh(from, to) == true
        );
        RegisterFunc
        (
            "Query.Mesh.FloorPoint",
            (Vector3 p, float halfExtentXZ, bool allowUnreachable) =>
                navmeshManager.Query?.FindReachablePointOnFloor(p, halfExtentXZ, allowUnreachable)
        );

        RegisterFunc
        (
            "Query.Volume.NearestPoint",
            (Vector3 p, Vector3 halfExtents, bool allowUnreachable) =>
                navmeshManager.Query?.FindNearestPointInVolume(p, halfExtents, allowUnreachable)
        );
        RegisterFunc
        (
            "Query.Volume.Contains",
            (Vector3 p, Vector3 halfExtents, bool allowUnreachable) =>
                navmeshManager.Query?.ContainsPointInVolume(p, halfExtents, allowUnreachable) == true
        );
        RegisterFunc
        (
            "Query.Volume.IsReachable",
            (Vector3 from, Vector3 to) =>
                navmeshManager.Query?.IsReachableInVolume(from, to) == true
        );
        RegisterFunc
        (
            "Query.FlagPoint",
            () => navmeshManager.Query?.FindFlagPoint()
        );

        RegisterFunc
        (
            "Plan.Path",
            (Vector3 from, Vector3 to, bool fly, float tolerance, CancellationToken cancel) =>
                PlanPathAsync(from, to, fly, tolerance, cancel)
        );
        RegisterAction<ulong>("Plan.Release", planStore.Release);
        RegisterAction("Plan.CancelAll", navmeshManager.CancelAllPathfinds);

        RegisterFunc("Move.To",      (Vector3 dest, bool  fly, float tolerance) => move.MoveTo(dest, fly, tolerance));
        RegisterFunc("Move.ToFlag",  (bool    fly,  float tolerance) => move.MoveToFlag(fly, tolerance));
        RegisterFunc("Move.Execute", (ulong   planID) => move.Execute(planID));
        RegisterAction("Move.Stop", move.Stop);
        RegisterFunc("Move.IsBusy",   () => move.IsBusy);
        RegisterFunc("Move.GetState", () => (int)move.GetState());
        RegisterAction<bool>("Move.SetPaused", paused => movementExecutor.MovementAllowed = !paused);
        RegisterFunc("Move.GetWaypoints", () => movementExecutor.Waypoints);
    }

    public void Dispose()
    {
        foreach (var action in disposeActions)
            action();
    }

    private async Task<(int Status, ulong PlanID, List<Vector3> Waypoints)> PlanPathAsync
    (
        Vector3           from,
        Vector3           to,
        bool              fly,
        float             tolerance,
        CancellationToken cancel
    )
    {
        if (navmeshManager.Query == null)
            return ((int)PathfindStatus.Failed, 0UL, []);

        var path = await navmeshManager.QueryPathDetailed(from, to, fly, MathF.Max(0, tolerance), externalCancel: cancel);
        var planID = path.Succeeded ?
                         planStore.Store(path) :
                         0UL;
        return ((int)path.Status, planID, path.Waypoints);
    }

    private void RegisterFunc<TRet>
    (
        string     name,
        Func<TRet> func
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<TRet>(IPC_PREFIX + name);
        provider.RegisterFunc(func);
        disposeActions.Add(provider.UnregisterFunc);
    }

    private void RegisterFunc<TRet, T1>
    (
        string         name,
        Func<T1, TRet> func
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<T1, TRet>(IPC_PREFIX + name);
        provider.RegisterFunc(func);
        disposeActions.Add(provider.UnregisterFunc);
    }

    private void RegisterFunc<TRet, T1, T2>
    (
        string             name,
        Func<T1, T2, TRet> func
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<T1, T2, TRet>(IPC_PREFIX + name);
        provider.RegisterFunc(func);
        disposeActions.Add(provider.UnregisterFunc);
    }

    private void RegisterFunc<TRet, T1, T2, T3>
    (
        string                 name,
        Func<T1, T2, T3, TRet> func
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<T1, T2, T3, TRet>(IPC_PREFIX + name);
        provider.RegisterFunc(func);
        disposeActions.Add(provider.UnregisterFunc);
    }

    private void RegisterFunc<TRet, T1, T2, T3, T4, T5>
    (
        string                         name,
        Func<T1, T2, T3, T4, T5, TRet> func
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<T1, T2, T3, T4, T5, TRet>(IPC_PREFIX + name);
        provider.RegisterFunc(func);
        disposeActions.Add(provider.UnregisterFunc);
    }

    private void RegisterAction
    (
        string name,
        Action action
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<object>(IPC_PREFIX + name);
        provider.RegisterAction(action);
        disposeActions.Add(provider.UnregisterAction);
    }

    private void RegisterAction<T1>
    (
        string     name,
        Action<T1> action
    )
    {
        var provider = Service.PluginInterface.GetIpcProvider<T1, object>(IPC_PREFIX + name);
        provider.RegisterAction(action);
        disposeActions.Add(provider.UnregisterAction);
    }
}
