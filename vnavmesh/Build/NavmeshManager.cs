using System.Numerics;
using System.Text;
using FFXIVClientStructs.FFXIV.Common.Component.BGCollision.Math;
using vnavmesh.Build.Custom;
using vnavmesh.Build.Custom.Abstractions;
using vnavmesh.Build.Ground;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build;
using vnavmesh.Core.Extensions;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Core.Utils;
using vnavmesh.Internal;
using vnavmesh.Query;
using Action = System.Action;

namespace vnavmesh.Build;

public sealed class NavmeshManager
(
    PluginConfig                config,
    SceneKeyMonitor             sceneMonitor,
    NavmeshCacheStore           cacheStore,
    ExternalNavmeshBuildClient  externalBuildClient,
    INavmeshCustomizationSource customizationSource
)
    : IDisposable
{
    private const bool ENABLE_UNREACHABLE_PRUNE = false;

    public string        CurrentKey { get; private set; } = string.Empty;
    public Navmesh?      Navmesh    { get; private set; }
    public NavmeshQuery? Query      { get; private set; }

    public float LoadTaskProgress => loadTaskProgress;

    public float ExternalBuildProgress
    {
        get => Volatile.Read(ref field);
        internal set => Volatile.Write(ref field, value);
    } = -1f;

    public bool PathfindInProgress => numActivePathfinds > 0;

    public int NumQueuedPathfindRequests => numActivePathfinds > 0 ?
                                                numActivePathfinds - 1 :
                                                0;

    public event Action<Navmesh?, NavmeshQuery?>? OnNavmeshChanged;

    private readonly Lock                     pathfindCancelLock = new();
    private          float                    loadTaskProgress   = -1;
    private          CancellationTokenSource? currentCancelSource;
    private          CancellationTokenSource  pathfindCancelSource = new();
    private          Task                     loadQueryTask        = Service.Framework.Run(() => Log("加载任务开始"));
    private          int                      numActivePathfinds;

    public void Dispose()
    {
        CancelAllPathfinds();
        ClearState();
    }

    public void CancelAllPathfinds()
    {
        CancellationTokenSource previous;

        lock (pathfindCancelLock)
        {
            previous             = pathfindCancelSource;
            pathfindCancelSource = new();
        }

        previous.Cancel();
    }

    public void Update()
    {
        var curKey = sceneMonitor.GetCurrentKey();

        if (curKey == CurrentKey)
            return;

        if (!config.AutoLoadNavmesh)
        {
            if (CurrentKey.Length == 0)
                return;

            curKey = string.Empty;
        }

        Log($"场景转换。当前: '{CurrentKey}' 目标: '{curKey}'");
        CurrentKey = curKey;
        Reload(true);
    }

    public async Task<List<Vector3>> QueryPath
    (
        Vector3           from,
        Vector3           to,
        bool              flying,
        float             range          = 0,
        Vector3?          avoidCenter    = null,
        float             avoidRadius    = 0,
        CancellationToken externalCancel = default
    ) => (await QueryPathDetailed(from, to, flying, range, avoidCenter, avoidRadius, externalCancel)).Waypoints;

    internal Task<PostprocessedPath> QueryPathDetailed
    (
        Vector3           from,
        Vector3           to,
        bool              flying,
        float             range          = 0,
        Vector3?          avoidCenter    = null,
        float             avoidRadius    = 0,
        CancellationToken externalCancel = default
    ) =>
        RunPathQuery
        (
            (combined, query) =>
            {
                var plannerResult = flying ?
                                        query.PlanVolumePathDetailed(from, to, combined.Token, avoidCenter, avoidRadius) :
                                        query.PlanMeshPathDetailed(from, to, range, combined.Token, avoidCenter, avoidRadius);
                return query.Postprocess(plannerResult, combined.Token);
            },
            $"发起算路。起点: {from} 终点: {to}",
            $"执行算路。起点: {from:f3} 终点: {to:f3}",
            externalCancel
        );

    internal Task<PostprocessedPath> QueryFlagPathDetailed
    (
        Vector3           from,
        Vector3           flagMarker,
        bool              flying,
        float             range          = 0,
        CancellationToken externalCancel = default
    ) =>
        RunPathQuery
        (
            (combined, query) =>
            {
                var dest = query.FindReachablePointOnFloor(from, flagMarker, 0);
                if (dest == null)
                    return new()
                    {
                        Status = PathfindStatus.Failed,
                        RequestedMode = flying ?
                                            NavigationMode.Flight :
                                            NavigationMode.Ground,
                        RequestedDestination = flagMarker,
                        FinalDestination     = flagMarker,
                        DestinationTolerance = 0
                    };

                var plannerResult = flying ?
                                        query.PlanVolumePathDetailed(from, dest.Value, combined.Token) :
                                        query.PlanMeshPathDetailed(from, dest.Value, range, combined.Token);
                return query.Postprocess(plannerResult, combined.Token);
            },
            $"发起旗标算路。起点: {from} 旗标: {flagMarker}",
            $"执行旗标算路。起点: {from:f3} 旗标: {flagMarker:f3}",
            externalCancel
        );

    internal Task<PostprocessedPath> QueryStraightPathDetailed
    (
        Vector3           from,
        Vector3           to,
        bool              flying,
        float             range               = 0,
        int               straightPathOptions = 0,
        CancellationToken externalCancel      = default
    ) =>
        RunPathQuery
        (
            (combined, query) =>
            {
                var plannerResult = flying ?
                                        query.PlanVolumePathDetailed(from, to, combined.Token) :
                                        query.PlanMeshPathDetailed(from, to, range, combined.Token);
                return query.PostprocessStraightPath(plannerResult, combined.Token, straightPathOptions);
            },
            $"发起 straight path 查询。起点: {from} 终点: {to}",
            $"执行 straight path 查询。起点: {from:f3} 终点: {to:f3}",
            externalCancel
        );

    public (Vector3 Min, Vector3 Max) BuildBitmap
    (
        List<Vector3> startingPositions,
        string        filename,
        float         pixelSize,
        AABB?         mapBounds = null
    )
    {
        if (Navmesh == null ||
            Query   == null)
            throw new InvalidOperationException("无法生成位图。导航路网数据未就绪");

        var           startPolys     = startingPositions.Select(position => Query.FindNearestMeshPoly(position));
        var           reachablePolys = Query.FindReachableMeshPolys([.. startPolys]);
        HashSet<long> polysInbounds  = [];
        Vector3       min            = new(1024), max = new(-1024);

        foreach (var p in reachablePolys)
        {
            Navmesh.Mesh.GetTileAndPolyByRefUnsafe(p, out var tile, out var poly);
            var inside = true;

            for (var i = 0; i < poly.vertCount; ++i)
            {
                var v = NavmeshBitmap.GetVertex(tile, poly.verts[i]);

                if (!AreInBounds(v))
                {
                    inside = false;
                    break;
                }

                min = Vector3.Min(min, v);
                max = Vector3.Max(max, v);
            }

            if (inside)
                polysInbounds.Add(p);
        }

        var bitmap = new NavmeshBitmap(min, max, pixelSize);
        foreach (var p in polysInbounds)
            bitmap.RasterizePolygon(Navmesh.Mesh, p);
        bitmap.Save(filename);
        Log($"已生成位图。文件名: {filename} 中心点: {string.Join(", ", startingPositions)} 范围: {bitmap.MinBounds}-{bitmap.MaxBounds}");
        return (bitmap.MinBounds, bitmap.MaxBounds);

        bool AreInBounds
        (
            Vector3 vert
        ) =>
            mapBounds is not { } aabb ||
            (
                vert.X >= aabb.Min.X &&
                vert.Y >= aabb.Min.Y &&
                vert.Z >= aabb.Min.Z &&
                vert.X <= aabb.Max.X &&
                vert.Y <= aabb.Max.Y &&
                vert.Z <= aabb.Max.Z
            );
    }

    public bool Reload
    (
        bool allowLoadFromCache
    )
    {
        ClearState();

        if (CurrentKey.Length <= 0)
            return true;

        var cts = currentCancelSource = new();
        ExecuteWhenIdle
        (
            async cancel =>
            {
                loadTaskProgress = 0;
                using var resetLoadProgress = new OnDispose(() => loadTaskProgress = -1);
                var       cutsceneStart     = DateTime.Now;

                while (SceneKeyMonitor.IsInCutscene)
                {
                    if ((DateTime.Now - cutsceneStart).TotalSeconds >= 5)
                    {
                        cutsceneStart = DateTime.Now;
                        Log("等待过场剧情结束");
                    }

                    await Task.Delay(100, cancel);
                }

                var territoryLoadStart = DateTime.Now;

                while (!SceneKeyMonitor.IsTerritoryFullyLoaded)
                {
                    if ((DateTime.Now - territoryLoadStart).TotalSeconds >= 5)
                        territoryLoadStart = DateTime.Now;

                    await Task.Delay(100, cancel);
                }

                var snapshotTimer = StopWatchTimer.Create();
                var (cacheKey, scene) = await Service.Framework.Run
                                        (
                                            () =>
                                            {
                                                var scene = new SceneDefinition();
                                                scene.FillFromActiveLayout();
                                                return (GetCacheKey(scene), scene);
                                            },
                                            cancel
                                        );
                Log($"场景快照耗时: {snapshotTimer.Value().TotalMilliseconds:f1} 毫秒");
                Log($"开始构建。键: {cacheKey} 允许重载: {allowLoadFromCache}");
                var (navmesh, cacheFile) = await Task.Run
                                           (
                                               async () =>
                                               {
                                                   var result = await BuildNavmesh(scene, cacheKey, allowLoadFromCache, cancel);
                                                   cancel.ThrowIfCancellationRequested();
                                                   return result;
                                               },
                                               cancel
                                           );

                Log($"加载完毕。键: {cacheKey}");
                Navmesh = navmesh;
                Query   = new(Navmesh, config);
                var ff = await FloodFill.GetAsync();

                if (ff.TryLookup(scene.TerritoryID, out var points))
                {
                    var pruneSeeds = points.ToArray();
                    if (ENABLE_UNREACHABLE_PRUNE)
                        Navmesh.DeferMeshMutation(mesh => NavmeshUnreachablePruner.PruneMesh(mesh, pruneSeeds));
                    Log($"已禁用不可达裁剪，跳过 {pruneSeeds.Length} 个种子点");
                }

                OnNavmeshChanged?.Invoke(Navmesh, Query);
                if (cacheFile != null)
                    cacheStore.QueueWrite(cacheKey, cacheFile, navmesh);
            },
            cts.Token
        );

        return true;
    }

    public void ClearForSceneChange()
    {
        Log("清除路径状态。场景发生切换");
        CurrentKey = string.Empty;
        ClearState();
    }

    internal void ReplaceMesh
    (
        Navmesh mesh
    )
    {
        var retiredNavmesh = Navmesh;
        var retiredQuery   = Query;
        Navmesh = mesh;
        Query   = new(Navmesh, config);
        Log("导航路网替换完成");
        OnNavmeshChanged?.Invoke(Navmesh, Query);
        ReleaseRetiredState(retiredNavmesh, retiredQuery, "网格替换");
    }

    internal Task<Navmesh> BuildExternalNavmesh
    (
        string            cacheKey,
        BuildScene        scene,
        NavmeshSettings   settings,
        int               customizationVersion,
        string            buildSignature,
        Action<double>?   onProgress,
        CancellationToken cancel
    ) =>
        externalBuildClient.BuildNavmeshAsync(cacheKey, scene, settings, customizationVersion, buildSignature, onProgress, cancel);

    internal static string GetCacheKey
    (
        SceneDefinition scene
    ) =>
        SceneKeyMonitor.GetCacheKey(scene);

    private void ClearState()
    {
        if (currentCancelSource == null)
            return;

        var cts = currentCancelSource;
        currentCancelSource = null;
        cts.Cancel();
        var retiredNavmesh = Navmesh;
        var retiredQuery   = Query;
        Log("入队状态清理");

        ExecuteWhenIdle
        (
            () =>
            {
                Log("清理状态中");
                numActivePathfinds = 0;
                cts.Dispose();
                OnNavmeshChanged?.Invoke(null, null);
                Query   = null;
                Navmesh = null;
                ReleaseRetiredState(retiredNavmesh, retiredQuery, "场景切换卸载");
            },
            CancellationToken.None
        );
    }

    private async Task<(Navmesh Navmesh, FileInfo? CacheFile)> BuildNavmesh
    (
        SceneDefinition   scene,
        string            cacheKey,
        bool              allowLoadFromCache,
        CancellationToken cancel
    )
    {
        var totalTimer = StopWatchTimer.Create();
        Log($"构建任务开始。键: {cacheKey}");
        var customization = customizationSource.ResolveForScene(scene);
        Log($"自定义数据搜寻获取。区域: {scene.TerritoryID} 类型: {customization.GetType()}");
        var layers         = scene.FestivalLayers.ToList();
        var settings       = CreateBuildSettings(scene, customization);
        var buildSignature = settings.BuildSignature();
        var cache          = cacheStore.GetCacheFile(cacheKey);

        if (allowLoadFromCache                                                                                                       &&
            cacheStore.TryLoad(cache, cacheKey, customization, settings, buildSignature, layers, totalTimer, cancel, out var cached) &&
            cached != null)
            return (cached, null);

        cancel.ThrowIfCancellationRequested();
        var buildScene = await ExtractBuildScene(scene, customization, cancel);
        cancel.ThrowIfCancellationRequested();
        var buildTimer = StopWatchTimer.Create();
        var rawFile = await externalBuildClient.RunBuildAsync
                      (
                          cacheKey,
                          buildScene,
                          settings,
                          progress => { Interlocked.Exchange(ref loadTaskProgress, Math.Clamp((float)progress, 0, 0.99f)); },
                          cancel
                      );
        Interlocked.Exchange(ref loadTaskProgress, 0.99f);
        Log($"外置冷构建耗时: {buildTimer.Value().TotalMilliseconds:f1} 毫秒");

        Navmesh runtimeMesh;

        await using (var stream = new FileStream
                         (rawFile.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan | FileOptions.Asynchronous))
        using (var reader = new BinaryReader(stream, Encoding.UTF8, true))
        {
            var (mesh, cacheTelemetry, _) = Navmesh.Deserialize(reader, customization.Version, buildSignature, cancel);
            Log($"缓存段 Mesh 外置构建读取耗时 {cacheTelemetry.Mesh.Duration.TotalMilliseconds:f1} ms");
            Log($"缓存段 Volume 外置构建读取耗时 {cacheTelemetry.Volume.Duration.TotalMilliseconds:f1} ms");
            mesh.RegisterBuildTimeOffMeshConnections(settings.OffMeshConnections);
            customization.CustomizeMesh(mesh, layers);
            runtimeMesh = mesh with { CustomizationApplied = true };
        }

        var cacheWriteTimer = StopWatchTimer.Create();
        NavmeshCacheStore.MoveRawBuildToCache(cacheKey, rawFile, cache);
        Log($"缓存写入耗时: {cacheWriteTimer.Value().TotalMilliseconds:f1} 毫秒");

        if (NavmeshCacheStore.RecordAccess(cache))
            cacheStore.RemoveExpired();

        Log($"总构建耗时: {totalTimer.Value().TotalMilliseconds:f1} 毫秒");
        Interlocked.Add(ref loadTaskProgress, 0.01f);
        return (runtimeMesh, null);
    }

    private static NavmeshSettings CreateBuildSettings
    (
        SceneDefinition      scene,
        NavmeshCustomization customization
    )
    {
        var settings = customization.GetBuildSettings(scene);
        settings.Flyable              = customization.IsFlyingSupported(scene);
        settings.CustomizationVersion = customization.Version;
        settings.OffMeshConnections.AddRange(OffMeshConnectionMetadataRegistry.Collect(customization));
        return settings;
    }

    private static Task<BuildScene> ExtractBuildScene
    (
        SceneDefinition      scene,
        NavmeshCustomization customization,
        CancellationToken    cancel
    ) =>
        Task.Run<BuildScene>
        (
            () =>
            {
                cancel.ThrowIfCancellationRequested();
                var extractor = new SceneExtractor(scene);
                customization.CustomizeScene(extractor);
                return extractor;
            },
            cancel
        );

    private Task<PostprocessedPath> RunPathQuery
    (
        Func<CancellationTokenSource, NavmeshQuery, PostprocessedPath> execute,
        string                                                         startMessage,
        string                                                         runMessage,
        CancellationToken                                              externalCancel
    )
    {
        if (currentCancelSource == null)
            throw new Exception("无法发起查询, 导航数据未就绪");

        CancellationTokenSource combined;

        lock (pathfindCancelLock)
        {
            combined = CancellationTokenSource.CreateLinkedTokenSource(currentCancelSource.Token, pathfindCancelSource.Token, externalCancel);
        }

        var cleanedUp = 0;
        ++numActivePathfinds;

        var task = ExecuteWhenIdle
        (
            async _ =>
            {
                using var autoDisposeCombined = combined;
                using var autoDecrementCounter = new OnDispose
                (() =>
                    {
                        if (Interlocked.Exchange(ref cleanedUp, 1) == 0)
                            --numActivePathfinds;
                    }
                );

                Log(startMessage);
                var result = await Task.Run
                             (
                                 () =>
                                 {
                                     combined.Token.ThrowIfCancellationRequested();
                                     if (Query == null)
                                         throw new Exception("无法发起算路, 导航数据构建未成功");

                                     Log(runMessage);
                                     return execute(combined, Query);
                                 },
                                 combined.Token
                             );
                Log($"算路结束。结果: {result.Status} 路径点总数: {result.Waypoints.Count}");
                return result;
            },
            combined.Token
        );

        _ = task.ContinueWith
        (
            _ =>
            {
                if (Interlocked.Exchange(ref cleanedUp, 1) == 0)
                {
                    --numActivePathfinds;
                    combined.Dispose();
                }
            },
            CancellationToken.None,
            TaskContinuationOptions.NotOnRanToCompletion,
            TaskScheduler.Default
        );
        return task;
    }

    private void ExecuteWhenIdle
    (
        Action            task,
        CancellationToken token
    )
    {
        var prev = loadQueryTask;
        loadQueryTask = Service.Framework.Run
        (
            async () =>
            {
                await prev.ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing | ConfigureAwaitOptions.ContinueOnCapturedContext);
                _ = prev.Exception;
                task();
            },
            token
        );
    }

    private void ExecuteWhenIdle
    (
        Func<CancellationToken, Task> task,
        CancellationToken             token
    )
    {
        var prev = loadQueryTask;
        loadQueryTask = Service.Framework.Run
        (
            async () =>
            {
                await WaitForPrevious(prev, token).ConfigureAwait(ConfigureAwaitOptions.ContinueOnCapturedContext);
                var t = task(token);
                await t.ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing | ConfigureAwaitOptions.ContinueOnCapturedContext);
                LogTaskError(t);
            },
            token
        );
    }

    private Task<T> ExecuteWhenIdle<T>
    (
        Func<CancellationToken, Task<T>> task,
        CancellationToken                token
    )
    {
        var prev = loadQueryTask;
        var res = Service.Framework.Run
        (
            async () =>
            {
                await WaitForPrevious(prev, token).ConfigureAwait(ConfigureAwaitOptions.ContinueOnCapturedContext);
                var t = task(token);
                await ((Task)t).ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing | ConfigureAwaitOptions.ContinueOnCapturedContext);
                LogTaskError(t);
                return t.Result;
            },
            token
        );
        loadQueryTask = res;
        return res;
    }

    private static async Task WaitForPrevious
    (
        Task              prev,
        CancellationToken token
    )
    {
        try
        {
            await prev.WaitAsync(token).ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing | ConfigureAwaitOptions.ContinueOnCapturedContext);
        }
        catch (OperationCanceledException) when (token.IsCancellationRequested)
        {
            throw;
        }

        _ = prev.Exception;
    }

    private void ReleaseRetiredState
    (
        Navmesh?      navmesh,
        NavmeshQuery? query,
        string        reason
    )
    {
        query?.ReleaseRetainedState();
        if (navmesh == null)
            return;

        if (cacheStore.TryGetPendingWrite(navmesh, out var pendingWrite) &&
            pendingWrite != null)
        {
            Log($"旧场景资源延后释放，等待缓存写入完成: {reason}");
            _ = pendingWrite.ContinueWith
            (
                _ => FinalizeRetiredNavmeshRelease(navmesh, reason),
                CancellationToken.None,
                TaskContinuationOptions.ExecuteSynchronously,
                TaskScheduler.Default
            );
            return;
        }

        FinalizeRetiredNavmeshRelease(navmesh, reason);
    }

    private static void FinalizeRetiredNavmeshRelease
    (
        Navmesh navmesh,
        string  reason
    )
    {
        navmesh.ReleaseRetainedState();
        Log($"旧场景重资源已释放: {reason}");
    }

    private static void LogTaskError
    (
        Task task
    )
    {
        if (task.IsFaulted)
            Service.Log.Error($"[NavmeshManager] Task failed with error: {task.Exception}");
    }

    private static void Log
    (
        string message
    ) =>
        Service.Log.Debug($"[NavmeshManager] [{Environment.CurrentManagedThreadId}] {message}");
}
