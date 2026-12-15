using System.Collections.Concurrent;
using System.Globalization;
using System.Text;
using vnavmesh.Build.Custom.Abstractions;
using vnavmesh.Core.Build;
using vnavmesh.Core.Utils;
using vnavmesh.Internal;

namespace vnavmesh.Build;

public sealed class NavmeshCacheStore
{
    private const string CACHE_ACCESS_SUFFIX = ".lastaccess";

    private readonly PluginConfig  config;
    private readonly DirectoryInfo cacheDirectory;

    private readonly ConcurrentDictionary<string, Task>  cacheWriteTasks          = new();
    private readonly ConcurrentDictionary<Navmesh, Task> cacheWriteTasksByNavmesh = new(ReferenceEqualityComparer.Instance);

    public NavmeshCacheStore
    (
        PluginPaths  paths,
        PluginConfig config
    )
    {
        this.config    = config;
        cacheDirectory = paths.MeshCacheDirectory;
        cacheDirectory.Create();
    }

    public FileInfo GetCacheFile
    (
        string cacheKey
    ) => new(Path.Combine(cacheDirectory.FullName, $"{cacheKey}.navmesh"));

    public bool TryLoad
    (
        FileInfo             cache,
        string               cacheKey,
        NavmeshCustomization customization,
        NavmeshSettings      buildSettings,
        string               buildSignature,
        List<uint>           layers,
        StopWatchTimer       totalTimer,
        CancellationToken    volumeLoadCancel,
        out Navmesh?         navmesh
    )
    {
        if (!cache.Exists)
        {
            navmesh = null;
            return false;
        }

        try
        {
            var cacheReadTimer = StopWatchTimer.Create();
            Log($"缓存加载。文件: {cache.FullName}");

            using var stream = new FileStream(cache.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
            using var reader = new BinaryReader(stream);

            var (mesh, cacheTelemetry, requiresRewrite) = Navmesh.Deserialize(reader, customization.Version, buildSignature, volumeLoadCancel);

            Log($"缓存已读取。耗时: {cacheReadTimer.Value().TotalMilliseconds:f1} ms");
            LogCacheSegment("读取", cacheTelemetry.Mesh);
            LogCacheSegment("读取", cacheTelemetry.Volume);

            mesh.RegisterBuildTimeOffMeshConnections(buildSettings.OffMeshConnections);

            if (mesh.CustomizationApplied)
            {
                Log("缓存为旧格式（含定制数据），触发冷构建以迁移到新版缓存格式");
                navmesh = null;
                return false;
            }

            if (requiresRewrite)
                WriteCache(cacheKey, cache, mesh);

            RecordAccess(cache);
            customization.CustomizeMesh(mesh, layers);

            Log($"缓存命中。总耗时: {totalTimer.Value().TotalMilliseconds:f1} ms");
            navmesh = mesh;
            return true;
        }
        catch (Exception ex)
        {
            Log($"加载缓存失败。{ex}");
            navmesh = null;
            return false;
        }
    }

    public void QueueWrite
    (
        string   cacheKey,
        FileInfo cache,
        Navmesh  navmesh
    )
    {
        if (cacheWriteTasks.TryGetValue(cacheKey, out var existing) &&
            !existing.IsCompleted)
        {
            Log($"后台缓存写入已在进行，跳过重复调度: {cacheKey}");
            return;
        }

        var writeTask = Task.Run(() => WriteCache(cacheKey, cache, navmesh));
        cacheWriteTasks[cacheKey]         = writeTask;
        cacheWriteTasksByNavmesh[navmesh] = writeTask;
        _ = writeTask.ContinueWith
        (
            t =>
            {
                cacheWriteTasks.TryRemove(cacheKey, out _);
                cacheWriteTasksByNavmesh.TryRemove(navmesh, out _);
                LogTaskError(t);
            },
            CancellationToken.None,
            TaskContinuationOptions.ExecuteSynchronously,
            TaskScheduler.Default
        );
    }

    public bool TryGetPendingWrite
    (
        Navmesh   navmesh,
        out Task? pendingWrite
    )
    {
        if (cacheWriteTasksByNavmesh.TryGetValue(navmesh, out var task) &&
            !task.IsCompleted)
        {
            pendingWrite = task;
            return true;
        }

        pendingWrite = null;
        return false;
    }

    public static void MoveRawBuildToCache
    (
        string   cacheKey,
        FileInfo rawFile,
        FileInfo cache
    )
    {
        try
        {
            cache.Directory?.Create();
            File.Move(rawFile.FullName, cache.FullName, true);
            Log($"直接转存外置构建缓存。键: {cacheKey}");
        }
        catch (Exception ex)
        {
            Log($"外置构建缓存转存失败, 回退复制。键: {cacheKey} 错误: {ex.Message}");

            try
            {
                File.Copy(rawFile.FullName, cache.FullName, true);
                TryDelete(rawFile.FullName);
            }
            catch (Exception fallbackException)
            {
                Log($"外置构建缓存复制失败。键: {cacheKey} 错误: {fallbackException}");
            }
        }
    }

    public static bool RecordAccess
    (
        FileInfo cache
    )
    {
        var accessPath = cache.FullName + CACHE_ACCESS_SUFFIX;
        var tempPath   = $"{accessPath}.{Environment.ProcessId}.{Environment.CurrentManagedThreadId}.tmp";

        try
        {
            File.WriteAllText(tempPath, DateTime.UtcNow.ToString("O", CultureInfo.InvariantCulture), new UTF8Encoding(false));
            File.Move(tempPath, accessPath, true);
            return true;
        }
        catch (Exception ex)
        {
            Log($"记录缓存访问时间失败。文件: {accessPath} 错误: {ex.Message}");
            return false;
        }
        finally
        {
            TryDelete(tempPath);
        }
    }

    public void RemoveExpired()
    {
        if (config.CacheRetentionDays <= 0)
            return;

        try
        {
            var cutoff  = DateTime.UtcNow.AddDays(-config.CacheRetentionDays);
            var caches  = cacheDirectory.EnumerateFiles().Where(static file => file.Extension.Equals(".navmesh", StringComparison.OrdinalIgnoreCase)).ToArray();
            var removed = 0;

            foreach (var cache in caches)
            {
                if (ReadAccessTime(cache) > cutoff)
                    continue;

                TryDelete(cache.FullName);
                TryDelete(cache.FullName + CACHE_ACCESS_SUFFIX);
                ++removed;
            }

            if (removed > 0)
                Log($"已移除 {removed} 个超过 {config.CacheRetentionDays} 天未访问的导航缓存");
        }
        catch (Exception ex)
        {
            Log($"清理过期导航缓存失败: {ex}");
        }
    }

    private void WriteCache
    (
        string   cacheKey,
        FileInfo cache,
        Navmesh  navmesh
    )
    {
        var timer    = StopWatchTimer.Create();
        var tempPath = $"{cache.FullName}.{Environment.ProcessId}.{Environment.CurrentManagedThreadId}.tmp";

        try
        {
            cache.Directory?.Create();
            Log($"后台写入缓存。文件: {cache.FullName}");

            var                    serializeTimer = StopWatchTimer.Create();
            Navmesh.CacheTelemetry telemetry;

            using (var stream = new FileStream(tempPath, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 22, FileOptions.SequentialScan))
            using (var writer = new BinaryWriter(stream))
            {
                telemetry = navmesh.Serialize(writer);
                writer.Flush();
                stream.Flush();
            }

            var serializeDuration = serializeTimer.Value();
            var sizeBytes         = new FileInfo(tempPath).Length;
            var replaceTimer      = StopWatchTimer.Create();
            File.Move(tempPath, cache.FullName, true);
            var replaceDuration = replaceTimer.Value();
            RecordAccess(cache);
            LogCacheSegment("写入", telemetry.Mesh);
            LogCacheSegment("写入", telemetry.Volume);
            Log
            (
                $"后台缓存写入完成。键: {cacheKey} 总耗时: {timer.Value().TotalMilliseconds:f1} 毫秒 序列化: {serializeDuration.TotalMilliseconds:f1} 毫秒 替换: {replaceDuration.TotalMilliseconds:f1} 毫秒 大小: {sizeBytes / 1024.0 / 1024.0:f2} MB"
            );
        }
        catch (Exception ex)
        {
            Log($"后台缓存写入失败。键: {cacheKey} 错误: {ex}");
        }
        finally
        {
            try
            {
                if (File.Exists(tempPath))
                    File.Delete(tempPath);
            }
            catch
            {
                // ignored
            }
        }
    }

    private static DateTime ReadAccessTime
    (
        FileInfo cache
    )
    {
        var accessPath = cache.FullName + CACHE_ACCESS_SUFFIX;

        try
        {
            if (File.Exists(accessPath))
                return DateTime.Parse(File.ReadAllText(accessPath), CultureInfo.InvariantCulture, DateTimeStyles.RoundtripKind).ToUniversalTime();
        }
        catch (Exception ex)
        {
            Log($"缓存访问记录读取失败。文件: {accessPath} 错误: {ex.Message}");
        }

        return DateTime.MinValue;
    }

    private static void TryDelete
    (
        string path
    )
    {
        try
        {
            if (File.Exists(path))
                File.Delete(path);
        }
        catch
        {
            // ignored
        }
    }

    private static void LogCacheSegment
    (
        string                        action,
        Navmesh.CacheSegmentTelemetry segment
    ) =>
        Log
        (
            $"缓存段 {SegmentName(segment.Kind)} {action}耗时 {segment.Duration.TotalMilliseconds:f1} ms，压缩后 {segment.CompressedBytes / 1024.0 / 1024.0:f2} MiB，原始 {segment.UncompressedBytes / 1024.0 / 1024.0:f2} MiB"
        );

    private static string SegmentName
    (
        Navmesh.CacheSegmentKind kind
    ) => kind switch
    {
        Navmesh.CacheSegmentKind.Mesh   => "Mesh",
        Navmesh.CacheSegmentKind.Volume => "Volume",
        _                               => kind.ToString()
    };

    private static void LogTaskError
    (
        Task task
    )
    {
        if (task.IsFaulted)
            Service.Log.Error($"[NavmeshCacheStore] Task failed with error: {task.Exception}");
    }

    private static void Log
    (
        string message
    ) =>
        Service.Log.Debug($"[NavmeshCacheStore] [{Environment.CurrentManagedThreadId}] {message}");
}
