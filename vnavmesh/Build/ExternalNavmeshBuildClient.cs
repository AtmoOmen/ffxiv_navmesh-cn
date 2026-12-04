using System.Buffers.Binary;
using System.Diagnostics;
using System.Globalization;
using System.IO.Pipes;
using System.Text;
using System.Text.Json;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Models;
using vnavmesh.Internal;

namespace vnavmesh.Build;

public sealed class ExternalNavmeshBuildClient
{
    private static readonly JsonSerializerOptions ManifestJsonOptions = new()
    {
        IncludeFields = true
    };

    private readonly PluginPaths paths;
    private int nextBuildSequence;

    public ExternalNavmeshBuildClient
    (
        PluginPaths paths
    )
    {
        this.paths = paths;
        paths.WorkerStateDirectory.Create();
    }

    public async Task<FileInfo> RunBuildAsync
    (
        string            cacheKey,
        BuildScene        scene,
        NavmeshSettings   settings,
        Action<double>?   onProgress,
        CancellationToken cancel
    )
    {
        paths.WorkerStateDirectory.Create();

        var safeCacheKey = string.Concat
        (
            cacheKey.Select
            (static c => char.IsLetterOrDigit(c) || c is '-' or '_' or '.' ?
                             c :
                             '_'
            )
        );
        var buildId      = $"{safeCacheKey}.{Environment.ProcessId}.{Interlocked.Increment(ref nextBuildSequence):X}";
        var sceneFile    = new FileInfo(Path.Combine(paths.WorkerStateDirectory.FullName, $"{buildId}.scene.bin"));
        var rawFile      = new FileInfo(Path.Combine(paths.WorkerStateDirectory.FullName, $"{buildId}.raw.navmesh"));
        var manifestFile = new FileInfo(Path.Combine(paths.WorkerStateDirectory.FullName, $"{buildId}.manifest.json"));
        var pipeName     = $"vnavmesh-build-{Environment.ProcessId}-{buildId}";

        await using (var sceneStream = new FileStream
                         (sceneFile.FullName, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 22, FileOptions.SequentialScan | FileOptions.Asynchronous))
        await using (var sceneWriter = new BinaryWriter(sceneStream, Encoding.UTF8, true))
        {
            scene.Write(sceneWriter);
            sceneWriter.Flush();
            await sceneStream.FlushAsync(cancel);
        }

        var manifest = new NavmeshBuildManifest(sceneFile.FullName, rawFile.FullName, cacheKey, settings);
        await File.WriteAllTextAsync(manifestFile.FullName, JsonSerializer.Serialize(manifest, ManifestJsonOptions), new UTF8Encoding(false), cancel);

        await using var pipe            = new NamedPipeServerStream(pipeName, PipeDirection.In, 1, PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
        using var       process         = StartWorker(pipeName, manifestFile.FullName);
        var             waitForExitTask = process.WaitForExitAsync(cancel);

        try
        {
            var waitForConnectionTask = pipe.WaitForConnectionAsync(cancel);
            var connectedTask         = await Task.WhenAny(waitForConnectionTask, waitForExitTask);

            if (connectedTask == waitForExitTask)
            {
                await waitForExitTask;
                throw new InvalidOperationException($"外置构建程序在连接管道前退出。退出码: {process.ExitCode}");
            }

            await waitForConnectionTask;
            NavmeshBuildResponse? response = null;

            while (response == null)
            {
                var message = await ReadBuildMessage(pipe, cancel);

                switch (message.Type)
                {
                    case "progress":
                        if (message.Progress != null)
                            onProgress?.Invoke(message.Progress.Progress);

                        break;
                    case "final":
                        response = message.Response ?? throw new InvalidOperationException("外置构建程序最终结果为空");
                        break;
                    default:
                        throw new InvalidOperationException($"外置构建程序返回未知消息: {message.Type}");
                }
            }

            if (!response.Success)
                throw new InvalidOperationException($"外置构建失败: {response.Error}");

            await waitForExitTask;
            if (process.ExitCode != 0)
                throw new InvalidOperationException($"外置构建程序退出码异常: {process.ExitCode}");

            if (string.IsNullOrWhiteSpace(response.RawNavmeshPath) ||
                !File.Exists(response.RawNavmeshPath))
                throw new InvalidOperationException("外置构建没有生成导航网格文件");

            Log($"外置构建完成。耗时: {response.DurationMs:f1} 毫秒 文件: {response.RawNavmeshPath}");
            return new(response.RawNavmeshPath);
        }
        finally
        {
            if (!process.HasExited)
            {
                try
                {
                    process.Kill(true);
                }
                catch (InvalidOperationException)
                {
                    // 已退出
                }
            }

            TryDelete(sceneFile.FullName);
            TryDelete(manifestFile.FullName);
        }
    }

    public async Task<Navmesh> BuildNavmeshAsync
    (
        string            cacheKey,
        BuildScene        scene,
        NavmeshSettings   settings,
        int               customizationVersion,
        string            buildSignature,
        Action<double>?   onProgress,
        CancellationToken cancel
    )
    {
        var rawFile = await RunBuildAsync(cacheKey, scene, settings, onProgress, cancel);

        try
        {
            await using var stream = new FileStream
                (rawFile.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 22, FileOptions.SequentialScan | FileOptions.Asynchronous);
            using var reader = new BinaryReader(stream, Encoding.UTF8, true);
            var (mesh, _, _) = Navmesh.Deserialize(reader, customizationVersion, buildSignature);
            return mesh;
        }
        finally
        {
            TryDelete(rawFile.FullName);
        }
    }

    private Process StartWorker
    (
        string pipeName,
        string manifestPath
    )
    {
        var workerPath = Path.Combine(paths.PluginDirectory.FullName, "vnavmesh.Worker.exe");
        if (!File.Exists(workerPath))
            throw new FileNotFoundException("找不到外置导航网格构建程序", workerPath);

        var startInfo = new ProcessStartInfo
        {
            FileName               = workerPath,
            WorkingDirectory       = paths.PluginDirectory.FullName,
            UseShellExecute        = false,
            CreateNoWindow         = true,
            RedirectStandardError  = true,
            RedirectStandardOutput = true
        };
        startInfo.ArgumentList.Add("--pipe");
        startInfo.ArgumentList.Add(pipeName);
        startInfo.ArgumentList.Add("--manifest");
        startInfo.ArgumentList.Add(manifestPath);

        var workerThreadCount = Math.Max(1, Environment.ProcessorCount / 4);
        startInfo.Environment["DOTNET_PROCESSOR_COUNT"] = workerThreadCount.ToString(CultureInfo.InvariantCulture);
        startInfo.Environment["DOTNET_gcServer"]        = "1";
        startInfo.Environment["DOTNET_GCHeapCount"]     = Math.Max(1, workerThreadCount / 8).ToString("X", CultureInfo.InvariantCulture);

        var process = Process.Start(startInfo) ?? throw new InvalidOperationException("无法启动外置导航网格构建程序");
        process.PriorityClass = ProcessPriorityClass.BelowNormal;
        _                     = process.StandardOutput.ReadToEndAsync().ContinueWith(t => LogWorkerOutput("stdout", t), TaskScheduler.Default);
        _                     = process.StandardError.ReadToEndAsync().ContinueWith(t => LogWorkerOutput("stderr", t), TaskScheduler.Default);
        return process;
    }

    private static async Task<NavmeshBuildMessage> ReadBuildMessage
    (
        Stream            stream,
        CancellationToken cancel
    )
    {
        var lengthBuffer = new byte[sizeof(int)];
        await ReadExactlyOrThrow(stream, lengthBuffer, cancel);

        var length = BinaryPrimitives.ReadInt32LittleEndian(lengthBuffer);
        if (length is <= 0 or > 16 * 1024 * 1024)
            throw new InvalidOperationException($"外置构建程序返回消息长度异常: {length}");

        var payload = new byte[length];
        await ReadExactlyOrThrow(stream, payload, cancel);

        return JsonSerializer.Deserialize<NavmeshBuildMessage>(payload, ManifestJsonOptions) ?? throw new InvalidOperationException("外置构建程序返回消息无效");
    }

    private static async Task ReadExactlyOrThrow
    (
        Stream            stream,
        byte[]            buffer,
        CancellationToken cancel
    )
    {
        var offset = 0;

        while (offset < buffer.Length)
        {
            var read = await stream.ReadAsync(buffer.AsMemory(offset), cancel);
            if (read == 0)
                throw new InvalidOperationException("外置构建程序返回消息不完整");

            offset += read;
        }
    }

    private static void LogWorkerOutput
    (
        string       streamName,
        Task<string> outputTask
    )
    {
        if (!outputTask.IsCompletedSuccessfully ||
            string.IsNullOrWhiteSpace(outputTask.Result))
            return;

        Log($"worker {streamName}: {outputTask.Result.Trim()}");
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

    private static void Log
    (
        string message
    ) =>
        Service.Log.Debug($"[ExternalNavmeshBuildClient] [{Environment.CurrentManagedThreadId}] {message}");
}
