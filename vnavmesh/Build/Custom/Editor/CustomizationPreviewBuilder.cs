using vnavmesh.Build.Custom.Abstractions;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build;

namespace vnavmesh.Build.Custom.Editor;

internal sealed class CustomizationPreviewBuilder
(
    NavmeshManager manager
) : IDisposable
{
    public enum Operation
    {
        Original,
        Extract,
        Build,
        Import
    }

    public sealed record Result
    (
        Operation           Mode,
        SceneExtractor      Extractor,
        Navmesh?            Navigation,
        CustomizationDraft? Imported
    );

    private CancellationTokenSource? cancellation;
    private Task<Result>?            pending;
    private BuildProgress            progress = new();

    private sealed class BuildProgress
    {
        public volatile float Value;
    }

    public bool  Running  => pending != null;
    public float Progress => progress.Value;

    public void Start(Operation mode, SceneDefinition scene, CustomizationDraft draft)
    {
        Cancel();
        cancellation = new();
        var token   = cancellation.Token;
        var tracker = progress = new();
        var customization = mode switch
        {
            Operation.Import   => NavmeshCustomizationRegistry.GetForScene(scene),
            Operation.Original => new NavmeshCustomization(),
            _                  => NavmeshCustomizationRegistry.GetForScene(scene, new CustomizationDraftCustomization(new(), draft.Clone()))
        };

        pending = Task.Run
        (
            async () =>
            {
                var extractor = new SceneExtractor(scene);
                token.ThrowIfCancellationRequested();
                customization.CustomizeScene(extractor);
                if (mode is Operation.Extract or Operation.Original)
                    return new Result(mode, extractor, null, null);

                var settings = customization.GetBuildSettings(scene);
                settings.Flyable              = customization.IsFlyingSupported(scene);
                settings.CustomizationVersion = customization.Version;
                settings.OffMeshConnections.AddRange(OffMeshConnectionMetadataRegistry.Collect(customization));
                var signature = NavmeshBuilder.ComputeBuildSignature(extractor, settings);
                token.ThrowIfCancellationRequested();
                var navigation = await manager.BuildExternalNavmesh
                                 (
                                     $"editor-{scene.TerritoryID}-{Guid.NewGuid():N}",
                                     extractor,
                                     settings,
                                     settings.CustomizationVersion,
                                     signature,
                                     value => tracker.Value = Math.Clamp((float)value, 0, 1),
                                     token
                                 );

                try
                {
                    token.ThrowIfCancellationRequested();
                    navigation.RegisterBuildTimeOffMeshConnections(settings.OffMeshConnections);
                    customization.CustomizeMesh(navigation, [.. scene.FestivalLayers]);

                    if (mode == Operation.Import)
                    {
                        var imported = CustomizationDraftSeedBuilder.Capture(scene, extractor, customization, navigation, token);
                        navigation.ReleaseRetainedState();
                        return new Result(mode, extractor, null, imported);
                    }

                    navigation.PrepareForQueries();
                    return new Result
                    (
                        mode,
                        extractor,
                        navigation with
                        {
                            CustomizationApplied = true
                        },
                        null
                    );
                }
                catch
                {
                    navigation.ReleaseRetainedState();
                    throw;
                }
            },
            token
        );
    }

    public Result? Poll()
    {
        if (pending is not { IsCompleted: true } completed)
            return null;

        pending = null;
        cancellation?.Dispose();
        cancellation = null;
        if (completed.Exception is { } failure)
            throw failure.GetBaseException();

        return completed.IsCompletedSuccessfully ?
                   completed.Result :
                   null;
    }

    public void Dispose() => Cancel();

    public void Cancel()
    {
        if (pending == null)
            return;

        cancellation!.Cancel();
        _            = DiscardAsync(pending, cancellation);
        cancellation = null;
        pending      = null;
    }

    private static async Task DiscardAsync(Task<Result> task, CancellationTokenSource source)
    {
        try
        {
            var result = await task.ConfigureAwait(false);
            result.Navigation?.ReleaseRetainedState();
        }
        catch (OperationCanceledException)
        {
            // ignored
        }
        catch (Exception error)
        {
            Service.Log.Error(error, "释放编辑器构建结果失败");
        }
        finally
        {
            source.Dispose();
        }
    }
}
