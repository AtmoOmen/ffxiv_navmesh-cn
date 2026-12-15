using Microsoft.Extensions.DependencyInjection;
using vnavmesh.Build;
using vnavmesh.Build.Custom;
using vnavmesh.Build.Custom.Abstractions;
using vnavmesh.Build.Scene;
using vnavmesh.Movement;
using vnavmesh.Movement.Execution;
using vnavmesh.UI.Debug.Collision;
using vnavmesh.UI.Debug.Common;
using vnavmesh.UI.Debug.Layout;
using vnavmesh.UI.Debug.Mesh;
using vnavmesh.UI.Editor;
using vnavmesh.UI.Views;
using vnavmesh.UI.Windows;

namespace vnavmesh.Internal;

public static class PluginServiceCollectionExtensions
{
    public static IServiceCollection AddPluginServices
    (
        this IServiceCollection services
    )
    {
        var pluginFile      = new FileInfo(Service.PluginInterface.AssemblyLocation.FullName);
        var pluginDirectory = pluginFile.Directory ?? throw new InvalidOperationException("无法定位插件目录");
        services.AddSingleton(new PluginPaths(pluginDirectory, Service.PluginInterface.ConfigDirectory));
        services.AddSingleton(Service.PluginInterface.GetPluginConfig() as PluginConfig ?? new());

        services.AddSingleton<SceneKeyMonitor>();
        services.AddSingleton<NavmeshCacheStore>();
        services.AddSingleton<ExternalNavmeshBuildClient>();
        services.AddSingleton<INavmeshCustomizationSource, DefaultNavmeshCustomizationSource>();
        services.AddSingleton<NavmeshManager>();
        services.AddSingleton<PathPlanStore>();
        services.AddSingleton<MovementPlanExecutor>();
        services.AddSingleton<AsyncMoveRequest>();
        services.AddSingleton<SceneTransitionPathCleaner>();
        services.AddSingleton<PluginDTR>();
        services.AddSingleton<DebugDrawer>();
        services.AddSingleton<SettingsView>();
        services.AddSingleton<WaypointOverlayRenderer>();
        services.AddSingleton<DebugGameCollision>();
        services.AddSingleton<DebugNavmeshManager>();
        services.AddSingleton<DebugLayout>();
        services.AddSingleton
        (sp => new CustomizationEditorView
         (
             sp.GetRequiredService<PluginConfig>(),
             sp.GetRequiredService<DebugDrawer>(),
             sp.GetRequiredService<DebugGameCollision>(),
             sp.GetRequiredService<NavmeshManager>(),
             sp.GetRequiredService<PluginPaths>().ConfigDirectory
         )
        );
        services.AddSingleton<MainWindow>();
        services.AddSingleton<PluginWindows>();
        services.AddSingleton<PluginCommands>();
        services.AddSingleton<PluginIPC>();
        services.AddSingleton<PluginRuntime>();

        return services;
    }

    public static void ActivatePluginServices
    (
        this IServiceProvider serviceProvider
    )
    {
        PluginFont.Init();
        serviceProvider.GetRequiredService<PluginRuntime>();
        serviceProvider.GetRequiredService<SceneTransitionPathCleaner>();
        serviceProvider.GetRequiredService<PluginWindows>();
        serviceProvider.GetRequiredService<PluginCommands>();
        serviceProvider.GetRequiredService<PluginIPC>();
    }
}
