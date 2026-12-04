using System.Reflection;
using Dalamud.Plugin;
using Microsoft.Extensions.DependencyInjection;
using vnavmesh.Build;
using vnavmesh.Internal;
using vnavmesh.Movement;
using vnavmesh.Movement.Execution;
using vnavmesh.UI.Windows;

namespace vnavmesh;

public sealed class Plugin : IDalamudPlugin
{
    public static Version Version { get; private set; } = null!;
    
    private readonly ServiceProvider serviceProvider;

    public void Dispose() =>
        serviceProvider.Dispose();

    public Plugin
    (
        IDalamudPluginInterface dalamud
    )
    {
        MarkCurrentThreadAsMainThread();
        
        Version = Assembly.GetExecutingAssembly().GetName().Version;

        if (!dalamud.ConfigDirectory.Exists)
            dalamud.ConfigDirectory.Create();

        dalamud.Create<Service>();
        serviceProvider = new ServiceCollection()
                          .AddPluginServices()
                          .BuildServiceProvider
                          (
                              new ServiceProviderOptions
                              {
                                  ValidateOnBuild = true,
                                  ValidateScopes  = true
                              }
                          );
        serviceProvider.ActivatePluginServices();

        return;

        void MarkCurrentThreadAsMainThread()
        {
            var threadSafetyType = dalamud.GetType().Assembly.GetType("Dalamud.Utility.ThreadSafety", true);
            var markMainThread   = threadSafetyType?.GetMethod("MarkMainThread", BindingFlags.Static | BindingFlags.NonPublic);
            markMainThread?.Invoke(null, null);
        }
    }

    public static void DuoLog
    (
        Exception ex
    )
    {
        DuoLog(ex, ex.Message);
        throw ex;
    }

    public static void DuoLog
    (
        Exception ex,
        string    message
    )
    {
        Service.ChatGui.Print($"[{Service.PluginInterface.Manifest.Name}] {message}");
        Service.Log.Error(ex, message);
    }
}

