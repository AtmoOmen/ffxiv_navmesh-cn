using Dalamud.Plugin.Services;
using vnavmesh.Core.Logging;

namespace vnavmesh.Internal;

public sealed class DalamudNavigationLogger : INavigationLogger
{
    public static DalamudNavigationLogger Instance { get; } = new();

    public void Log
    (
        NavigationLogLevel level,
        string             message
    )
    {
        switch (level)
        {
            case NavigationLogLevel.Debug:
                Service.Log.Debug(message);
                break;
            case NavigationLogLevel.Information:
                Service.Log.Information(message);
                break;
            case NavigationLogLevel.Warning:
                Service.Log.Warning(message);
                break;
            case NavigationLogLevel.Error:
                Service.Log.Error(message);
                break;
        }
    }
}
