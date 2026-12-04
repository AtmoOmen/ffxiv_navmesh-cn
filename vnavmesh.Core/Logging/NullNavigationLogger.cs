namespace vnavmesh.Core.Logging;

public sealed class NullNavigationLogger : INavigationLogger
{
    public static NullNavigationLogger Instance { get; } = new();

    public void Log
    (
        NavigationLogLevel level,
        string             message
    )
    {
    }
}
