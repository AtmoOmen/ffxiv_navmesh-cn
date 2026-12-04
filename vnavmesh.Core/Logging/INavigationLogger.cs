namespace vnavmesh.Core.Logging;

public interface INavigationLogger
{
    void Log
    (
        NavigationLogLevel level,
        string             message
    );

    void Debug
    (
        string message
    ) =>
        Log(NavigationLogLevel.Debug, message);

    void Information
    (
        string message
    ) =>
        Log(NavigationLogLevel.Information, message);

    void Warning
    (
        string message
    ) =>
        Log(NavigationLogLevel.Warning, message);

    void Error
    (
        string message
    ) =>
        Log(NavigationLogLevel.Error, message);
}
