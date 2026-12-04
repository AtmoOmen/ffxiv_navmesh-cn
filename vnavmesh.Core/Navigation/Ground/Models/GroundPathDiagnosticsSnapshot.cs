namespace vnavmesh.Core.Navigation.Ground.Models;

public sealed class GroundPathDiagnosticsSnapshot
{
    public required long GroundQueries               { get; init; }
    public required long FailedQueries               { get; init; }
    public required long PartialQueries              { get; init; }
    public required long ReachedWithinRangeQueries   { get; init; }
    public required long GeneratedClimbLinksAccepted { get; init; }
    public required long GeneratedJumpLinksAccepted  { get; init; }
}
