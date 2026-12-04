using System.Numerics;
using vnavmesh.Core.Navigation.Enums;

namespace vnavmesh.Core.Navigation.Models;

public sealed class PlannerResult
{
    public required PathfindStatus Status               { get; init; }
    public required NavigationMode   RequestedMode        { get; init; }
    public required Vector3        RequestedDestination { get; init; }
    public required Vector3        FinalDestination     { get; init; }
    public required float          DestinationTolerance { get; init; }

    public IReadOnlyList<PlannerPathSegment> Segments { get; init; } = [];

    public bool Succeeded =>
        Status != PathfindStatus.Failed;
}
