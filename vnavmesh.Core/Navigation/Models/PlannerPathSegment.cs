using System.Numerics;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Ground.Models;

namespace vnavmesh.Core.Navigation.Models;

public sealed class PlannerPathSegment
{
    public required NavigationMode               NavigationMode           { get; init; }
    public required NavigationSegmentKind        SegmentKind            { get; init; }
    public required bool                       AllowVerticalControl   { get; init; }
    public required PlannerSegmentGeometryKind GeometryKind           { get; init; }
    public required Vector3                    TraversalStartPosition { get; init; }
    public required Vector3                    StartPosition          { get; init; }
    public required Vector3                    EndPosition            { get; init; }

    public IReadOnlyList<long>    Corridor       { get; init; } = [];
    public IReadOnlyList<Vector3> Points         { get; init; } = [];
    public GroundCorridorPayload? GroundCorridor { get; init; }
}
