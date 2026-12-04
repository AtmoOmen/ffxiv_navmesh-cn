using System.Numerics;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Ground.Models;

namespace vnavmesh.Core.Navigation.Models;

public sealed class PostprocessedPathSegment
{
    public required NavigationMode           NavigationMode         { get; init; }
    public required NavigationSegmentKind    SegmentKind          { get; init; }
    public required bool                   AllowVerticalControl { get; init; }
    public required Vector3                StartPosition        { get; init; }
    public required float                  CompletionTolerance  { get; init; }
    public          IReadOnlyList<Vector3> Waypoints            { get; init; } = [];
    public          GroundCorridorPayload? GroundCorridor       { get; init; }
}
