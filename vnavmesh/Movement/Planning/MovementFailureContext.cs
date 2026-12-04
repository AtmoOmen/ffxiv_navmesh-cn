using System.Numerics;
using vnavmesh.Core.Navigation.Enums;

namespace vnavmesh.Movement.Planning;

internal readonly record struct MovementFailureContext
(
    MovementFailureReason Reason,
    NavigationMode          RequestedMode,
    NavigationSegmentKind   CurrentSegmentKind,
    Vector3               RequestedDestination,
    float                 DestinationTolerance,
    Vector3               FinalActiveWaypoint
);
