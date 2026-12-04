using Dalamud.Game.ClientState.Conditions;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Models;

namespace vnavmesh.Movement.Planning;

internal sealed class MovementPlanBuilder
{
    public MovementPlan Build
    (
        PostprocessedPath path
    )
    {
        var segments                      = new List<MovementSegment>();
        var shouldNormalizeTakeoffSegment = path.RequestedMode == NavigationMode.Flight && !IsAirborne;

        if (shouldNormalizeTakeoffSegment)
        {
            segments.Add
            (
                new()
                {
                    Kind                = NavigationSegmentKind.Takeoff,
                    NavigationMode        = NavigationMode.Flight,
                    CompletionTolerance = 0
                }
            );
        }

        segments.AddRange
        (
            path.Segments.Select
            (segment =>
                {
                    var resolvedSegment = shouldNormalizeTakeoffSegment && segment.SegmentKind == NavigationSegmentKind.FlightTraverse ?
                                              NormalizeTakeoffSegment(segment) :
                                              segment;
                    if (segment.SegmentKind == NavigationSegmentKind.FlightTraverse)
                        shouldNormalizeTakeoffSegment = false;
                    return BuildSegment(resolvedSegment);
                }
            )
        );

        return new()
        {
            RequestedMode        = path.RequestedMode,
            RequestedDestination = path.RequestedDestination,
            FinalDestination     = path.FinalDestination,
            DestinationTolerance = path.DestinationTolerance,
            Segments             = segments
        };
    }

    private static PostprocessedPathSegment NormalizeTakeoffSegment
    (
        PostprocessedPathSegment segment
    )
    {
        var normalizedWaypoints = FlightWaypointNormalizer.NormalizeForTakeoff(segment.Waypoints, segment.StartPosition);
        return new()
        {
            NavigationMode         = segment.NavigationMode,
            SegmentKind          = segment.SegmentKind,
            AllowVerticalControl = segment.AllowVerticalControl,
            StartPosition        = segment.StartPosition,
            CompletionTolerance  = segment.CompletionTolerance,
            Waypoints            = normalizedWaypoints,
            GroundCorridor       = segment.GroundCorridor
        };
    }

    private static MovementSegment BuildSegment
    (
        PostprocessedPathSegment segment
    ) =>
        new()
        {
            Kind                = segment.SegmentKind,
            NavigationMode        = segment.NavigationMode,
            StartPosition       = segment.StartPosition,
            CompletionTolerance = segment.CompletionTolerance,
            Waypoints           = [.. segment.Waypoints],
            GroundCorridor      = segment.GroundCorridor
        };

    private static bool IsAirborne => Service.Condition[ConditionFlag.InFlight] || Service.Condition[ConditionFlag.Diving];
}
