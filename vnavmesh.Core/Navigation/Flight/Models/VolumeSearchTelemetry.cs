namespace vnavmesh.Core.Navigation.Flight.Models;

public readonly record struct VolumeSearchTelemetry
(
    int                     VisitedNodes,
    int                     GeneratedNodes,
    int                     LineOfSightChecks,
    int                     LineOfSightHits,
    int                     PeakOpenListSize,
    int                     CoarseExpandedNodes,
    VolumeSearchTermination Termination,
    int                     SearchAttempts,
    float                   HeuristicWeight
);
