using System.Numerics;

namespace vnavmesh.Core.Navigation.Flight.Models;

public readonly record struct VolumeNeighbourEvaluation
(
    ulong   Voxel,
    int     BestParentIndex,
    Vector3 BestPosition,
    float   BestScore
);
