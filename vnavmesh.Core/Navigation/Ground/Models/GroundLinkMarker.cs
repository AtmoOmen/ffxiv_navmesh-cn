using System.Numerics;
using vnavmesh.Core.Build.Ground;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Build.Ground.Models;

namespace vnavmesh.Core.Navigation.Ground.Models;

public readonly record struct GroundLinkMarker
(
    int                          CornerIndex,
    Vector3                      Position,
    long                         PolyRef,
    NavmeshOffMeshKind           Kind,
    NavmeshLinkTraversalProfile? TraversalProfile       = null,
    float                        EstimatedTraversalCost = 0f
);
