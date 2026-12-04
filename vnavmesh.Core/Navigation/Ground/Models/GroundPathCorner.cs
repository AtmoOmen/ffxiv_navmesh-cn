using System.Numerics;
using vnavmesh.Core.Build.Ground;
using vnavmesh.Core.Build.Ground.Enums;

namespace vnavmesh.Core.Navigation.Ground.Models;

public readonly record struct GroundPathCorner
(
    Vector3             Position,
    long                PolyRef,
    byte                StraightPathFlags,
    NavmeshArea         Area,
    NavmeshOffMeshKind? LinkKind,
    int                 SourceIndex
);
