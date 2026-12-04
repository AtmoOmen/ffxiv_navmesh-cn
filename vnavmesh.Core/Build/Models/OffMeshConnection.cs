using System.Numerics;
using vnavmesh.Core.Build.Ground;
using vnavmesh.Core.Build.Ground.Models;

namespace vnavmesh.Core.Build.Models;

public readonly record struct OffMeshConnection
(
    Vector3                      Start,
    Vector3                      End,
    float                        Radius,
    bool                         Bidirectional,
    int                          UserId,
    int                          Area,
    int                          Flags,
    int                          Kind,
    NavmeshLinkTraversalProfile? TraversalProfile = null
);
