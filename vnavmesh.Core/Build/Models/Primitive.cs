using vnavmesh.Core.Build.Enums;

namespace vnavmesh.Core.Build.Models;

public record struct Primitive
(
    int            V1,
    int            V2,
    int            V3,
    PrimitiveFlags Flags,
    ulong          Material = 0
);
