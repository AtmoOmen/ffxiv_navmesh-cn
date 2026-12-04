using System.Runtime.InteropServices;
using vnavmesh.Core.Build.Enums;
using vnavmesh.Core.Geometry;

namespace vnavmesh.Core.Build.Models;

public sealed class Mesh
{
    public List<MeshPart>     Parts     = [];
    public List<MeshInstance> Instances = [];
    public MeshType           MeshType;
    public AABB               LocalBounds;

    public Span<MeshPart> PartSpan => CollectionsMarshal.AsSpan(Parts);
}
