using System.Numerics;
using DotRecast.Core;
using DotRecast.Detour;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Extensions;
using vnavmesh.Core.Navigation.Models;

namespace vnavmesh.Core.Navigation.Ground;

using static DtDetour;

public sealed class GroundSpatialIndex
{
    public Navmesh NavmeshData { get; }

    public NavigationOptions Options { get; }

    public IDtQueryFilter AllTraversableFilter { get; } = new DtQueryDefaultFilter();

    public GroundAreaCostFilter GroundAreaFilter { get; }

    public DtNavMeshQuery MeshQuery
    {
        get
        {
            ObjectDisposedException.ThrowIf(released, this);

            var existing = Volatile.Read(ref meshQuery);
            if (existing != null)
                return existing;

            var created = new DtNavMeshQuery(NavmeshData.Mesh);
            return Interlocked.CompareExchange(ref meshQuery, created, null) ?? created;
        }
    }

    private readonly MeshNearestPointQuery nearestPointQuery;

    private DtNavMeshQuery? meshQuery;
    private bool            released;
    private long            floorSourcePoly;
    private HashSet<long>?  floorReachablePolys;

    public GroundSpatialIndex
    (
        Navmesh           navmesh,
        NavigationOptions options
    )
    {
        NavmeshData       = navmesh;
        Options           = options;
        GroundAreaFilter  = new(navmesh);
        nearestPointQuery = new(navmesh.Mesh);
    }

    public void ReleaseRetainedState()
    {
        meshQuery           = null;
        floorReachablePolys = null;
        released            = true;
    }

    public (int X, int Z) FindMeshTile
    (
        Vector3 position
    )
    {
        MeshQuery.GetAttachedNavMesh().CalcTileLoc(position.ToRecast(), out var tileX, out var tileZ);
        return (tileX, tileZ);
    }

    public (Vector3 Min, Vector3 Max) GetMeshTileBounds
    (
        int tileX,
        int tileZ
    )
    {
        ref readonly var param = ref MeshQuery.GetAttachedNavMesh().GetParams();
        var              min   = new Vector3(param.orig.X + (tileX * param.tileWidth), param.orig.Y, param.orig.Z + (tileZ * param.tileHeight));
        var              max   = new Vector3(min.X        + param.tileWidth,           min.Y,        min.Z        + param.tileHeight);
        return (min, max);
    }

    public bool IsPointOnMesh
    (
        Vector3 p,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        ContainsPoint(p, new(0, halfExtentY, 0), allowUnreachable);

    public bool ContainsPoint
    (
        Vector3 p,
        Vector3 halfExtents,
        bool    allowUnreachable = true
    )
    {
        var filter = allowUnreachable ?
                         AllTraversableFilter :
                         GroundAreaFilter;
        var reference = nearestPointQuery.FindNearest(p, halfExtents, filter, out _, out var isOverPoly);

        if (halfExtents is { X: 0, Z: 0 })
            return isOverPoly;

        return reference != 0;
    }

    public long FindNearestMeshPoly
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        nearestPointQuery.FindNearest
        (
            p,
            halfExtentXZ,
            halfExtentY,
            allowUnreachable ?
                AllTraversableFilter :
                GroundAreaFilter,
            out _,
            out _
        );

    public List<long> FindIntersectingMeshPolys
    (
        Vector3 p,
        Vector3 halfExtent,
        bool    allowUnreachable = true
    )
    {
        var capacity = 256;

        while (true)
        {
            var refs  = new long[capacity];
            var query = new DtCollectPolysQuery(refs, refs.Length);
            MeshQuery.QueryPolygons
            (
                p.ToRecast(),
                halfExtent.ToRecast(),
                allowUnreachable ?
                    AllTraversableFilter :
                    GroundAreaFilter,
                query
            );
            if (!query.Overflowed())
                return [.. refs.AsSpan(0, query.NumCollected()).ToArray()];

            capacity *= 2;
        }
    }

    public Vector3? FindNearestPointOnMeshPoly
    (
        Vector3 p,
        long    poly
    ) =>
        TryClosestPointOnPolyWithFlags(p, poly, out var closest) ?
            closest :
            null;

    public Vector3? FindNearestPointOnMesh
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        FindNearestPointOnMesh(p, new(halfExtentXZ, halfExtentY, halfExtentXZ), allowUnreachable);

    public Vector3? FindNearestPointOnMesh
    (
        Vector3 p,
        Vector3 halfExtents,
        bool    allowUnreachable = true
    )
    {
        var reference = nearestPointQuery.FindNearest
        (
            p,
            halfExtents,
            allowUnreachable ?
                AllTraversableFilter :
                GroundAreaFilter,
            out var point,
            out _
        );
        return reference != 0 ?
                   point :
                   null;
    }

    public bool IsReachable
    (
        Vector3 from,
        Vector3 to
    )
    {
        var fromPoly = FindNearestMeshPoly(from, allowUnreachable: false);
        if (fromPoly == 0)
            return false;

        var toPoly = FindNearestMeshPoly(to, allowUnreachable: false);
        if (toPoly == 0)
            return false;

        if (fromPoly == toPoly)
            return true;

        var navmesh = MeshQuery.GetAttachedNavMesh();
        var visited = new HashSet<long> { fromPoly };
        var queue   = new Queue<long>();
        queue.Enqueue(fromPoly);

        while (queue.Count > 0)
        {
            var current = queue.Dequeue();
            navmesh.GetTileAndPolyByRefUnsafe(current, out var tile, out var poly);

            for (var i = poly.firstLink; i != DT_NULL_LINK; i = tile.links[i].next)
            {
                var neighbourRef = tile.links[i].refs;
                if (neighbourRef == 0)
                    continue;

                if (neighbourRef == toPoly)
                    return true;

                if (!visited.Add(neighbourRef))
                    continue;

                navmesh.GetTileAndPolyByRefUnsafe(neighbourRef, out var neighbourTile, out var neighbourPoly);
                if (!GroundAreaFilter.PassFilter(neighbourRef, neighbourTile, neighbourPoly))
                    continue;

                queue.Enqueue(neighbourRef);
            }
        }

        return false;
    }

    public Vector3? FindRandomPointOnMeshAroundCircle
    (
        Vector3 center,
        float   maxRadius,
        bool    allowUnreachable = true
    )
    {
        if (maxRadius <= 0)
            return null;

        var filter = allowUnreachable ?
                         AllTraversableFilter :
                         GroundAreaFilter;
        var startRef = FindNearestMeshPoly(center, 8, 8, allowUnreachable);
        if (startRef == 0)
            return null;

        var status = MeshQuery.FindRandomPointWithinCircle
            (startRef, center.ToRecast(), maxRadius, filter, new RcRand(Random.Shared.NextInt64()), out _, out var point);
        return status.Succeeded() ?
                   point.ToSystem() :
                   null;
    }

    public Vector3? FindPointOnFloor
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        bool    allowUnreachable = true
    )
    {
        var floor = FindPointOnFloorStrict(p, halfExtentXZ, allowUnreachable);
        if (floor is { } strictFloor)
            return strictFloor;

        var         searchRadius = MathF.Max(halfExtentXZ, MathF.Max(Options.PathTolerance, 0.5f));
        Span<float> extraRadii   = stackalloc float[3];
        extraRadii[0] = searchRadius * 1.5f;
        extraRadii[1] = searchRadius * 2.0f;
        extraRadii[2] = searchRadius + MathF.Max(4f, searchRadius);

        foreach (var t in extraRadii)
        {
            var radius = MathF.Max(searchRadius, t);
            floor = FindPointOnFloorStrict(p, radius, allowUnreachable);
            if (floor is not { } expandedFloor)
                continue;

            return expandedFloor;
        }

        var fallbackRadius = MathF.Max(searchRadius * 2.0f, searchRadius + 4f);
        var nearestPoint   = FindNearestPointOnMesh(p, fallbackRadius, 2048, allowUnreachable);
        if (nearestPoint is not { } fallbackFloor ||
            fallbackFloor.Y > p.Y + float.Epsilon)
            return null;

        var horizontalDistance = HorizontalDistanceXZ(p, fallbackFloor);
        if (horizontalDistance > fallbackRadius + MathF.Max(Options.PathTolerance, 0.25f))
            return null;

        return fallbackFloor;
    }

    public Vector3? QueryFloorPoint
    (
        Vector3                   sourcePosition,
        Vector3                   p,
        float                     halfExtentXZ,
        bool                      allowUnreachable,
        VoxelMap?                 volume,
        ulong                     sourceVoxel,
        Func<ulong, ulong, bool>? isVolumeConnected,
        bool                      restrictToReachablePolys
    )
    {
        IReadOnlySet<long>? reachable = null;

        if (restrictToReachablePolys)
        {
            var sourcePoly = FindNearestMeshPoly(sourcePosition, allowUnreachable: false);
            if (sourcePoly == 0)
                return null;

            if (floorReachablePolys == null ||
                floorSourcePoly     != sourcePoly)
            {
                floorReachablePolys = FindReachableMeshPolys(sourcePoly);
                floorSourcePoly     = sourcePoly;
            }

            reachable = floorReachablePolys;
        }

        var query = new MeshFloorPointQuery
        (
            NavmeshData.Mesh,
            p.ToRecast(),
            volume,
            sourceVoxel,
            isVolumeConnected,
            reachable
        );
        MeshQuery.QueryPolygons
        (
            new(p.X, 0, p.Z),
            new(halfExtentXZ, float.MaxValue, halfExtentXZ),
            allowUnreachable ?
                AllTraversableFilter :
                GroundAreaFilter,
            query
        );
        return query.Point;
    }

    public HashSet<long> FindReachableMeshPolys
    (
        params long[] starting
    )
    {
        HashSet<long> result = [];

        List<long> queue = [.. starting];
        queue.RemoveAll(s => s == 0);

        while (queue.Count > 0)
        {
            var next = queue[^1];
            queue.RemoveAt(queue.Count - 1);

            if (!result.Add(next))
                continue;

            MeshQuery.GetAttachedNavMesh().GetTileAndPolyByRefUnsafe(next, out var nextTile, out var nextPoly);

            for (var i = nextPoly.firstLink; i != DT_NULL_LINK; i = nextTile.links[i].next)
            {
                var neighbourRef = nextTile.links[i].refs;
                if (neighbourRef != 0)
                    queue.Add(neighbourRef);
            }
        }

        return result;
    }

    private bool TryClosestPointOnPolyWithFlags
    (
        Vector3     point,
        long        poly,
        out Vector3 closestPoint
    )
    {
        if (MeshQuery.ClosestPointOnPoly(poly, point.ToRecast(), out var closest, out _).Succeeded())
        {
            closestPoint = closest.ToSystem();
            return true;
        }

        closestPoint = default;
        return false;
    }

    private Vector3? FindPointOnFloorStrict
    (
        Vector3 p,
        float   halfExtentXZ,
        bool    allowUnreachable
    )
    {
        var query = new MeshFloorPointQuery(NavmeshData.Mesh, p.ToRecast());
        MeshQuery.QueryPolygons
        (
            p.ToRecast(),
            new(halfExtentXZ, 2048, halfExtentXZ),
            allowUnreachable ?
                AllTraversableFilter :
                GroundAreaFilter,
            query
        );
        return query.Point;
    }

    private static float HorizontalDistanceXZ
    (
        Vector3 left,
        Vector3 right
    )
    {
        var dx = left.X             - right.X;
        var dz = left.Z             - right.Z;
        return MathF.Sqrt((dx * dx) + (dz * dz));
    }
}
