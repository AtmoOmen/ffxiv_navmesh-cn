using System.Numerics;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Ground;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Build.Ground.Models;
using vnavmesh.Core.Extensions;

namespace vnavmesh.Core.Navigation.Ground;

using static DtDetour;

public sealed class GroundAreaCostFilter
(
    Navmesh  navmeshData,
    bool     excludeUnreachable = true,
    Vector3? avoidCenter        = null,
    float    avoidRadius        = 0,
    long     allowedStartRef    = 0,
    long     allowedEndRef      = 0
) : IDtQueryFilter
{
    private readonly DtQueryDefaultFilter filter = new
    (
        (int)NavmeshPolyFlags.AllTraversable,
        excludeUnreachable ?
            (int)NavmeshPolyFlags.Unreachable :
            0,
        CreatePassCosts()
    );

    public bool RequiresZeroHeuristic => navmeshData.HasHeuristicSensitiveOffMeshLinks;

    public float GetCost
    (
        RcVec3f    pa,
        RcVec3f    pb,
        long       prevRef,
        DtMeshTile prevTile,
        DtPoly     prevPoly,
        long       curRef,
        DtMeshTile curTile,
        DtPoly     curPoly,
        long       nextRef,
        DtMeshTile nextTile,
        DtPoly     nextPoly
    )
    {
        var area = (NavmeshArea)curPoly.GetArea();
        if (area == NavmeshArea.Null)
            return float.MaxValue;

        if (area == NavmeshArea.Ground)
            return Vector3.Distance(pa.ToSystem(), pb.ToSystem());

        var kind = NavmeshLinkTraversalProfiles.ResolveKind(area);
        if (kind == null)
            return Vector3.Distance(pa.ToSystem(), pb.ToSystem());

        var traversalProfile = navmeshData.TryGetOffMeshLink(curRef, out var link) ?
                                   link.TraversalProfile :
                                   null;
        return NavmeshLinkTraversalProfiles.EstimateCost(pa.ToSystem(), pb.ToSystem(), kind.Value, traversalProfile);
    }

    public bool PassFilter
    (
        long       refs,
        DtMeshTile tile,
        DtPoly     poly
    )
    {
        if (avoidRadius > 0                &&
            refs        != allowedStartRef &&
            refs        != allowedEndRef   &&
            PolyIntersectsAvoid(tile, poly))
            return false;

        return filter.PassFilter(refs, tile, poly);
    }

    private bool PolyIntersectsAvoid
    (
        DtMeshTile tile,
        DtPoly     poly
    )
    {
        if (avoidCenter is not { } center)
            return false;

        if (poly.vertCount == 0)
            return false;

        var sumX = 0f;
        var sumZ = 0f;

        for (var i = 0; i < poly.vertCount; ++i)
        {
            var vertexIndex = poly.verts[i] * 3;
            sumX += tile.data.verts[vertexIndex];
            sumZ += tile.data.verts[vertexIndex + 2];
        }

        var inv         = 1f   / poly.vertCount;
        var polyCenterX = sumX * inv;
        var polyCenterZ = sumZ * inv;
        var extentSq    = 0f;

        for (var i = 0; i < poly.vertCount; ++i)
        {
            var vertexIndex = poly.verts[i] * 3;
            var dx          = tile.data.verts[vertexIndex]     - polyCenterX;
            var dz          = tile.data.verts[vertexIndex + 2] - polyCenterZ;
            extentSq = MathF.Max(extentSq, (dx * dx) + (dz * dz));
        }

        var distX = polyCenterX - center.X;
        var distZ = polyCenterZ - center.Z;
        return MathF.Sqrt((distX * distX) + (distZ * distZ)) < avoidRadius + MathF.Sqrt(extentSq);
    }

    public bool TryGetRegisteredTraversalProfile
    (
        long                             polyRef,
        out NavmeshLinkTraversalProfile? traversalProfile
    )
    {
        if (navmeshData.TryGetOffMeshLink(polyRef, out var link))
        {
            traversalProfile = link.TraversalProfile;
            return true;
        }

        traversalProfile = null;
        return false;
    }

    private static float[] CreatePassCosts()
    {
        var costs = new float[DT_MAX_AREAS];
        Array.Fill(costs, 1f);
        costs[(int)NavmeshArea.Null] = float.MaxValue;
        return costs;
    }
}
