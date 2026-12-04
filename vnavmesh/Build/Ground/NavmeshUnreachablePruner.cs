using System.Numerics;
using DotRecast.Detour;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Extensions;

namespace vnavmesh.Build.Ground;

using static DtDetour;

public static class NavmeshUnreachablePruner
{
    private static readonly DtQueryDefaultFilter SPruneFilter = new();

    public static void PruneMesh
    (
        DtNavMesh            mesh,
        IEnumerable<Vector3> points
    )
    {
        var query      = new DtNavMeshQuery(mesh);
        var startPolys = CollectPruneSeedPolys(query, points).ToArray();
        Log($"裁剪起始多边形: {string.Join(", ", startPolys.Select(p => p.ToString("X")))}");

        if (startPolys.Length == 0)
        {
            Log("已跳过不可达裁剪：未能从种子点定位到任何起始多边形");
            return;
        }

        var topology = BuildPruneTopology(mesh);

        if (topology.TotalTraversablePolyCount == 0)
        {
            Log("已跳过不可达裁剪：导航网格中没有可裁剪的可通行多边形");
            return;
        }

        HashSet<int> keptComponents = [];

        foreach (var polyRef in startPolys)
        {
            if (topology.ComponentByPoly.TryGetValue(polyRef, out var componentIndex))
                keptComponents.Add(componentIndex);
        }

        if (keptComponents.Count == 0)
        {
            Log("已跳过不可达裁剪：种子多边形未落入任何可通行连通块");
            return;
        }

        var extraKeepThreshold = Math.Max
        (
            PRUNE_PRESERVE_COMPONENT_MIN_POLYS,
            (int)MathF.Ceiling(topology.TotalTraversablePolyCount * PRUNE_PRESERVE_COMPONENT_MIN_RATIO)
        );
        List<int> additionallyPreservedComponents = [];

        for (var componentIndex = 0; componentIndex < topology.Components.Count; ++componentIndex)
        {
            if (keptComponents.Contains(componentIndex))
                continue;

            var polyCount = topology.Components[componentIndex].PolyRefs.Count;
            if (polyCount < extraKeepThreshold)
                continue;

            keptComponents.Add(componentIndex);
            additionallyPreservedComponents.Add(componentIndex);
        }

        var keptPolyCount = CountComponentPolys(topology.Components, keptComponents);
        var keptRatio     = keptPolyCount / (float)topology.TotalTraversablePolyCount;

        if (keptRatio < PRUNE_MIN_KEEP_RATIO)
        {
            Log
            (
                $"已跳过不可达裁剪：种子仅覆盖 {keptPolyCount}/{topology.TotalTraversablePolyCount} 个可通行多边形（{keptRatio:P1}），" +
                $"连通块数 = {topology.Components.Count}，疑似被地形裂缝切成多个有效区域"
            );
            return;
        }

        HashSet<long> reachablePolys = [];

        foreach (var componentIndex in keptComponents)
        {
            foreach (var polyRef in topology.Components[componentIndex].PolyRefs)
                reachablePolys.Add(polyRef);
        }

        var pruneCount = 0;

        foreach (var pref in topology.TraversablePolyRefs)
        {
            if (mesh.GetPolyFlags(pref, out var fl).Failed())
            {
                Log($"读取多边形标记失败: {pref:X}");
                continue;
            }

            if (reachablePolys.Contains(pref))
            {
                if (mesh.SetPolyFlags(pref, fl & ~(int)NavmeshPolyFlags.Unreachable).Failed())
                    Log($"写入多边形标记失败: {pref:X}");
            }
            else
            {
                pruneCount++;
                if (mesh.SetPolyFlags(pref, fl | (int)NavmeshPolyFlags.Unreachable).Failed())
                    Log($"写入多边形标记失败: {pref:X}");
            }
        }

        var extraComponentText = additionallyPreservedComponents.Count > 0 ?
                                     $"，额外保留大连通块 = {string.Join(", ", additionallyPreservedComponents.Select(i => $"{i}:{topology.Components[i].PolyRefs.Count}"))}" :
                                     "";
        Log
        (
            $"已裁剪不可达多边形 {pruneCount} 个，保留 {keptPolyCount}/{topology.TotalTraversablePolyCount} 个可通行多边形，" +
            $"连通块数 = {topology.Components.Count}，种子命中连通块 = {keptComponents.Count - additionallyPreservedComponents.Count}{extraComponentText}"
        );
    }

    private static HashSet<long> CollectPruneSeedPolys
    (
        DtNavMeshQuery       query,
        IEnumerable<Vector3> points
    )
    {
        HashSet<long> result = [];

        foreach (var point in points)
        {
            foreach (var poly in FindPruneSeedPolys(query, point))
                result.Add(poly);
        }

        return result;
    }

    private static HashSet<long> FindPruneSeedPolys
    (
        DtNavMeshQuery query,
        Vector3        point
    )
    {
        HashSet<long> result = [];

        foreach (var poly in FindIntersectingMeshPolys(query, point, new(PRUNE_SEED_HALF_EXTENT_XZ, PRUNE_SEED_HALF_EXTENT_Y, PRUNE_SEED_HALF_EXTENT_XZ)))
        {
            if (!query.ClosestPointOnPoly(poly, point.ToRecast(), out var closest, out _).Succeeded())
                continue;

            var closestPoint = closest.ToSystem();
            var dx           = closestPoint.X - point.X;
            var dz           = closestPoint.Z - point.Z;
            var horizontalSq = (dx * dx)      + (dz * dz);
            if (horizontalSq > PRUNE_SEED_MAX_HORIZONTAL_DISTANCE * PRUNE_SEED_MAX_HORIZONTAL_DISTANCE)
                continue;

            if (MathF.Abs(closestPoint.Y - point.Y) > PRUNE_SEED_MAX_VERTICAL_DISTANCE)
                continue;

            result.Add(poly);
        }

        if (result.Count > 0)
            return result;

        query.FindNearestPoly
        (
            point.ToRecast(),
            new(PRUNE_SEED_HALF_EXTENT_XZ, PRUNE_SEED_HALF_EXTENT_Y, PRUNE_SEED_HALF_EXTENT_XZ),
            SPruneFilter,
            out var nearestRef,
            out _,
            out _
        );
        return nearestRef != 0 ?
                   [nearestRef] :
                   [];
    }

    private static List<long> FindIntersectingMeshPolys
    (
        DtNavMeshQuery query,
        Vector3        point,
        Vector3        halfExtent
    )
    {
        var capacity = 256;

        while (true)
        {
            var refs      = new long[capacity];
            var collector = new DtCollectPolysQuery(refs, refs.Length);
            var status    = query.QueryPolygons(point.ToRecast(), halfExtent.ToRecast(), SPruneFilter, collector);
            if (status.Failed())
                return [];

            if (!collector.Overflowed())
                return [.. refs.AsSpan(0, collector.NumCollected()).ToArray()];

            capacity *= 2;
        }
    }

    private static PruneTopology BuildPruneTopology
    (
        DtNavMesh mesh
    )
    {
        var                   traversablePolyRefs = CollectTraversableMeshPolyRefs(mesh);
        var                   traversablePolySet  = traversablePolyRefs.ToHashSet();
        Dictionary<long, int> componentByPoly     = new(traversablePolyRefs.Count);
        List<PruneComponent>  components          = [];
        List<long>            queue               = [];

        foreach (var rootPolyRef in traversablePolyRefs)
        {
            if (componentByPoly.ContainsKey(rootPolyRef))
                continue;

            var        componentIndex    = components.Count;
            List<long> componentPolyRefs = [];
            queue.Add(rootPolyRef);

            while (queue.Count > 0)
            {
                var currentPolyRef = queue[^1];
                queue.RemoveAt(queue.Count - 1);

                if (!componentByPoly.TryAdd(currentPolyRef, componentIndex))
                    continue;

                componentPolyRefs.Add(currentPolyRef);

                mesh.GetTileAndPolyByRefUnsafe(currentPolyRef, out var currentTile, out var currentPoly);

                for (var linkIndex = currentPoly.firstLink; linkIndex != DtDetour.DT_NULL_LINK; linkIndex = currentTile.links[linkIndex].next)
                {
                    var neighbourRef = currentTile.links[linkIndex].refs;
                    if (neighbourRef != 0 && traversablePolySet.Contains(neighbourRef) && !componentByPoly.ContainsKey(neighbourRef))
                        queue.Add(neighbourRef);
                }
            }

            components.Add(new(componentPolyRefs));
        }

        return new(components, componentByPoly, traversablePolyRefs);
    }

    private static List<long> CollectTraversableMeshPolyRefs
    (
        DtNavMesh mesh
    )
    {
        List<long> result = [];

        for (var tileIndex = 0; tileIndex < mesh.GetMaxTiles(); ++tileIndex)
        {
            var tile = mesh.GetTile(tileIndex);
            if (tile.data?.header == null)
                continue;

            var polyRefBase = mesh.GetPolyRefBase(tile);

            for (var polyIndex = 0; polyIndex < tile.data.header.polyCount; ++polyIndex)
            {
                var polyRef = polyRefBase | (uint)polyIndex;

                if (mesh.GetPolyFlags(polyRef, out var flags).Failed())
                {
                    Log($"读取多边形标记失败: {polyRef:X}");
                    continue;
                }

                if ((flags & (int)NavmeshPolyFlags.AllTraversable) != 0)
                    result.Add(polyRef);
            }
        }

        return result;
    }

    private static int CountComponentPolys
    (
        IReadOnlyList<PruneComponent> components,
        IEnumerable<int>              componentIndices
    )
    {
        var count = 0;
        foreach (var componentIndex in componentIndices)
            count += components[componentIndex].PolyRefs.Count;
        return count;
    }

    private static void Log
    (
        string message
    ) =>
        Service.Log.Debug($"[NavmeshUnreachablePruner] [{Environment.CurrentManagedThreadId}] {message}");

    private const float PRUNE_SEED_HALF_EXTENT_XZ          = 8.0f;
    private const float PRUNE_SEED_HALF_EXTENT_Y           = 16.0f;
    private const float PRUNE_SEED_MAX_HORIZONTAL_DISTANCE = 8.0f;
    private const float PRUNE_SEED_MAX_VERTICAL_DISTANCE   = 12.0f;
    private const float PRUNE_PRESERVE_COMPONENT_MIN_RATIO = 0.05f;
    private const int   PRUNE_PRESERVE_COMPONENT_MIN_POLYS = 256;
    private const float PRUNE_MIN_KEEP_RATIO               = 0.40f;

    private sealed record PruneComponent
    (
        List<long> PolyRefs
    );

    private sealed record PruneTopology
    (
        List<PruneComponent>  Components,
        Dictionary<long, int> ComponentByPoly,
        List<long>            TraversablePolyRefs
    )
    {
        public int TotalTraversablePolyCount => TraversablePolyRefs.Count;
    }
}
