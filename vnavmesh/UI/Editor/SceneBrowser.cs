using Dalamud.Bindings.ImGui;
using SharpDX;
using vnavmesh.Build.Custom.Editor;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build.Models;
using vnavmesh.UI.Debug.Collision;
using vnavmesh.UI.Debug.Common;
using Vector2 = System.Numerics.Vector2;
using Vector3 = System.Numerics.Vector3;
using InstanceKind = vnavmesh.Build.Custom.Editor.DraftSceneInstancePatchKind;
using PartKind = vnavmesh.Build.Custom.Editor.DraftScenePartPatchKind;

namespace vnavmesh.UI.Editor;

internal sealed class SceneBrowser
(
    SceneExtractor scene
)
{
    private const int  PAGE_SIZE = 40;
    private const uint HIGHLIGHT = 0xFF58DFFF;
    private const uint PREVIEW   = 0xFFFFE95A;

    private readonly record struct Candidate
    (
        string      Key,
        Mesh        Mesh,
        int         Index,
        BoundingBox Bounds
    );

    private readonly record struct Hit
    (
        Candidate Candidate,
        int       Part,
        int       Triangle,
        float     Distance
    );

    private readonly string[]        keys   = [.. scene.Meshes.Keys.Order(StringComparer.Ordinal)];
    private readonly List<Candidate> nearby = [];
    private          Vector3?        center;
    private          Vector2         range = new(-1);
    private          bool            focusSelection;
    private          string[]?       matches;
    private          string          filter = "";
    private          int             page;
    private          string          key = "";
    private          int             instanceIndex;
    private          int             partIndex;
    private          int             triangleIndex;
    private          int             vertexIndex;

    public bool Pick(Ray ray, DebugGameCollision collision, DebugDrawer drawer, bool clicked)
    {
        var         player   = Service.ObjectTable.LocalPlayer?.Position;
        var         distance = collision.EditorRenderDistance;
        const float MARGIN   = 5;

        if (range                                                                           != distance        ||
            center.HasValue                                                                 != player.HasValue ||
            Vector3.DistanceSquared(center.GetValueOrDefault(), player.GetValueOrDefault()) > MARGIN * MARGIN)
        {
            center = player;
            range  = distance;
            nearby.Clear();
            var extent = new Vector3(range.X, range.Y, range.X) + new Vector3(MARGIN);
            var region = new BoundingBox((center.GetValueOrDefault() - extent).AsPoint(), (center.GetValueOrDefault() + extent).AsPoint());

            foreach (var (meshKey, mesh) in scene.Meshes)
            {
                for (var index = 0; index < mesh.Instances.Count; ++index)
                {
                    var bounds = mesh.Instances[index].WorldBounds;
                    var box    = new BoundingBox(bounds.Min.AsPoint(), bounds.Max.AsPoint());
                    if (!center.HasValue ||
                        region.Intersects(ref box))
                        nearby.Add(new(meshKey, mesh, index, box));
                }
            }
        }

        var nearest = new Hit(default, 0, 0, float.PositiveInfinity);

        foreach (var candidate in nearby)
        {
            var box = candidate.Bounds;
            if (!ray.Intersects(ref box, out float entry) ||
                entry >= nearest.Distance)
                continue;

            var mesh     = candidate.Mesh;
            var instance = mesh.Instances[candidate.Index];
            if (!collision.IsBoundsWithinEditorRenderDistance(instance.WorldBounds.ToGame()))
                continue;

            var transform = instance.WorldTransform;

            for (var partNumber = 0; partNumber < mesh.Parts.Count; ++partNumber)
            {
                var part = mesh.Parts[partNumber];

                if (mesh.Parts.Count > 1)
                {
                    var local   = CustomizationDraftApplier.TransformBounds(part.LocalBounds, transform);
                    var partBox = new BoundingBox(local.Min.AsPoint(), local.Max.AsPoint());
                    if (!ray.Intersects(ref partBox, out float partEntry) ||
                        partEntry >= nearest.Distance)
                        continue;
                }

                var vertices  = part.VertexSpan;
                var triangles = part.PrimitiveSpan;

                for (var number = 0; number < triangles.Length; ++number)
                {
                    var primitive = triangles[number];
                    var first     = transform.TransformCoordinate(vertices[primitive.V1]).AsPoint();
                    var second    = transform.TransformCoordinate(vertices[primitive.V2]).AsPoint();
                    var third     = transform.TransformCoordinate(vertices[primitive.V3]).AsPoint();
                    if (!ray.Intersects(ref first, ref second, ref third, out float hit) ||
                        hit >= nearest.Distance)
                        continue;

                    nearest = new(candidate, partNumber, number, hit);
                }
            }
        }

        if (!float.IsFinite(nearest.Distance))
            return false;

        var target   = nearest.Candidate;
        var collider = target.Mesh.Instances[target.Index];
        var surface  = target.Mesh.Parts[nearest.Part];
        var triangle = surface.Primitives[nearest.Triangle];
        var position = ray.Position + (ray.Direction * nearest.Distance);
        var point    = new Vector3(position.X, position.Y, position.Z);
        collision.VisualizeInstance(target.Mesh, collider, new(0.12f, 0.9f, 1, 0.4f));
        drawer.DrawWorldAABB(collider.WorldBounds.ToGame(), PREVIEW, 2);
        drawer.DrawWorldTriangle
        (
            collider.WorldTransform.TransformCoordinate(surface.Vertices[triangle.V1]),
            collider.WorldTransform.TransformCoordinate(surface.Vertices[triangle.V2]),
            collider.WorldTransform.TransformCoordinate(surface.Vertices[triangle.V3]),
            PREVIEW,
            3
        );
        drawer.DrawWorldPointFilled(point, 5, PREVIEW);
        drawer.DrawWorldText(point, $"{Path.GetFileName(target.Key)} · 实例 {target.Index} · 三角形 {nearest.Triangle}", PREVIEW);
        if (!clicked)
            return true;

        key            = target.Key;
        instanceIndex  = target.Index;
        partIndex      = nearest.Part;
        triangleIndex  = nearest.Triangle;
        vertexIndex    = triangle.V1;
        focusSelection = true;
        filter         = "";
        matches        = keys;
        page           = Array.IndexOf(keys, key) / PAGE_SIZE;
        return true;
    }

    public void DrawList(DebugGameCollision collision)
    {
        ImGui.TextDisabled($"场景网格 · {keys.Length}");
        ImGui.SetNextItemWidth(-1);

        if (ImGui.InputText("##mesh-filter", ref filter))
        {
            page    = 0;
            matches = [.. keys.Where(candidate => candidate.Contains(filter, StringComparison.OrdinalIgnoreCase))];
        }

        matches ??= keys;
        if (ImGui.SmallButton("上一页"))
            page = Math.Max(0, page - 1);
        ImGui.SameLine();
        var last = Math.Max(0, (matches.Length - 1) / PAGE_SIZE);
        ImGui.TextUnformatted($"{page + 1} / {last + 1}");
        ImGui.SameLine();
        if (ImGui.SmallButton("下一页"))
            page = Math.Min(last, page + 1);

        ImGui.Separator();

        for (var index = page * PAGE_SIZE; index < Math.Min(matches.Length, (page + 1) * PAGE_SIZE); ++index)
        {
            var candidate = matches[index];
            var mesh      = scene.Meshes[candidate];

            if (ImGui.Selectable($"{mesh.Instances.Count}  {Path.GetFileName(candidate)}##{index}", key == candidate))
            {
                key           = candidate;
                instanceIndex = 0;
                partIndex     = 0;
                vertexIndex   = 0;
                triangleIndex = 0;
            }

            if (focusSelection &&
                key == candidate)
            {
                ImGui.SetScrollHereY();
                focusSelection = false;
            }

            if (ImGui.IsItemHovered())
            {
                ImGui.SetTooltip(candidate);
                foreach (var instance in mesh.Instances)
                    collision.VisualizeInstance(mesh, instance, new(0.12f, 0.9f, 1, 0.4f));
            }
        }
    }

    public bool DrawDetails(DraftDocument document, DebugDrawer drawer, DebugGameCollision collision)
    {
        if (!scene.Meshes.TryGetValue(key, out var mesh))
        {
            ImGui.TextWrapped("从列表选择网格，或在世界中拾取三角形。拾取结果会同时定位实例、部件和顶点。");
            return false;
        }

        ImGui.TextWrapped(key);
        ImGui.TextDisabled($"{mesh.MeshType} · {mesh.Instances.Count} 个实例 · {mesh.Parts.Count} 个部件");
        if (ImGui.Button("复制网格键"))
            ImGui.SetClipboardText(key);
        ImGui.SameLine();

        if (ImGui.Button("移除网格"))
        {
            document.Add
            (
                new DraftSceneMeshRemoval
                {
                    MeshKey = key
                },
                removal => removal.MeshKey == key
            );
            return true;
        }

        MeshInstance? instance = null;

        if (mesh.Instances.Count > 0)
        {
            ImGui.Separator();
            ImGui.InputInt("实例", ref instanceIndex);
            instanceIndex = Math.Clamp(instanceIndex, 0, mesh.Instances.Count - 1);
            instance      = mesh.Instances[instanceIndex];
            collision.VisualizeInstance(mesh, instance, new(1, 0.75f, 0.2f, 0.35f));
            drawer.DrawWorldAABB(instance.WorldBounds.ToGame(), HIGHLIGHT, 2);
            ImGui.TextWrapped($"ID {instance.ID:X} · 材质 {instance.Material:X} · 掩码 {instance.MaterialMask:X}");
            ImGui.TextWrapped($"位置 {instance.WorldTransform.Row3:F2}\n设置 {instance.ForceSetPrimFlags} · 清除 {instance.ForceClearPrimFlags}");
        }

        foreach (var kind in Enum.GetValues<InstanceKind>())
        {
            if (instance == null &&
                kind     != InstanceKind.Insert)
                continue;

            if (!ImGui.SmallButton(DraftInspector.Label(kind)))
            {
                if (ImGui.GetContentRegionAvail().X > 370)
                    ImGui.SameLine();
                continue;
            }

            var transform = instance == null ?
                                DraftMatrix4x3.Identity :
                                DraftMatrix4x3.FromRuntime(instance.WorldTransform);
            if (instance == null)
                transform.Translation = Service.ObjectTable.LocalPlayer?.Position ?? default;
            else if (kind == InstanceKind.Insert)
                transform.Row3.X += 1;

            document.Add
            (
                new DraftSceneInstancePatch
                {
                    Kind    = kind,
                    MeshKey = key,
                    InstanceIndex = kind == InstanceKind.Insert ?
                                        -1 :
                                        instanceIndex,
                    InstanceId = kind == InstanceKind.Insert ?
                                     0 :
                                     instance!.ID,
                    WorldTransform      = transform,
                    Offset              = Vector3.UnitX,
                    Material            = instance?.Material            ?? 0,
                    ForceSetPrimFlags   = instance?.ForceSetPrimFlags   ?? 0,
                    ForceClearPrimFlags = instance?.ForceClearPrimFlags ?? 0
                },
                patch => kind          != InstanceKind.Insert &&
                         patch.Kind    == kind                &&
                         patch.MeshKey == key                 &&
                         (kind                                                        == InstanceKind.ClearInstances ||
                          CustomizationDraftApplier.ResolveInstanceIndex(mesh, patch) == instanceIndex)
            );
            return true;
        }

        ImGui.NewLine();
        if (mesh.Parts.Count == 0)
            return false;

        ImGui.Separator();

        if (ImGui.InputInt("部件", ref partIndex))
        {
            partIndex     = Math.Clamp(partIndex, 0, mesh.Parts.Count - 1);
            triangleIndex = 0;
            vertexIndex   = 0;
        }

        var part = mesh.Parts[partIndex];
        ImGui.TextDisabled($"{part.Vertices.Count} 个顶点 · {part.Primitives.Count} 个三角形 · 索引从0开始");

        if (part.Primitives.Count > 0)
        {
            ImGui.InputInt("三角形", ref triangleIndex);
            triangleIndex = Math.Clamp(triangleIndex, 0, part.Primitives.Count - 1);
            var triangle = part.Primitives[triangleIndex];
            ImGui.TextWrapped($"材质 {triangle.Material:X} · 标记 {triangle.Flags} · 实际 {instance?.GetPrimitiveFlags(triangle)}");

            if (instance != null)
            {
                var transform = instance.WorldTransform;
                drawer.DrawWorldTriangle
                (
                    transform.TransformCoordinate(part.Vertices[triangle.V1]),
                    transform.TransformCoordinate(part.Vertices[triangle.V2]),
                    transform.TransformCoordinate(part.Vertices[triangle.V3]),
                    HIGHLIGHT,
                    3
                );
            }

            foreach (var kind in new[] { PartKind.PrimitiveFlags, PartKind.PrimitiveEdit })
            {
                if (!ImGui.Button(DraftInspector.Label(kind)))
                    continue;

                document.Add
                (
                    new DraftScenePartPatch
                    {
                        MeshKey        = key,
                        PartIndex      = partIndex,
                        Kind           = kind,
                        PrimitiveIndex = triangleIndex,
                        V1             = triangle.V1,
                        V2             = triangle.V2,
                        V3             = triangle.V3,
                        Flags          = triangle.Flags,
                        Material       = triangle.Material
                    },
                    patch => patch.MeshKey        == key       &&
                             patch.Kind           == kind      &&
                             patch.PartIndex      == partIndex &&
                             patch.PrimitiveIndex == triangleIndex
                );
                return true;
            }

            foreach (var vertex in new[] { triangle.V1, triangle.V2, triangle.V3 })
            {
                if (ImGui.SmallButton($"顶点 {vertex}"))
                    vertexIndex = vertex;
                ImGui.SameLine();
            }

            ImGui.NewLine();
        }

        if (part.Vertices.Count == 0)
            return false;

        ImGui.InputInt("顶点", ref vertexIndex);
        vertexIndex = Math.Clamp(vertexIndex, 0, part.Vertices.Count - 1);
        var position = part.Vertices[vertexIndex];
        ImGui.TextWrapped($"局部坐标 {position:F3}");

        if (instance != null)
        {
            var point = instance.WorldTransform.TransformCoordinate(position);
            ImGui.TextWrapped($"世界坐标 {point:F3}");
            drawer.DrawWorldPointFilled(point, 6, HIGHLIGHT);
        }

        if (!ImGui.Button("移动顶点"))
            return false;

        document.Add
        (
            new DraftScenePartPatch
            {
                MeshKey     = key,
                PartIndex   = partIndex,
                Kind        = PartKind.Vertex,
                VertexIndex = vertexIndex,
                Position    = position
            },
            patch => patch.MeshKey     == key             &&
                     patch.Kind        == PartKind.Vertex &&
                     patch.PartIndex   == partIndex       &&
                     patch.VertexIndex == vertexIndex
        );
        return true;
    }
}
