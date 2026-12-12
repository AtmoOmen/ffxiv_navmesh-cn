using System.Numerics;
using System.Runtime.InteropServices;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using vnavmesh.Build.Custom.Editor;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build.Enums;
using vnavmesh.Core.Build.Models;
using vnavmesh.Core.Geometry;
using vnavmesh.UI.Debug.Collision;
using vnavmesh.UI.Debug.Common;
using Ray = SharpDX.Ray;
using BoundingBox = SharpDX.BoundingBox;
using Shape = vnavmesh.Build.Custom.Editor.DraftSceneColliderInsertionKind;
using InstanceKind = vnavmesh.Build.Custom.Editor.DraftSceneInstancePatchKind;

namespace vnavmesh.UI.Editor;

internal sealed partial class WorldEditor
(
    DebugDrawer        drawer,
    DebugGameCollision collision
)
{
    private const uint ACTIVE  = 0xFF55DEFF;
    private const uint PREVIEW = 0xFFFFE95A;

    private sealed record Drag
    (
        Vector3         Start,
        Vector3         Normal,
        Action<Vector3> Move
    );

    private readonly SceneExtractor   shapes = new(new());
    private          Action<Vector3>? pick;
    private          object?          tool;
    private          Vector3?         start;
    private          Drag?            drag;
    private          bool             selecting;
    private          bool             selectingScene;
    private          bool             leftDown;
    private          bool             showAll = true;
    private          string           prompt  = "";

    public bool Busy => tool != null   ||
                        selecting      ||
                        selectingScene ||
                        pick != null;

    public bool    Dragging     => drag != null;
    public object? HoveredDraft { private get; set; }

    [LibraryImport("user32.dll")]
    private static partial short GetAsyncKeyState(int virtualKey);

    [LibraryImport("user32.dll")]
    private static partial nint GetForegroundWindow();

    public void Cancel()
    {
        tool           = null;
        pick           = null;
        drag           = null;
        start          = null;
        selecting      = false;
        selectingScene = false;
        prompt         = "";
    }

    public void Pick(string title, Action<Vector3> apply)
    {
        Cancel();
        prompt = $"拾取{title}";
        pick   = apply;
    }

    public void SelectScene()
    {
        Cancel();
        selectingScene = true;
        prompt         = "悬停预览碰撞体，单击选中实例和三角形";
    }

    public void DrawTools(bool scene)
    {
        if (Busy)
        {
            if (ImGui.Button("取消 (Esc)"))
                Cancel();
            ImGui.SameLine();
            ImGui.TextWrapped(prompt);
            return;
        }

        if (!scene)
        {
            if (ImGui.Button("拾取草稿对象"))
            {
                selecting = true;
                prompt    = "单击草稿中的碰撞体、实例或连接线";
            }

            ImGui.SameLine();
            if (ImGui.Button("两点放置"))
                ImGui.OpenPopup("placement");

            if (ImGui.BeginPopup("placement"))
            {
                foreach (var kind in Enum.GetValues<Shape>())
                    if (ImGui.Selectable(DraftInspector.Label(kind)))
                        tool = kind;
                ImGui.Separator();
                foreach (var kind in Enum.GetValues<DraftMeshLinkKind>())
                    if (ImGui.Selectable(DraftInspector.Label(kind)))
                        tool = kind;
                if (ImGui.Selectable("离网连接"))
                    tool = "离网连接";

                if (tool != null)
                    prompt = $"{DraftInspector.Label(tool)} · 单击起点";
                ImGui.EndPopup();
            }
        }

        var remaining = ImGui.GetCursorScreenPos().X + ImGui.GetContentRegionAvail().X - ImGui.GetItemRectMax().X;
        if (remaining > ImGui.CalcTextSize("显示全部草稿").X + (ImGui.GetFrameHeight() * 2))
            ImGui.SameLine();
        ImGui.Checkbox("显示全部草稿", ref showAll);
    }

    public void Draw(DraftDocument document, SceneBrowser? browser, SceneExtractor? scene, bool editing)
    {
        var down = GetAsyncKeyState(0x01) < 0;
        var pressed = down &&
                      !leftDown;
        leftDown = down;
        var window = Service.PluginInterface.UiBuilder.WindowHandlePtr;
        var focused = window                != 0 &&
                      GetForegroundWindow() == window;

        if (!down ||
            !focused)
            drag = null;

        if (focused &&
            GetAsyncKeyState(0x1B) < 0)
            Cancel();

        var inViewport = DebugGameCollision.TryGetViewportCursorPosition(out var viewport);
        var mouse      = viewport + ImGuiHelpers.MainViewport.Pos;
        var size       = drawer.ViewportSize;
        if (size.X <= 0 ||
            size.Y <= 0 ||
            !Matrix4x4.Invert(drawer.ViewProj, out var inverse))
            return;

        var clip      = new Vector3((2 * viewport.X / size.X) - 1, 1 - (2 * viewport.Y / size.Y), 1);
        var projected = Vector4.Transform(clip, inverse);
        if (MathF.Abs(projected.W) < 0.00001f)
            return;

        var direction = Vector3.Normalize((new Vector3(projected.X, projected.Y, projected.Z) / projected.W) - drawer.Origin);
        var ray       = new Ray(drawer.Origin.AsPoint(), direction.AsPoint());
        var allowed = focused                                             &&
                      inViewport                                          &&
                      !ImGui.GetIO().WantCaptureMouse                     &&
                      !ImGui.IsWindowHovered(ImGuiHoveredFlags.AnyWindow) &&
                      !ImGui.IsAnyItemActive();
        var clicked = allowed &&
                      pressed;
        var canDrag = editing &&
                      !Busy;

        if (selectingScene &&
            allowed        &&
            browser != null)
        {
            var hit = browser.Pick(ray, collision, drawer, clicked);

            if (clicked)
            {
                if (hit)
                    Cancel();
                else
                    prompt = "未命中，请在碰撞渲染距离内重新选择";
            }
        }

        if (drag != null &&
            allowed)
        {
            var denominator = Vector3.Dot(direction, drag.Normal);

            if (MathF.Abs(denominator) > 0.001f)
            {
                var distance = Vector3.Dot(drag.Start - drawer.Origin, drag.Normal) / denominator;

                if (distance > 0)
                {
                    document.Edit(drag);
                    drag.Move(drawer.Origin + (direction * distance));
                }
            }
        }

        if (start.HasValue)
            drawer.DrawWorldPointFilled(start.Value, 6, ACTIVE);

        var picking = allowed &&
                      (pick != null ||
                       tool != null);

        if (picking)
        {
            if (!collision.TryPreviewSurface(direction, PREVIEW, out var point))
            {
                if (clicked)
                    prompt = "未命中游戏碰撞，请重新选点或检查碰撞图层和材质过滤";
            }
            else
            {
                drawer.DrawWorldPointFilled(point, 5, PREVIEW);
                drawer.DrawWorldText(point, $"{point:F2}", PREVIEW);

                if (pick != null)
                {
                    if (clicked)
                    {
                        pick(point);
                        Cancel();
                    }
                }
                else if (start is { } first)
                {
                    if (tool is Shape shape)
                    {
                        var item = CreateShape(shape, first, point);
                        DrawShape(item, PREVIEW, null);
                        if (clicked)
                            document.Add(item);
                    }
                    else
                    {
                        drawer.DrawWorldLine(first, point, PREVIEW, 2);

                        if (clicked)
                        {
                            if (tool is DraftMeshLinkKind kind)
                                document.Add
                                (
                                    new DraftMeshLinkPatch
                                    {
                                        Kind  = kind,
                                        Start = first,
                                        End   = point
                                    }
                                );
                            else
                                document.Add
                                (
                                    new DraftOffMeshConnectionPatch
                                    {
                                        Start = first,
                                        End   = point
                                    }
                                );
                        }
                    }

                    if (clicked)
                        Cancel();
                }
                else if (clicked)
                {
                    start  = point;
                    prompt = $"{DraftInspector.Label(tool!)} · 单击终点";
                }
            }
        }

        var testing = selecting &&
                      allowed;
        var                    nearest         = float.PositiveInfinity;
        DraftDocument.Section? selectedSection = null;
        var                    selectedIndex   = -1;
        var                    current         = document.Selected;
        var                    hoveredBounds   = default(AABB);

        foreach (var section in DraftDocument.Sections)
        {
            var items = section.Items(document.Draft);

            for (var index = 0; index < items.Count; ++index)
            {
                var item     = items[index]!;
                var selected = item == current;
                var preview  = item == HoveredDraft;
                if (!selected &&
                    !preview  &&
                    (!showAll ||
                     !DraftDocument.Enabled(item)))
                    continue;

                var color = item switch
                {
                    _ when preview              => PREVIEW,
                    _ when selected             => ACTIVE,
                    DraftOffMeshConnectionPatch => 0xFFFFAB80u,
                    _                           => 0xFF72DCA2u
                };
                var distance = float.PositiveInfinity;

                switch (item)
                {
                    case DraftSceneColliderInsertion shape:
                        distance = DrawShape
                        (
                            shape,
                            color,
                            testing ?
                                ray :
                                null
                        );
                        break;
                    case DraftMeshLinkPatch link:
                        distance = Segment(link.Start, link.End, link.Bidirectional, color, false);
                        break;
                    case DraftOffMeshConnectionPatch link:
                        distance = Segment(link.Start, link.End, link.Bidirectional, color, true);
                        break;
                    case DraftSceneInstancePatch patch when scene != null &&
                                                            scene.Meshes.TryGetValue(patch.MeshKey, out var mesh):
                        var count = patch.Kind == InstanceKind.Insert ?
                                        Math.Clamp(patch.Count, 1, 1024) :
                                        1;
                        var transform = patch.WorldTransform.ToRuntime();

                        if (patch.Kind is not (InstanceKind.Insert or InstanceKind.Transform))
                        {
                            var target = CustomizationDraftApplier.ResolveInstanceIndex(mesh, patch);
                            if ((uint)target >= mesh.Instances.Count)
                                continue;
                            transform = mesh.Instances[target].WorldTransform;
                        }

                        for (var number = 0; number < count; ++number)
                        {
                            var bounds = CustomizationDraftApplier.TransformBounds(mesh.LocalBounds, transform);
                            transform.Row3 += patch.Offset;
                            if (!collision.IsBoundsWithinEditorRenderDistance(bounds.ToGame()))
                                continue;

                            drawer.DrawWorldAABB(bounds.ToGame(), color, 2);
                            var box = new BoundingBox(bounds.Min.AsPoint(), bounds.Max.AsPoint());

                            if (testing                                  &&
                                ray.Intersects(ref box, out float entry) &&
                                entry < distance                         &&
                                entry < nearest)
                            {
                                distance      = entry;
                                hoveredBounds = bounds;
                            }
                        }

                        break;
                    case DraftScenePartPatch patch when (selected ||
                                                         preview)                                             &&
                                                        scene != null                                         &&
                                                        scene.Meshes.TryGetValue(patch.MeshKey, out var mesh) &&
                                                        (uint)patch.PartIndex < mesh.Parts.Count:
                        HighlightPart(mesh, patch, color);
                        break;
                    case DraftSceneMeshRemoval removal when (selected ||
                                                             preview)     &&
                                                            scene != null &&
                                                            scene.Meshes.TryGetValue(removal.MeshKey, out var mesh):
                        foreach (var instance in mesh.Instances)
                            collision.VisualizeInstance(mesh, instance, new(1, 0.3f, 0.2f, 0.45f));
                        break;
                }

                if (distance >= nearest)
                    continue;

                nearest         = distance;
                selectedSection = section;
                selectedIndex   = index;
            }
        }

        if (testing)
        {
            if (selectedSection == null)
            {
                if (clicked)
                    prompt = "未命中，请重新选择可见的草稿对象";
                return;
            }

            var hovered  = selectedSection.Items(document.Draft)[selectedIndex];
            var position = drawer.Origin + (direction * nearest);

            switch (hovered)
            {
                case DraftSceneColliderInsertion shape:
                    DrawShape(shape, PREVIEW, null);
                    break;
                case DraftMeshLinkPatch link:
                    drawer.DrawWorldLine(link.Start, link.End, PREVIEW, 4);
                    break;
                case DraftOffMeshConnectionPatch link:
                    drawer.DrawWorldLine(link.Start, link.End, PREVIEW, 4);
                    break;
                case DraftSceneInstancePatch:
                    drawer.DrawWorldAABB(hoveredBounds.ToGame(), PREVIEW, 3);
                    break;
            }

            drawer.DrawWorldPointFilled(position, 5, PREVIEW);
            drawer.DrawWorldText(position, $"{selectedSection.Title}  /  #{selectedIndex + 1}", PREVIEW);

            if (clicked)
            {
                document.Select(selectedSection, selectedIndex);
                Cancel();
            }

            return;
        }

        if (!canDrag)
            return;

        switch (current)
        {
            case DraftMeshLinkPatch link:
                Handle(link.Start, point => link.Start = point);
                Handle(link.End,   point => link.End   = point);
                break;
            case DraftOffMeshConnectionPatch link:
                Handle(link.Start, point => link.Start = point);
                Handle(link.End,   point => link.End   = point);
                break;
            case DraftSceneColliderInsertion { Kind: Shape.OrientedCylinder } cylinder:
                Handle(cylinder.Start, point => cylinder.Start = point);
                Handle(cylinder.End,   point => cylinder.End   = point);
                break;
            case DraftSceneColliderInsertion shape:
                var half = (shape.Max - shape.Min) * 0.5f;
                Handle
                (
                    (shape.Max + shape.Min) * 0.5f,
                    point =>
                    {
                        shape.Min = point - half;
                        shape.Max = point + half;
                    }
                );
                break;
            case DraftSceneInstancePatch { Kind: InstanceKind.Insert or InstanceKind.Transform } patch:
                Handle(patch.WorldTransform.Row3, point => patch.WorldTransform.Row3 = point);
                break;
        }

        return;

        void Handle(Vector3 point, Action<Vector3> move)
        {
            drawer.DrawWorldPointFilled(point, 5, ACTIVE);
            if (!allowed                                        ||
                !drawer.TryWorldToScreen(point, out var screen) ||
                Vector2.DistanceSquared(mouse, screen) > 100)
                return;

            drawer.DrawWorldText(point, "拖动调整位置", ACTIVE);
            if (clicked)
                drag = new(point, direction, move);
        }

        float Segment(Vector3 from, Vector3 to, bool both, uint color, bool offMesh)
        {
            if (!collision.IsSegmentWithinEditorRenderDistance(from, to))
                return float.PositiveInfinity;

            drawer.DrawWorldLine(from, to, color, 2);
            if (from == to)
                return float.PositiveInfinity;

            if (offMesh)
                drawer.DrawWorldArc(from, to, 0.15f, 0, 0, color);
            drawer.DrawWorldArrowPoint(to, from, 10, color, 2);
            if (both)
                drawer.DrawWorldArrowPoint(from, to, 10, color, 2);
            if (!testing                                      ||
                !drawer.TryWorldToScreen(from, out var first) ||
                !drawer.TryWorldToScreen(to,   out var last))
                return float.PositiveInfinity;

            var delta = last - first;
            var ratio = Math.Clamp(Vector2.Dot(mouse - first, delta) / Math.Max(delta.LengthSquared(), 0.001f), 0, 1);
            return Vector2.DistanceSquared(mouse, first + (delta * ratio)) <= 64 ?
                       Vector3.Distance(drawer.Origin, Vector3.Lerp(from, to, ratio)) :
                       float.PositiveInfinity;
        }
    }

    private void HighlightPart(Mesh mesh, DraftScenePartPatch patch, uint color)
    {
        var part = mesh.Parts[patch.PartIndex];

        foreach (var instance in mesh.Instances)
        {
            if (!collision.IsBoundsWithinEditorRenderDistance(instance.WorldBounds.ToGame()))
                continue;

            var transform = instance.WorldTransform;

            if (patch.Kind == DraftScenePartPatchKind.Vertex)
            {
                drawer.DrawWorldPointFilled(transform.TransformCoordinate(patch.Position), 6, color);
                continue;
            }

            if ((uint)patch.PrimitiveIndex >= part.Primitives.Count)
                continue;

            var triangle = patch.Kind == DraftScenePartPatchKind.PrimitiveEdit ?
                               new Primitive(patch.V1, patch.V2, patch.V3, patch.Flags) :
                               part.Primitives[patch.PrimitiveIndex];
            if ((uint)triangle.V1 < part.Vertices.Count &&
                (uint)triangle.V2 < part.Vertices.Count &&
                (uint)triangle.V3 < part.Vertices.Count)
                drawer.DrawWorldTriangle
                (
                    transform.TransformCoordinate(part.Vertices[triangle.V1]),
                    transform.TransformCoordinate(part.Vertices[triangle.V2]),
                    transform.TransformCoordinate(part.Vertices[triangle.V3]),
                    color,
                    3
                );
        }
    }

    private float DrawShape(DraftSceneColliderInsertion item, uint color, Ray? ray)
    {
        if (item.Kind is Shape.RemoveInstances or Shape.SetInstanceFlags)
        {
            var bounds = new AABB(Vector3.Min(item.Min, item.Max), Vector3.Max(item.Min, item.Max));
            if (!collision.IsBoundsWithinEditorRenderDistance(bounds.ToGame()))
                return float.PositiveInfinity;

            drawer.DrawWorldAABB(bounds.ToGame(), color, 2);
            var box = new BoundingBox(bounds.Min.AsPoint(), bounds.Max.AsPoint());
            if (ray.HasValue &&
                ray.Value.Intersects(ref box, out float hit))
                return hit;

            return float.PositiveInfinity;
        }

        CustomizationDraftApplier.ApplyCollider(shapes, item);
        var nearest = float.PositiveInfinity;

        foreach (var mesh in shapes.Meshes.Values)
        {
            if (mesh.Instances.Count == 0)
                continue;

            var instance = mesh.Instances[0];
            mesh.Instances.Clear();
            if (!collision.IsBoundsWithinEditorRenderDistance(instance.WorldBounds.ToGame()))
                continue;

            var transform = instance.WorldTransform;

            foreach (var part in mesh.Parts)
            {
                foreach (var primitive in part.PrimitiveSpan)
                {
                    var first  = transform.TransformCoordinate(part.Vertices[primitive.V1]);
                    var second = transform.TransformCoordinate(part.Vertices[primitive.V2]);
                    var third  = transform.TransformCoordinate(part.Vertices[primitive.V3]);
                    drawer.DrawWorldTriangle(first, second, third, color);
                    if (!ray.HasValue)
                        continue;

                    var pointA = first.AsPoint();
                    var pointB = second.AsPoint();
                    var pointC = third.AsPoint();
                    if (ray.Value.Intersects(ref pointA, ref pointB, ref pointC, out float distance))
                        nearest = Math.Min(nearest, distance);
                }
            }
        }

        return nearest;
    }

    public static DraftSceneColliderInsertion CreateShape(Shape shape, Vector3 first, Vector3 last)
    {
        if (shape   == Shape.Ramp &&
            first.Y > last.Y)
            (first, last) = (last, first);

        var center   = (first + last) * 0.5f;
        var delta    = last - first;
        var half     = Vector3.Max(Vector3.Abs(delta)                  * 0.5f, new(0.05f));
        var length   = Math.Max(new Vector2(delta.X, delta.Z).Length() * 0.5f, 0.05f);
        var rotation = 0f;
        if (half.Y < 0.1f)
            half.Y = 1;

        switch (shape)
        {
            case Shape.Wall:
            case Shape.OrientedBox:
            case Shape.Ramp:
                half.X = length;
                half.Z = shape switch
                {
                    Shape.Wall => 0.005f,
                    Shape.Ramp => 0.75f,
                    _          => 0.5f
                };

                if (shape == Shape.Ramp)
                {
                    half.Y   = Math.Max(0.05f, delta.Y * 0.5f);
                    center.Y = first.Y + half.Y;
                }

                rotation = float.RadiansToDegrees(MathF.Atan2(-delta.Z, delta.X));
                break;
            case Shape.Sphere:
                center = first;
                half   = new(Math.Max(delta.Length(), 0.05f));
                break;
            case Shape.WalkableFloor:
                half.Y = 0.005f;
                break;
        }

        var walkable = shape is Shape.Ramp or Shape.WalkableFloor;
        return new()
        {
            Kind            = shape,
            Min             = center - half,
            Max             = center + half,
            Start           = first,
            End             = last,
            RotationDegrees = rotation,
            ForceSetPrimFlags = walkable ?
                                    PrimitiveFlags.ForceWalkable :
                                    PrimitiveFlags.ForceUnwalkable,
            ForceClearPrimFlags = walkable ?
                                      PrimitiveFlags.ForceUnwalkable :
                                      PrimitiveFlags.None
        };
    }
}
