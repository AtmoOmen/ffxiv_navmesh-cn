using System.Numerics;
using System.Runtime.InteropServices;
using Dalamud.Interface.Utility;
using FFXIVClientStructs.FFXIV.Client.System.Framework;
using FFXIVClientStructs.FFXIV.Common.Component.BGCollision;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build.Models;
using SceneMesh = vnavmesh.Core.Build.Models.Mesh;

namespace vnavmesh.UI.Debug.Collision;

public unsafe partial class DebugGameCollision
{
    internal Vector2 EditorRenderDistance => new(_renderHorizontalDistance, _renderVerticalDistance);

    internal bool TryPreviewSurface(Vector3 direction, uint color, out Vector3 point)
    {
        point = default;
        var module = Framework.Instance()->BGCollisionModule;
        if (module               == null ||
            module->SceneManager == null)
            return false;

        var origin = new Vector4(_dd.Origin, 1);
        var filter = new RaycastMaterialFilter
        {
            Mask  = _materialMask.Raw,
            Value = _materialId.Raw
        };
        var distance = 100000f;
        var parameters = new RaycastParams
        {
            Origin         = &origin,
            Direction      = &direction,
            MaxDistance    = &distance,
            MaterialFilter = &filter
        };
        var best    = new RaycastHit();
        var nearest = float.PositiveInfinity;

        foreach (var scene in module->SceneManager->Scenes)
        {
            var candidate = new RaycastHit();
            if (!scene->Raycast(&candidate, _shownLayers.Raw, &parameters) ||
                candidate.Distance >= nearest)
                continue;

            best    = candidate;
            nearest = candidate.Distance;
        }

        if (!float.IsFinite(nearest))
            return false;

        point = best.Point;
        VisualizeCollider(best.Object, default, default, false);
        if (best.V1 != best.V2 &&
            best.V2 != best.V3 &&
            best.V3 != best.V1)
            _dd.DrawWorldTriangle(best.V1, best.V2, best.V3, color, 3);

        return true;
    }

    internal static bool TryGetViewportCursorPosition
    (
        out Vector2 screenPos
    )
    {
        if (!GetCursorPos(out var cursor))
        {
            screenPos = default;
            return false;
        }

        screenPos = new Vector2(cursor.X, cursor.Y) - ImGuiHelpers.MainViewport.Pos;
        var windowSize = ImGuiHelpers.MainViewport.Size;
        return screenPos.X >= 0           &&
               screenPos.X < windowSize.X &&
               screenPos.Y >= 0           &&
               screenPos.Y < windowSize.Y;
    }

    internal void VisualizeInstance(SceneMesh mesh, MeshInstance instance, Vector4 color)
    {
        if (!IsBoundsWithinEditorRenderDistance(instance.WorldBounds.ToGame()))
            return;

        var renderer = GetDynamicMeshes();
        var world    = instance.WorldTransform.ToGame();
        var player   = Service.ObjectTable.LocalPlayer?.Position;

        foreach (var part in mesh.PartSpan)
        {
            if (part.Primitives.Count == 0 ||
                (player.HasValue &&
                 !IsLocalBoundsWithinRenderDistance
                     (ref world, part.LocalBounds.Min, part.LocalBounds.Max, player.Value, _renderHorizontalDistance, _renderVerticalDistance)))
                continue;

            if (!CanAddDynamicMesh(renderer, part.Vertices.Count, part.Primitives.Count, 1))
                break;

            var firstVertex    = renderer.NumVertices;
            var firstPrimitive = renderer.NumPrimitives;
            var firstInstance  = renderer.NumInstances;
            foreach (var vertex in part.VertexSpan)
                renderer.AddVertex(vertex);
            foreach (var primitive in part.PrimitiveSpan)
                renderer.AddTriangle(primitive.V1, primitive.V3, primitive.V2);

            renderer.AddInstance(new(world, color));
            renderer.AddMesh(firstVertex, firstPrimitive, part.Primitives.Count, firstInstance, 1);
        }
    }

    [LibraryImport("user32.dll")]
    [return: MarshalAs(UnmanagedType.Bool)]
    private static partial bool GetCursorPos
    (
        out CursorPoint point
    );

    private struct CursorPoint
    {
        public int X;
        public int Y;
    }
}
