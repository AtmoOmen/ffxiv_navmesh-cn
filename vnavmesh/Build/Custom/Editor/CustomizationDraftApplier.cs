using System.Numerics;
using DotRecast.Detour;
using vnavmesh.Build.Custom.Extensions;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build.Models;
using vnavmesh.Core.Geometry;
using Shape = vnavmesh.Build.Custom.Editor.DraftSceneColliderInsertionKind;

namespace vnavmesh.Build.Custom.Editor;

internal static class CustomizationDraftApplier
{
    public static void ApplyScene(SceneExtractor scene, CustomizationDraft draft)
    {
        foreach (var removal in draft.MeshRemovals)
            if (removal.Enabled)
                scene.Meshes.Remove(removal.MeshKey);

        foreach (var group in draft.PartPatches.Where(patch => patch.Enabled).GroupBy(patch => patch.MeshKey))
        {
            if (!scene.Meshes.TryGetValue(group.Key, out var mesh))
                throw new InvalidDataException($"部件补丁找不到网格 {group.Key}");

            var moved = false;
            mesh.Parts = [.. mesh.Parts];

            foreach (var edits in group.GroupBy(patch => patch.PartIndex))
            {
                if ((uint)edits.Key >= mesh.Parts.Count)
                    throw new InvalidDataException($"{group.Key} 没有部件 {edits.Key}");

                var original = mesh.Parts[edits.Key];
                var part = new MeshPart
                {
                    LocalBounds = original.LocalBounds,
                    Vertices    = [.. original.Vertices],
                    Primitives  = [.. original.Primitives]
                };
                mesh.Parts[edits.Key] = part;
                var dirty = false;

                foreach (var patch in edits)
                {
                    if (patch.Kind == DraftScenePartPatchKind.Vertex)
                    {
                        if ((uint)patch.VertexIndex >= part.Vertices.Count)
                            throw new InvalidDataException($"{group.Key} 部件 {edits.Key} 的顶点 {patch.VertexIndex} 越界");

                        part.Vertices[patch.VertexIndex] = patch.Position;
                        dirty                            = true;
                        continue;
                    }

                    if ((uint)patch.PrimitiveIndex >= part.Primitives.Count)
                        throw new InvalidDataException($"{group.Key} 部件 {edits.Key} 的三角形 {patch.PrimitiveIndex} 越界");

                    ref var primitive = ref part.PrimitiveSpan[patch.PrimitiveIndex];

                    if (patch.Kind == DraftScenePartPatchKind.PrimitiveFlags)
                    {
                        primitive.Flags = patch.Flags;
                        continue;
                    }

                    if ((uint)patch.V1 >= part.Vertices.Count ||
                        (uint)patch.V2 >= part.Vertices.Count ||
                        (uint)patch.V3 >= part.Vertices.Count)
                        throw new InvalidDataException($"{group.Key} 三角形 {patch.PrimitiveIndex} 引用了不存在的顶点");

                    primitive = new(patch.V1, patch.V2, patch.V3, patch.Flags, patch.Material);
                }

                if (!dirty)
                    continue;

                moved            = true;
                part.LocalBounds = AABB.Empty;

                foreach (var vertex in part.VertexSpan)
                {
                    part.LocalBounds.Min = Vector3.Min(part.LocalBounds.Min, vertex);
                    part.LocalBounds.Max = Vector3.Max(part.LocalBounds.Max, vertex);
                }
            }

            if (!moved)
                continue;

            mesh.LocalBounds = AABB.Empty;

            foreach (var part in mesh.Parts)
            {
                mesh.LocalBounds.Min = Vector3.Min(mesh.LocalBounds.Min, part.LocalBounds.Min);
                mesh.LocalBounds.Max = Vector3.Max(mesh.LocalBounds.Max, part.LocalBounds.Max);
            }

            foreach (var instance in mesh.Instances)
                instance.WorldBounds = TransformBounds(mesh.LocalBounds, instance.WorldTransform);
        }

        foreach (var patch in draft.InstancePatches)
        {
            if (!patch.Enabled)
                continue;

            if (!scene.Meshes.TryGetValue(patch.MeshKey, out var mesh))
                throw new InvalidDataException($"实例补丁找不到网格 {patch.MeshKey}");

            switch (patch.Kind)
            {
                case DraftSceneInstancePatchKind.ClearInstances:
                    mesh.Instances.Clear();
                    continue;
                case DraftSceneInstancePatchKind.Insert:
                    scene.InsertMeshInstances
                    (
                        patch.MeshKey,
                        patch.WorldTransform.ToRuntime(),
                        patch.Count,
                        patch.Offset,
                        patch.Material,
                        patch.ForceSetPrimFlags,
                        patch.ForceClearPrimFlags
                    );
                    continue;
            }

            var index = ResolveInstanceIndex(mesh, patch);
            if ((uint)index >= mesh.Instances.Count)
                throw new InvalidDataException($"{patch.MeshKey} 找不到实例 {patch.InstanceIndex}（ID {patch.InstanceId:X}）");

            var instance = mesh.Instances[index];

            switch (patch.Kind)
            {
                case DraftSceneInstancePatchKind.RemoveInstance:
                    mesh.Instances.RemoveAt(index);
                    break;
                case DraftSceneInstancePatchKind.Transform:
                    instance.WorldTransform = patch.WorldTransform.ToRuntime();
                    instance.WorldBounds    = TransformBounds(mesh.LocalBounds, instance.WorldTransform);
                    break;
                case DraftSceneInstancePatchKind.SetFlags:
                    instance.ForceSetPrimFlags   = patch.ForceSetPrimFlags;
                    instance.ForceClearPrimFlags = patch.ForceClearPrimFlags;
                    break;
            }
        }

        foreach (var insertion in draft.ColliderInsertions)
            if (insertion.Enabled)
                ApplyCollider(scene, insertion);
    }

    public static int ResolveInstanceIndex(Mesh mesh, DraftSceneInstancePatch patch)
    {
        if (patch.InstanceId == 0)
            return patch.InstanceIndex;

        if ((uint)patch.InstanceIndex              < mesh.Instances.Count &&
            mesh.Instances[patch.InstanceIndex].ID == patch.InstanceId)
            return patch.InstanceIndex;

        return mesh.Instances.FindIndex(instance => instance.ID == patch.InstanceId);
    }

    public static AABB TransformBounds(AABB bounds, Matrix4x3 transform)
    {
        var center = transform.TransformCoordinate((bounds.Min + bounds.Max) * 0.5f);
        var half   = (bounds.Max - bounds.Min) * 0.5f;
        var extent = (Vector3.Abs(transform.Row0) * half.X) + (Vector3.Abs(transform.Row1) * half.Y) + (Vector3.Abs(transform.Row2) * half.Z);
        return new(center                                   - extent, center                         + extent);
    }

    public static void ApplySettings(DtNavMeshCreateParams config, CustomizationDraft draft)
    {
        foreach (var link in draft.OffMeshConnections)
            if (link.Enabled)
                config.AddOffMeshConnection
                    (link.Start, link.End, link.Radius, link.Bidirectional, link.UserId, link.Area, link.Flags, link.Kind, link.TraversalProfile);
    }

    public static void ApplyCollider(SceneExtractor scene, DraftSceneColliderInsertion item)
    {
        var bounds = new AABB(Vector3.Min(item.Min, item.Max), Vector3.Max(item.Min, item.Max));
        var center = (bounds.Min + bounds.Max) * 0.5f;
        var half   = (bounds.Max - bounds.Min) * 0.5f;
        var set    = item.ForceSetPrimFlags;
        var clear  = item.ForceClearPrimFlags;

        switch (item.Kind)
        {
            case Shape.Aabb:
                scene.InsertAABoxCollider(bounds, set, clear);
                break;
            case Shape.Cylinder:
                scene.InsertCylinderCollider(bounds, set, clear);
                break;
            case Shape.OrientedCylinder:
                scene.InsertOrientedCylinderCollider(item.Start, item.End, item.Radius, set, clear);
                break;
            case Shape.OrientedBox:
                scene.InsertOrientedBoxCollider(half, center, item.RotationDegrees, set, clear);
                break;
            case Shape.Sphere:
                scene.InsertSphereCollider(bounds, set, clear);
                break;
            case Shape.Wall:
                scene.InsertWallCollider(new(half.X, half.Y), center, item.RotationDegrees, item.DoubleSided, set, clear);
                break;
            case Shape.Ramp:
                scene.InsertRampCollider(half, center, item.RotationDegrees, set, clear);
                break;
            case Shape.WalkableFloor:
                scene.InsertWalkableFloor(new(half.X, half.Z), center, item.RotationDegrees, set, clear);
                break;
            case Shape.RemoveInstances:
                scene.RemoveMeshInstancesInBounds(bounds, item.MeshKeyContains);
                break;
            case Shape.SetInstanceFlags:
                scene.SetMeshInstanceFlagsInBounds(bounds, set, clear, item.MeshKeyContains);
                break;
        }
    }
}
