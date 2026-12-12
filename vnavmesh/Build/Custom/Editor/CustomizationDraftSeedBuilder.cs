using System.Numerics;
using vnavmesh.Build.Custom.Abstractions;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Build.Models;
using Shape = vnavmesh.Build.Custom.Editor.DraftSceneColliderInsertionKind;

namespace vnavmesh.Build.Custom.Editor;

internal static class CustomizationDraftSeedBuilder
{
    public static CustomizationDraft Capture
    (
        SceneDefinition      scene,
        SceneExtractor       customized,
        NavmeshCustomization customization,
        Navmesh              navmesh,
        CancellationToken    cancel
    )
    {
        var draft    = new CustomizationDraft();
        var defaults = NavmeshCustomizationRegistry.GetForScene(scene, new NavmeshCustomization());
        var flying   = customization.IsFlyingSupported(scene);
        if (flying != defaults.IsFlyingSupported(scene))
            draft.FlyingSupportedOverride = flying;

        var defaultProfile = new NavmeshBuildProfile();
        defaults.CustomizeBuildProfile(scene, defaultProfile);
        var profile = new NavmeshBuildProfile();
        customization.CustomizeBuildProfile(scene, profile);
        DraftOverrides<DraftBuildProfileOverrides, NavmeshBuildProfile>.Capture(draft.BuildProfile, profile, defaultProfile);
        var settings = defaults.GetBuildSettings(scene);
        profile.ApplyTo(settings);
        DraftOverrides<DraftBuildSettingsOverrides, NavmeshSettings>.Capture(draft.BuildSettings, customization.GetBuildSettings(scene), settings);

        foreach (var connection in OffMeshConnectionMetadataRegistry.Collect(customization))
            draft.OffMeshConnections.Add
            (
                new()
                {
                    Start            = connection.Start,
                    End              = connection.End,
                    Radius           = connection.Radius,
                    Bidirectional    = connection.Bidirectional,
                    UserId           = connection.UserId,
                    Area             = (NavmeshArea)connection.Area,
                    Flags            = (NavmeshPolyFlags)connection.Flags,
                    Kind             = (NavmeshOffMeshKind)connection.Kind,
                    TraversalProfile = connection.TraversalProfile
                }
            );

        foreach (var link in navmesh.Links)
        {
            if (link.Kind is not (NavmeshOffMeshKind.Shortcut or NavmeshOffMeshKind.ClientPath or NavmeshOffMeshKind.Teleport))
                continue;

            draft.MeshLinks.Add
            (
                new()
                {
                    Kind = link.Kind switch
                    {
                        NavmeshOffMeshKind.Shortcut   => DraftMeshLinkKind.Shortcut,
                        NavmeshOffMeshKind.ClientPath => DraftMeshLinkKind.ClientPath,
                        _                             => DraftMeshLinkKind.Points
                    },
                    Start            = link.Start,
                    End              = link.End,
                    Bidirectional    = link.Bidirectional,
                    TraversalProfile = link.TraversalProfile
                }
            );
        }

        var original = new SceneExtractor(scene);
        defaults.CustomizeScene(original);
        if (customized.Meshes.Keys.Except(original.Meshes.Keys).FirstOrDefault() is { } added)
            throw new InvalidDataException($"新增网格 {added} 无法表示为已有网格的补丁");

        foreach (var (key, source) in original.Meshes)
        {
            cancel.ThrowIfCancellationRequested();

            if (!customized.Meshes.TryGetValue(key, out var target))
            {
                draft.MeshRemovals.Add
                (
                    new()
                    {
                        MeshKey = key
                    }
                );
                continue;
            }

            if (source.Parts.Count != target.Parts.Count)
                throw new InvalidDataException($"{key} 部件数量变化，无法表示为草稿补丁");

            CaptureInstances(draft, key, source, target);

            for (var index = 0; index < source.Parts.Count; ++index)
            {
                var before = source.Parts[index];
                var after  = target.Parts[index];
                if (before.Vertices.Count   != after.Vertices.Count ||
                    before.Primitives.Count != after.Primitives.Count)
                    throw new InvalidDataException($"{key} 部件 {index} 的拓扑数量变化，无法表示为草稿补丁");

                for (var vertex = 0; vertex < before.Vertices.Count; ++vertex)
                    if (before.Vertices[vertex] != after.Vertices[vertex])
                        draft.PartPatches.Add
                        (
                            new()
                            {
                                MeshKey     = key,
                                PartIndex   = index,
                                VertexIndex = vertex,
                                Position    = after.Vertices[vertex]
                            }
                        );

                for (var triangle = 0; triangle < before.Primitives.Count; ++triangle)
                {
                    var primitive = after.Primitives[triangle];
                    var previous  = before.Primitives[triangle];
                    if (previous == primitive)
                        continue;

                    previous.Flags = primitive.Flags;
                    draft.PartPatches.Add
                    (
                        new()
                        {
                            MeshKey        = key,
                            PartIndex      = index,
                            PrimitiveIndex = triangle,
                            Kind = previous == primitive ?
                                       DraftScenePartPatchKind.PrimitiveFlags :
                                       DraftScenePartPatchKind.PrimitiveEdit,
                            V1       = primitive.V1,
                            V2       = primitive.V2,
                            V3       = primitive.V3,
                            Flags    = primitive.Flags,
                            Material = primitive.Material
                        }
                    );
                }
            }
        }

        return draft;
    }

    private static void CaptureInstances(CustomizationDraft draft, string key, Mesh source, Mesh target)
    {
        if (target.Instances.Count == 0)
        {
            if (source.Instances.Count != 0)
                draft.InstancePatches.Add
                (
                    new()
                    {
                        MeshKey = key,
                        Kind    = DraftSceneInstancePatchKind.ClearInstances
                    }
                );
            return;
        }

        var remaining = target.Instances.ToLookup(item => item.ID).ToDictionary(group => group.Key, group => new Stack<MeshInstance>(group));

        for (var index = source.Instances.Count - 1; index >= 0; --index)
        {
            var original = source.Instances[index];

            if (!remaining.TryGetValue(original.ID, out var matches) ||
                !matches.TryPop(out var current))
            {
                draft.InstancePatches.Add
                (
                    new()
                    {
                        MeshKey       = key,
                        InstanceId    = original.ID,
                        InstanceIndex = index,
                        Kind          = DraftSceneInstancePatchKind.RemoveInstance
                    }
                );
                continue;
            }

            if (original.WorldTransform.Row0 != current.WorldTransform.Row0 ||
                original.WorldTransform.Row1 != current.WorldTransform.Row1 ||
                original.WorldTransform.Row2 != current.WorldTransform.Row2 ||
                original.WorldTransform.Row3 != current.WorldTransform.Row3)
                draft.InstancePatches.Add
                (
                    new()
                    {
                        MeshKey        = key,
                        InstanceId     = original.ID,
                        InstanceIndex  = index,
                        Kind           = DraftSceneInstancePatchKind.Transform,
                        WorldTransform = DraftMatrix4x3.FromRuntime(current.WorldTransform)
                    }
                );

            if (original.ForceSetPrimFlags   != current.ForceSetPrimFlags ||
                original.ForceClearPrimFlags != current.ForceClearPrimFlags)
                draft.InstancePatches.Add
                (
                    new()
                    {
                        MeshKey             = key,
                        InstanceId          = original.ID,
                        InstanceIndex       = index,
                        Kind                = DraftSceneInstancePatchKind.SetFlags,
                        ForceSetPrimFlags   = current.ForceSetPrimFlags,
                        ForceClearPrimFlags = current.ForceClearPrimFlags
                    }
                );
        }

        foreach (var instance in remaining.Values.Reverse().SelectMany(group => group))
        {
            var transform = instance.WorldTransform;
            var half      = new Vector3(transform.Row0.Length(), transform.Row1.Length(), transform.Row2.Length());
            Shape? shape = key switch
            {
                "<box>" when transform.Row0.Z != 0         => Shape.OrientedBox,
                "<box>"                                    => Shape.Aabb,
                "<plane one-sided>" or "<plane two-sided>" => Shape.Wall,
                "<sphere>"                                 => Shape.Sphere,
                "<ramp>"                                   => Shape.Ramp,
                "<walkable floor>"                         => Shape.WalkableFloor,
                "<cylinder>" when transform.Row1.X != 0 ||
                                  transform.Row1.Z != 0 => Shape.OrientedCylinder,
                "<cylinder>" => Shape.Cylinder,
                _            => null
            };

            if (shape is not { } kind)
            {
                draft.InstancePatches.Add
                (
                    new()
                    {
                        MeshKey             = key,
                        Kind                = DraftSceneInstancePatchKind.Insert,
                        WorldTransform      = DraftMatrix4x3.FromRuntime(transform),
                        Material            = instance.Material,
                        ForceSetPrimFlags   = instance.ForceSetPrimFlags,
                        ForceClearPrimFlags = instance.ForceClearPrimFlags
                    }
                );
                continue;
            }

            switch (kind)
            {
                case Shape.Wall:
                    half.Z = 0.005f;
                    break;
                case Shape.WalkableFloor:
                    half.Y = 0.005f;
                    break;
            }

            draft.ColliderInsertions.Add
            (
                new()
                {
                    Kind                = kind,
                    Min                 = transform.Row3 - half,
                    Max                 = transform.Row3 + half,
                    Start               = transform.Row3 - transform.Row1,
                    End                 = transform.Row3 + transform.Row1,
                    Radius              = half.X,
                    RotationDegrees     = float.RadiansToDegrees(MathF.Atan2(-transform.Row0.Z, transform.Row0.X)),
                    DoubleSided         = key != "<plane one-sided>",
                    ForceSetPrimFlags   = instance.ForceSetPrimFlags,
                    ForceClearPrimFlags = instance.ForceClearPrimFlags
                }
            );
        }
    }
}
