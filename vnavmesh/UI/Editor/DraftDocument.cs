using System.Collections;
using System.Numerics;
using System.Text.Json;
using vnavmesh.Build.Custom;
using vnavmesh.Build.Custom.Editor;
using vnavmesh.Core.Build;

namespace vnavmesh.UI.Editor;

internal sealed class DraftDocument
(
    CustomizationEditorWorkspace workspace
)
{
    internal sealed record Section
    (
        string                          Title,
        Func<CustomizationDraft, IList> Items
    );

    internal static readonly Section[] Sections =
    [
        new("碰撞与范围", draft => draft.ColliderInsertions),
        new("网格连接", draft => draft.MeshLinks),
        new("离网连接", draft => draft.OffMeshConnections),
        new("实例", draft => draft.InstancePatches),
        new("部件", draft => draft.PartPatches),
        new("移除网格", draft => draft.MeshRemovals)
    ];

    private sealed record Snapshot
    (
        CustomizationDraft Draft,
        Section            Section,
        int                Index
    );

    private readonly List<Snapshot> undo = [];
    private readonly List<Snapshot> redo = [];
    private static readonly JsonSerializerOptions CopyOptions = new()
    {
        IncludeFields = true
    };

    private          object?          transaction;
    private          int              validatedRevision = -1;
    private          NavmeshSettings? validatedDefaults;
    private readonly List<string>     issues = [];

    public CustomizationEditorWorkspace Workspace => workspace;
    public CustomizationDraft           Draft     => workspace.Draft;
    public Section                      Current   { get; private set; } = Sections[0];
    public int                          Index     { get; private set; } = -1;
    public int                          Revision  { get; private set; }
    public int                          UndoCount => undo.Count;
    public int                          RedoCount => redo.Count;
    public IList                        Items     => Current.Items(Draft);

    public object? Selected => (uint)Index < Items.Count ?
                                   Items[Index] :
                                   null;

    public void Select(Section section, int index)
    {
        transaction = null;
        Current     = section;
        Index       = index;
    }

    public void Edit(object? gesture = null)
    {
        if (gesture     == null ||
            transaction != gesture)
        {
            if (undo.Count == 128)
                undo.RemoveAt(0);

            undo.Add(new(Draft.Clone(), Current, Index));
            redo.Clear();
        }

        transaction = gesture;
        ++Revision;
    }

    public void EndGesture() => transaction = null;

    public void Restore(bool forward)
    {
        var source = forward ?
                         redo :
                         undo;
        if (source.Count == 0)
            return;

        var target = forward ?
                         undo :
                         redo;
        target.Add(new(Draft, Current, Index));
        var snapshot = source[^1];
        source.RemoveAt(source.Count - 1);
        workspace.Draft = snapshot.Draft;
        Select(snapshot.Section, snapshot.Index);
        ++Revision;
    }

    public void Add<TItem>(TItem item, Predicate<TItem>? existing = null) where TItem : class
    {
        var section = Sections.First(candidate => candidate.Items(Draft) is List<TItem>);
        var items   = (List<TItem>)section.Items(Draft);
        var index = existing == null ?
                        -1 :
                        items.FindIndex(existing);

        if (index < 0)
        {
            Edit();
            index = items.Count;
            items.Add(item);
        }

        Select(section, index);
    }

    public void Duplicate()
    {
        if (Selected is not { } selected)
            return;

        var type = selected.GetType();
        var copy = JsonSerializer.Deserialize(JsonSerializer.SerializeToUtf8Bytes(selected, type, CopyOptions), type, CopyOptions);
        Edit();
        Items.Insert(++Index, copy);
    }

    public IReadOnlyList<string> Validate(NavmeshSettings defaults)
    {
        if (validatedRevision == Revision &&
            validatedDefaults == defaults)
            return issues;

        issues.Clear();
        var settings = defaults.Clone();
        var profile  = new NavmeshBuildProfile();
        DraftOverrides<DraftBuildProfileOverrides, NavmeshBuildProfile>.Apply(Draft.BuildProfile, profile);
        profile.ApplyTo(settings);
        DraftOverrides<DraftBuildSettingsOverrides, NavmeshSettings>.Apply(Draft.BuildSettings, settings);
        if (settings.CellSize           <= 0 ||
            settings.CellHeight         <= 0 ||
            settings.VolumeCellSize     <= 0 ||
            settings.VolumeCellHeight   <= 0 ||
            settings.AgentHeight        <= 0 ||
            settings.AgentRadius        < 0  ||
            settings.AgentMaxClimb      < 0  ||
            settings.GroundTileSize     <= 0 ||
            settings.GroundTileCountMax < 1  ||
            settings.PolyMaxVerts       < 3  ||
            settings.AgentMaxSlopeDeg is < 0 or > 90)
            issues.Add("请检查体素、角色尺寸、坡度、瓦片和多边形参数");

        if (settings.ClimbDownMinHeight > settings.ClimbDownMaxHeight ||
            settings.EdgeJumpMinDrop    > settings.EdgeJumpMaxDrop)
            issues.Add("落差下限不能大于上限");

        if (settings.VolumeWallThickenHorizontalRadius < 0             ||
            settings.VolumeWallThickenNormalYThreshold is < 0 or > 1   ||
            settings.VolumeThinWallStripNormalYThreshold is < 0 or > 1 ||
            settings.VolumeThinWallStripBaseRadius            < 0      ||
            settings.VolumeThinWallStripMaxProjectedThickness < 0      ||
            settings.VolumeThinWallStripExtraPadding          < 0)
            issues.Add("墙面半径和厚度不能为负数，法线阈值应在0至1之间");

        foreach (var section in Sections)
        {
            var items = section.Items(Draft);

            for (var index = 0; index < items.Count; ++index)
            {
                var item = items[index]!;
                if (!Enabled(item))
                    continue;

                var message = item switch
                {
                    DraftMeshLinkPatch link when !Enum.IsDefined(link.Kind)      => "连接类型无效",
                    DraftMeshLinkPatch link when link.Start          == link.End => "起点与终点重合",
                    DraftOffMeshConnectionPatch link when link.Start == link.End => "起点与终点重合",
                    DraftOffMeshConnectionPatch { Radius: <= 0 }                 => "半径必须大于零",
                    DraftMeshLinkPatch { TraversalProfile: { DistanceScale: < 0 } or { FixedPenalty: < 0 } } or
                        DraftOffMeshConnectionPatch { TraversalProfile: { DistanceScale: < 0 } or { FixedPenalty: < 0 } } => "通行代价不能为负数",
                    DraftSceneColliderInsertion { Kind: DraftSceneColliderInsertionKind.OrientedCylinder } shape when shape.Start  == shape.End ||
                                                                                                                      shape.Radius <= 0 => "圆柱轴长和半径必须大于零",
                    DraftSceneColliderInsertion shape when InvalidBounds(shape)                                => "范围尺寸不能为零",
                    DraftSceneInstancePatch patch when string.IsNullOrWhiteSpace(patch.MeshKey)                => "请指定网格",
                    DraftSceneInstancePatch { Kind: DraftSceneInstancePatchKind.Insert, Count: < 1 or > 1024 } => "插入数量应为1至1024",
                    DraftSceneInstancePatch
                    {
                        Kind: not (DraftSceneInstancePatchKind.Insert or DraftSceneInstancePatchKind.ClearInstances), InstanceId: 0, InstanceIndex: < 0
                    } => "请指定实例",
                    DraftScenePartPatch patch when string.IsNullOrWhiteSpace(patch.MeshKey) => "请指定网格",
                    DraftScenePartPatch { PartIndex: < 0 } or DraftScenePartPatch { Kind: DraftScenePartPatchKind.Vertex, VertexIndex: < 0 } or
                        DraftScenePartPatch { Kind: not DraftScenePartPatchKind.Vertex, PrimitiveIndex: < 0 } => "索引不能为负数",
                    DraftScenePartPatch { Kind: DraftScenePartPatchKind.PrimitiveEdit } patch when patch.V1 == patch.V2 ||
                                                                                                   patch.V2 == patch.V3 ||
                                                                                                   patch.V1 == patch.V3 ||
                                                                                                   Math.Min
                                                                                                       (patch.V1, Math.Min(patch.V2, patch.V3)) <
                                                                                                   0 => "三角形需要三个不同的非负顶点索引",
                    DraftSceneMeshRemoval removal when string.IsNullOrWhiteSpace(removal.MeshKey) => "请指定网格",
                    _                                                                             => null
                };
                if (message != null)
                    issues.Add($"{section.Title} #{index + 1} · {message}");
            }
        }

        validatedDefaults = defaults;
        validatedRevision = Revision;
        return issues;
    }

    private static bool InvalidBounds(DraftSceneColliderInsertion shape)
    {
        var size = Vector3.Abs(shape.Max - shape.Min);
        return shape.Kind switch
        {
            DraftSceneColliderInsertionKind.OrientedCylinder => false,
            DraftSceneColliderInsertionKind.Wall => size.X == 0 ||
                                                    size.Y == 0,
            DraftSceneColliderInsertionKind.WalkableFloor => size.X == 0 ||
                                                             size.Z == 0,
            _ => size.X == 0 ||
                 size.Y == 0 ||
                 size.Z == 0
        };
    }

    public static bool Enabled(object item) => item switch
    {
        DraftMeshLinkPatch link           => link.Enabled,
        DraftOffMeshConnectionPatch link  => link.Enabled,
        DraftSceneColliderInsertion shape => shape.Enabled,
        DraftSceneInstancePatch patch     => patch.Enabled,
        DraftScenePartPatch patch         => patch.Enabled,
        DraftSceneMeshRemoval removal     => removal.Enabled,
        _                                 => false
    };
}
