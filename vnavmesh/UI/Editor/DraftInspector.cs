using System.Globalization;
using System.Numerics;
using System.Reflection;
using Dalamud.Bindings.ImGui;
using vnavmesh.Build.Custom;
using vnavmesh.Build.Custom.Editor;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Ground.Models;
using Shape = vnavmesh.Build.Custom.Editor.DraftSceneColliderInsertionKind;

namespace vnavmesh.UI.Editor;

internal sealed class DraftInspector
{
    private static readonly Dictionary<Type, FieldInfo[]> Fields  = [];
    private static readonly Dictionary<Type, object[]>    Choices = [];
    public                  NavmeshSettings               Defaults { get; set; } = new();

    private static readonly Dictionary<string, string> Labels = new()
    {
        ["Enabled"]                             = "启用", ["Kind"] = "类型", ["Note"] = "备注", ["MeshKey"] = "网格键",
        ["MeshKeyContains"]                     = "网格键包含", ["Min"] = "最小坐标", ["Max"] = "最大坐标",
        ["Start"]                               = "起点", ["End"] = "终点", ["Radius"] = "半径", ["RotationDegrees"] = "水平旋转 (°)",
        ["DoubleSided"]                         = "双面", ["Bidirectional"] = "双向", ["Area"] = "区域类型", ["Flags"] = "标记",
        ["UserId"]                              = "用户 ID", ["TraversalProfile"] = "通行代价", ["InstanceId"] = "实例 ID (十六进制)",
        ["InstanceIndex"]                       = "实例索引", ["Count"] = "数量", ["Offset"] = "重复间距", ["Material"] = "材质 (十六进制)",
        ["ForceSetPrimFlags"]                   = "强制设置", ["ForceClearPrimFlags"] = "强制清除", ["PartIndex"] = "部件索引",
        ["VertexIndex"]                         = "顶点索引", ["PrimitiveIndex"] = "三角形索引", ["Position"] = "局部坐标",
        ["V1"]                                  = "第一顶点", ["V2"] = "第二顶点", ["V3"] = "第三顶点", ["WorldTransform"] = "世界变换",
        ["Partitioning"]                        = "分区算法", ["Filtering"] = "过滤器", ["CellSize"] = "水平体素尺寸", ["CellHeight"] = "体素高度",
        ["AgentHeight"]                         = "角色高度", ["AgentRadius"] = "角色半径", ["AgentMaxClimb"] = "最大台阶高度",
        ["AgentMaxSlopeDeg"]                    = "最大坡度 (°)", ["RegionMinSize"] = "最小区域", ["RegionMergeSize"] = "区域合并阈值",
        ["PolyMaxEdgeLen"]                      = "最大边长", ["PolyMaxSimplificationError"] = "轮廓简化误差", ["PolyMaxVerts"] = "多边形顶点上限",
        ["DetailSampleDist"]                    = "细节采样距离", ["DetailMaxSampleError"] = "细节采样误差", ["FastBuild"] = "快速构建",
        ["GenerateEdgeClimbLinks"]              = "生成攀爬连接", ["GenerateEdgeJumpLinks"] = "生成跳跃连接", ["GroundTolerance"] = "地面容差",
        ["ClimbDownMinHeight"]                  = "攀爬最小落差", ["ClimbDownMaxHeight"] = "攀爬最大落差", ["EdgeJumpMinDrop"] = "跳跃最小落差",
        ["EdgeJumpMaxDrop"]                     = "跳跃最大落差", ["GroundTileSize"] = "瓦片尺寸", ["GroundTileCountMax"] = "每轴瓦片上限",
        ["VolumeCellSize"]                      = "飞行体素尺寸", ["VolumeCellHeight"] = "飞行体素高度", ["VolumeVerticalPadding"] = "垂直留白",
        ["VolumeWallThickenNormalYThreshold"]   = "墙面法线阈值", ["VolumeWallThickenHorizontalRadius"] = "墙面加厚半径",
        ["VolumeThinWallStripNormalYThreshold"] = "薄墙法线阈值", ["VolumeThinWallStripMaxProjectedThickness"] = "薄墙投影厚度上限",
        ["VolumeThinWallStripBaseRadius"]       = "薄墙基础半径", ["VolumeThinWallStripExtraPadding"] = "薄墙额外留白",
        ["Aabb"]                                = "轴对齐盒", ["Cylinder"] = "圆柱", ["OrientedCylinder"] = "定向圆柱", ["OrientedBox"] = "旋转盒",
        ["Sphere"]                              = "球体", ["Wall"] = "墙面", ["Ramp"] = "斜坡", ["WalkableFloor"] = "可行走地板",
        ["RemoveInstances"]                     = "范围移除", ["SetInstanceFlags"] = "范围标记", ["Points"] = "传送连接", ["ClientPath"] = "客户端路径",
        ["Shortcut"]                            = "移动捷径", ["ClearInstances"] = "清空实例", ["RemoveInstance"] = "移除实例", ["Insert"] = "插入实例",
        ["Transform"]                           = "变换实例", ["SetFlags"] = "实例标记", ["Vertex"] = "顶点", ["PrimitiveFlags"] = "三角形标记",
        ["PrimitiveEdit"]                       = "编辑三角形", ["ForceWalkable"] = "强制可走", ["ForceUnwalkable"] = "禁止通行", ["FlyThrough"] = "允许飞越",
        ["Unlandable"]                          = "禁止降落", ["Fishable"] = "允许垂钓", ["VolumeOnly"] = "仅飞行体积", ["Ignore"] = "忽略",
        ["Ground"]                              = "地面", ["GeneratedClimbDown"] = "自动攀爬", ["GeneratedEdgeJump"] = "自动跳跃", ["ManualOffMesh"] = "手动离网",
        ["Teleport"]                            = "传送", ["Unreachable"] = "不可达", ["None"] = "无", ["Null"] = "无效", ["WATERSHED"] = "分水岭",
        ["MONOTONE"]                            = "单调分区", ["LAYERS"] = "分层", ["LowHangingObstacles"] = "低矮障碍", ["LedgeSpans"] = "悬崖边缘",
        ["WalkableLowHeightSpans"]              = "低净空", ["Interiors"] = "室内"
    };

    private readonly Dictionary<FieldInfo, string> hexInputs = [];

    public static string Label(object value)
    {
        var name = value.ToString()!;
        return Labels.GetValueOrDefault(name, name);
    }

    public void Draw(DraftDocument document, object target, WorldEditor world, string filter = "")
    {
        var type = target.GetType();
        if (!Fields.TryGetValue(type, out var fields))
            Fields[type] = fields = type.GetFields(BindingFlags.Instance | BindingFlags.Public);

        var inherited = Defaults;

        if (target is DraftBuildSettingsOverrides)
        {
            inherited = Defaults.Clone();
            var profile = new NavmeshBuildProfile();
            DraftOverrides<DraftBuildProfileOverrides, NavmeshBuildProfile>.Apply(document.Draft.BuildProfile, profile);
            profile.ApplyTo(inherited);
        }

        ImGui.PushID(type.Name);

        foreach (var field in fields)
        {
            if (!Visible(target, field.Name))
                continue;

            var name = field.Name.EndsWith("Override", StringComparison.Ordinal) ?
                           field.Name[..^8] :
                           field.Name;
            var title = Label(name);
            if (!title.Contains(filter, StringComparison.OrdinalIgnoreCase) &&
                !name.Contains(filter, StringComparison.OrdinalIgnoreCase))
                continue;

            ImGui.PushID(field.Name);
            var value    = field.GetValue(target);
            var nullable = Nullable.GetUnderlyingType(field.FieldType);

            if (nullable != null)
            {
                var enabled = value != null;

                if (ImGui.Checkbox("##override", ref enabled))
                {
                    document.Edit();
                    value = null;
                    if (enabled)
                        value = nullable == typeof(NavmeshLinkTraversalProfile) ?
                                    new NavmeshLinkTraversalProfile(1, 0) :
                                    typeof(NavmeshSettings).GetField(name)!.GetValue(inherited);

                    field.SetValue(target, value);
                }

                ImGui.SameLine();
            }

            ImGui.AlignTextToFramePadding();
            ImGui.TextUnformatted(title);
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip(field.Name);

            switch (value)
            {
                case null:
                    ImGui.SameLine();
                    var defaultValue = typeof(NavmeshSettings).GetField(name)?.GetValue(inherited);
                    ImGui.TextDisabled
                    (
                        defaultValue == null ?
                            "自动" :
                            $"继承 {Label(defaultValue)}"
                    );
                    ImGui.PopID();
                    continue;
                case bool:
                    ImGui.SameLine();
                    break;
            }

            if (value is Vector3 &&
                name is "Start" or "End" or "Min" or "Max")
            {
                ImGui.SameLine();
                if (ImGui.SmallButton("拾取"))
                    world.Pick
                    (
                        title,
                        point =>
                        {
                            document.Edit();
                            field.SetValue(target, point);
                        }
                    );

                if (Service.ObjectTable.LocalPlayer is { } player)
                {
                    ImGui.SameLine();

                    if (ImGui.SmallButton("当前位置"))
                    {
                        document.Edit();
                        value = player.Position;
                        field.SetValue(target, value);
                    }
                }
            }

            ImGui.PushItemWidth(-1);
            var next = EditValue(field, value);
            ImGui.PopItemWidth();

            if (!Equals(next, value))
            {
                if (!ImGui.IsAnyItemActive())
                    document.EndGesture();
                document.Edit(field);
                field.SetValue(target, next);
            }

            ImGui.PopID();
        }

        ImGui.PopID();
    }

    private object EditValue(FieldInfo field, object value)
    {
        const string CONTROL = "##value";

        switch (value)
        {
            case bool toggle:
                if (ImGui.Checkbox(CONTROL, ref toggle))
                    return toggle;
                break;
            case int number:
                if (ImGui.InputInt(CONTROL, ref number))
                    return number;
                break;
            case ulong bits:
                if (!hexInputs.TryGetValue(field, out var hex))
                    hex = bits.ToString("X", CultureInfo.InvariantCulture);
                var changed = ImGui.InputText(CONTROL, ref hex);
                if (ImGui.IsItemActive())
                    hexInputs[field] = hex;
                else
                    hexInputs.Remove(field);

                if (changed &&
                    ulong.TryParse(hex, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out var parsed))
                    return parsed;
                break;
            case float scalar:
                if (ImGui.DragFloat(CONTROL, ref scalar, 0.01f) &&
                    float.IsFinite(scalar))
                    return scalar;
                break;
            case Vector3 point:
                if (ImGui.DragFloat3(CONTROL, ref point, 0.05f) &&
                    float.IsFinite(point.LengthSquared()))
                    return point;
                break;
            case string text:
                if (ImGui.InputText(CONTROL, ref text))
                    return text;
                break;
            case DraftMatrix4x3 matrix:
                var position = matrix.Translation;
                var scale    = matrix.GetScale();
                ImGui.TextDisabled("平移");
                var moved = ImGui.DragFloat3("##position", ref position, 0.05f);
                ImGui.TextDisabled("缩放");
                var scaled = ImGui.DragFloat3("##scale", ref scale, 0.01f);
                if (moved ||
                    scaled)
                    matrix.SetTranslationScale(position, scale);

                if (ImGui.TreeNode("基向量"))
                {
                    ImGui.DragFloat3("##row0", ref matrix.Row0, 0.01f);
                    ImGui.DragFloat3("##row1", ref matrix.Row1, 0.01f);
                    ImGui.DragFloat3("##row2", ref matrix.Row2, 0.01f);
                    ImGui.TreePop();
                }

                return matrix;
            case NavmeshLinkTraversalProfile(var distance, var penalty):
                ImGui.DragFloat("##distance", ref distance, 0.01f, 0, 100000, "距离倍率 %.3f");
                ImGui.DragFloat("##penalty",  ref penalty,  0.01f, 0, 100000, "固定代价 %.3f");
                return new NavmeshLinkTraversalProfile(distance, penalty);
            case Enum choice:
                var type  = choice.GetType();
                var flags = type.IsDefined(typeof(FlagsAttribute), false);
                var summary = flags ?
                                  string.Join("、", choice.ToString().Split(", ").Select(Label)) :
                                  Label(choice);
                if (!ImGui.BeginCombo(CONTROL, summary))
                    break;

                if (!Choices.TryGetValue(type, out var choices))
                    Choices[type] = choices = [.. Enum.GetValues(type).Cast<object>()];

                foreach (var option in choices)
                {
                    if (!flags)
                    {
                        if (ImGui.Selectable(Label(option), choice.Equals(option)))
                            value = option;
                        continue;
                    }

                    var mask = Convert.ToUInt64(option);
                    if (!BitOperations.IsPow2(mask))
                        continue;

                    var raw      = Convert.ToUInt64(value);
                    var selected = (raw & mask) != 0;
                    if (ImGui.Checkbox(Label(option), ref selected))
                        value = Enum.ToObject(type, raw ^ mask);
                }

                ImGui.EndCombo();
                break;
        }

        return value;
    }

    private static bool Visible(object target, string name) => target switch
    {
        DraftSceneColliderInsertion shape => name switch
        {
            "Min" or "Max"                               => shape.Kind != Shape.OrientedCylinder,
            "Start" or "End" or "Radius"                 => shape.Kind == Shape.OrientedCylinder,
            "DoubleSided"                                => shape.Kind == Shape.Wall,
            "RotationDegrees"                            => shape.Kind is Shape.Ramp or Shape.Wall or Shape.OrientedBox or Shape.WalkableFloor,
            "MeshKeyContains"                            => shape.Kind is Shape.RemoveInstances or Shape.SetInstanceFlags,
            "ForceSetPrimFlags" or "ForceClearPrimFlags" => shape.Kind != Shape.RemoveInstances,
            _                                            => true
        },
        DraftSceneInstancePatch patch => name switch
        {
            "InstanceId" or "InstanceIndex"              => patch.Kind is not (DraftSceneInstancePatchKind.ClearInstances or DraftSceneInstancePatchKind.Insert),
            "WorldTransform"                             => patch.Kind is DraftSceneInstancePatchKind.Transform or DraftSceneInstancePatchKind.Insert,
            "Material" or "Count" or "Offset"            => patch.Kind == DraftSceneInstancePatchKind.Insert,
            "ForceSetPrimFlags" or "ForceClearPrimFlags" => patch.Kind is DraftSceneInstancePatchKind.SetFlags or DraftSceneInstancePatchKind.Insert,
            _                                            => true
        },
        DraftScenePartPatch patch => name switch
        {
            "Position" or "VertexIndex"                  => patch.Kind == DraftScenePartPatchKind.Vertex,
            "Flags" or "PrimitiveIndex"                  => patch.Kind != DraftScenePartPatchKind.Vertex,
            "V1" or "V2" or "V3" or "Material"           => patch.Kind == DraftScenePartPatchKind.PrimitiveEdit,
            "ForceSetPrimFlags" or "ForceClearPrimFlags" => false,
            _                                            => true
        },
        _ => true
    };
}
