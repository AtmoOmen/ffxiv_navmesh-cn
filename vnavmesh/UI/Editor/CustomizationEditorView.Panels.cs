using System.Numerics;
using Dalamud.Bindings.ImGui;
using vnavmesh.Build.Custom.Editor;
using Operation = vnavmesh.Build.Custom.Editor.CustomizationPreviewBuilder.Operation;

namespace vnavmesh.UI.Editor;

internal sealed partial class CustomizationEditorView
{
    private static readonly string[] Pages   = ["草稿", "场景", "构建参数", "预览与检查", "工作区"];
    private static readonly Vector4  Accent  = new(0.33f, 0.85f, 0.75f, 1);
    private static readonly Vector4  Warning = new(1, 0.72f, 0.32f, 1);

    private void DrawNavigation(DraftDocument active)
    {
        for (var index = 0; index < Pages.Length; ++index)
        {
            var candidate = (Page)index;
            if (index                           != 0 &&
                ImGui.GetContentRegionAvail().X > 115)
                ImGui.SameLine();
            if (candidate == page)
                ImGui.PushStyleColor(ImGuiCol.Button, new Vector4(0.08f, 0.45f, 0.41f, 1));
            var pressed = ImGui.Button(Pages[index]);
            if (candidate == page)
                ImGui.PopStyleColor();

            if (!pressed)
                continue;

            world.Cancel();
            page           = candidate;
            confirmRemoval = false;
            if (page    == Page.Scene &&
                browser == null)
                Start(Operation.Original);
        }

        var shortcuts = ImGui.IsWindowFocused(ImGuiFocusedFlags.RootAndChildWindows) &&
                        !ImGui.GetIO().WantTextInput                                 &&
                        ImGui.GetIO().KeyCtrl;
        if (shortcuts &&
            ImGui.IsKeyPressed(ImGuiKey.S))
            Save();

        ImGui.BeginDisabled(active.UndoCount == 0);

        if (ImGui.SmallButton($"撤销 {active.UndoCount}###undo") ||
            (shortcuts &&
             ImGui.IsKeyPressed(ImGuiKey.Z)))
        {
            world.Cancel();
            active.Restore(false);
            focusSelection = true;
        }

        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(active.RedoCount == 0);

        if (ImGui.SmallButton($"重做 {active.RedoCount}###redo") ||
            (shortcuts &&
             ImGui.IsKeyPressed(ImGuiKey.Y)))
        {
            world.Cancel();
            active.Restore(true);
            focusSelection = true;
        }

        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(builder.Running);
        if (ImGui.SmallButton("构建预览"))
            Start(Operation.Build);
        ImGui.EndDisabled();
        ImGui.SameLine();
        var issues = active.Validate(inspector.Defaults);
        if (issues.Count != 0)
            ImGui.TextColored(Warning, $"{issues.Count} 项待处理");
        else if (preview == null)
            ImGui.TextDisabled("尚未构建");
        else if (previewRevision != active.Revision)
            ImGui.TextColored(Warning, "预览已过期");
        else
            ImGui.TextColored(Accent, "预览就绪");
        ImGui.Separator();
    }

    private void DrawObjects(DraftDocument active)
    {
        var browsing = page == Page.Scene;
        world.HoveredDraft = null;

        if (browsing)
        {
            ImGui.BeginDisabled(builder.Running);
            if (ImGui.SmallButton("提取原始场景"))
                Start(Operation.Original);
            ImGui.SameLine();
            if (ImGui.SmallButton("提取草稿场景"))
                Start(Operation.Extract);
            ImGui.EndDisabled();

            if (browser == null)
            {
                if (world.Busy)
                    world.DrawTools(true);
                ImGui.TextWrapped("提取场景后可以浏览网格、拾取三角形并创建补丁。仅提取几何，不构建导航网格。");
                return;
            }

            ImGui.SameLine();
            if (originalScene)
                ImGui.TextColored(Accent, "原始场景");
            else if (sceneRevision == active.Revision)
                ImGui.TextColored(Accent, "草稿场景");
            else
                ImGui.TextColored(Warning, "草稿已更改，请重新提取");
        }

        if (!world.Busy)
        {
            ImGui.BeginDisabled(builder.Running);
            var selectScene = ImGui.Button("拾取场景碰撞体");
            ImGui.EndDisabled();

            if (selectScene)
            {
                page = Page.Scene;
                if (browser == null)
                    Start(Operation.Original);
                if (browser != null ||
                    builder.Running)
                    world.SelectScene();
                return;
            }

            if (!browsing &&
                ImGui.GetContentRegionAvail().X > ImGui.CalcTextSize("拾取场景碰撞体  拾取草稿对象  两点放置").X + (ImGui.GetFrameHeight() * 2))
                ImGui.SameLine();
        }

        world.DrawTools(browsing);
        var size    = ImGui.GetContentRegionAvail();
        var stacked = size.X < 500;

        if (!stacked)
        {
            if (!ImGui.BeginTable("##panels", 2, ImGuiTableFlags.Resizable | ImGuiTableFlags.BordersInnerV))
                return;

            ImGui.TableSetupColumn("对象", ImGuiTableColumnFlags.WidthStretch, 0.4f);
            ImGui.TableSetupColumn("属性", ImGuiTableColumnFlags.WidthStretch, 0.6f);
            ImGui.TableNextColumn();
        }

        ImGui.BeginChild
        (
            browsing ?
                "##meshes" :
                "##objects",
            new Vector2
            (
                0,
                stacked ?
                    size.Y * 0.38f :
                    size.Y
            )
        );
        if (browsing)
            browser!.DrawList(collision);
        else
            DrawDraftList(active);
        ImGui.EndChild();
        if (!stacked)
            ImGui.TableNextColumn();
        else
            ImGui.Separator();

        ImGui.BeginChild
        (
            browsing ?
                "##mesh" :
                "##inspector",
            new Vector2
            (
                0,
                stacked ?
                    0 :
                    size.Y
            )
        );

        if (browsing)
        {
            if (browser!.DrawDetails(active, drawer, collision))
            {
                world.Cancel();
                page           = Page.Draft;
                search         = "";
                listRevision   = -1;
                focusSelection = true;
            }
        }
        else if (active.Selected is { } selected)
        {
            ImGui.TextColored(Accent, $"{active.Current.Title}  /  #{active.Index + 1}");

            if (ImGui.SmallButton("复制"))
            {
                world.Cancel();
                active.Duplicate();
                focusSelection = true;
            }

            ImGui.SameLine();
            ImGui.BeginDisabled(active.Index == 0);
            var up = ImGui.SmallButton("上移");
            ImGui.EndDisabled();
            ImGui.SameLine();
            ImGui.BeginDisabled(active.Index == active.Items.Count - 1);
            var down = ImGui.SmallButton("下移");
            ImGui.EndDisabled();
            ImGui.SameLine();
            var remove = ImGui.SmallButton("移除");

            if (up   ||
                down ||
                remove)
            {
                world.Cancel();
                active.Edit();
                var index = active.Index;
                active.Items.RemoveAt(index);

                if (!remove)
                {
                    index += up ?
                                 -1 :
                                 1;
                    active.Items.Insert(index, selected);
                }

                active.Select(active.Current, Math.Min(index, active.Items.Count - 1));
                focusSelection = true;
            }

            ImGui.Separator();

            if (active.Selected is { } target)
            {
                ImGui.PushID(active.Index);
                inspector.Draw(active, target, world);
                ImGui.PopID();
            }
        }
        else
        {
            ImGui.TextColored(Accent, "开始编辑");
            ImGui.TextWrapped("选择“两点放置”，在游戏画面中依次单击两个位置。选中对象后可拖动黄色控制点，或在属性面板输入精确坐标。");
            ImGui.TextWrapped("选择“拾取场景碰撞体”可直接在世界中选中已有实例和三角形，首次使用会自动提取场景。");
            ImGui.TextDisabled("Ctrl+Z 撤销 · Ctrl+Y 重做 · Ctrl+S 保存");
        }

        ImGui.EndChild();
        if (!stacked)
            ImGui.EndTable();
    }

    private void DrawDraftList(DraftDocument active)
    {
        ImGui.SetNextItemWidth(-1);

        if (ImGui.BeginCombo("##group", $"{active.Current.Title}  ·  {active.Items.Count}"))
        {
            foreach (var section in DraftDocument.Sections)
                if (ImGui.Selectable($"{section.Title}  ·  {section.Items(active.Draft).Count}", active.Current == section))
                {
                    world.Cancel();
                    active.Select
                    (
                        section,
                        section.Items(active.Draft).Count > 0 ?
                            0 :
                            -1
                    );
                    search       = "";
                    listRevision = -1;
                }

            ImGui.EndCombo();
        }

        if (ImGui.SmallButton("新增条目"))
        {
            world.Cancel();
            search         = "";
            focusSelection = true;
            var position = Service.ObjectTable.LocalPlayer?.Position ?? default;

            switch (active.Items)
            {
                case List<DraftSceneColliderInsertion>:
                    active.Add(WorldEditor.CreateShape(DraftSceneColliderInsertionKind.Aabb, position - Vector3.One, position + Vector3.One));
                    break;
                case List<DraftMeshLinkPatch>:
                    active.Add
                    (
                        new DraftMeshLinkPatch
                        {
                            Start = position,
                            End   = position + Vector3.UnitX
                        }
                    );
                    break;
                case List<DraftOffMeshConnectionPatch>:
                    active.Add
                    (
                        new DraftOffMeshConnectionPatch
                        {
                            Start = position,
                            End   = position + Vector3.UnitX
                        }
                    );
                    break;
                case List<DraftSceneMeshRemoval>:
                    active.Add(new DraftSceneMeshRemoval());
                    break;
                case List<DraftSceneInstancePatch>:
                    active.Add
                    (
                        new DraftSceneInstancePatch
                        {
                            Kind           = DraftSceneInstancePatchKind.Insert,
                            WorldTransform = new(Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, position)
                        }
                    );
                    break;
                case List<DraftScenePartPatch>:
                    active.Add(new DraftScenePartPatch());
                    break;
            }
        }

        ImGui.SameLine();
        ImGui.TextDisabled("按类型、备注或键筛选");
        ImGui.SetNextItemWidth(-1);
        if (ImGui.InputText("##search", ref search))
            listRevision = -1;
        ImGui.Separator();

        if (focusSelection &&
            search.Length > 0)
        {
            search       = "";
            listRevision = -1;
        }

        if (listRevision != active.Revision ||
            listSection  != active.Current)
        {
            rows.Clear();
            var items = active.Items;

            for (var index = 0; index < items.Count; ++index)
            {
                var item = items[index]!;
                var title = item switch
                {
                    DraftSceneColliderInsertion shape => $"{DraftInspector.Label(shape.Kind)} {shape.Note} {shape.MeshKeyContains}",
                    DraftMeshLinkPatch link           => $"{DraftInspector.Label(link.Kind)} {link.Note}",
                    DraftOffMeshConnectionPatch link  => $"{DraftInspector.Label(link.Kind)} {link.Note} {link.UserId}",
                    DraftSceneInstancePatch patch     => $"{DraftInspector.Label(patch.Kind)} {patch.Note} [{patch.InstanceIndex}] {patch.MeshKey}",
                    DraftScenePartPatch patch         => $"{DraftInspector.Label(patch.Kind)} {patch.Note} [{patch.PartIndex}] {patch.MeshKey}",
                    DraftSceneMeshRemoval removal     => $"{removal.Note} {removal.MeshKey}",
                    _                                 => ""
                };
                if (!title.Contains(search, StringComparison.OrdinalIgnoreCase))
                    continue;

                var prefix = DraftDocument.Enabled(item) ?
                                 "" :
                                 "停用 · ";
                rows.Add((index, $"{index + 1}  {prefix}{title}"));
            }

            listSection  = active.Current;
            listRevision = active.Revision;
        }

        ImGui.BeginChild("##entries", Vector2.Zero);

        foreach (var (index, title) in rows)
        {
            ImGui.PushID(index);

            if (ImGui.Selectable(title, index == active.Index))
            {
                world.Cancel();
                active.Select(active.Current, index);
            }

            if (ImGui.IsItemHovered())
            {
                world.HoveredDraft = active.Items[index];
                ImGui.SetTooltip(title);
            }

            if (focusSelection &&
                index == active.Index)
                ImGui.SetScrollHereY(0.5f);
            ImGui.PopID();
        }

        focusSelection = false;
        ImGui.EndChild();
    }

    private void DrawSettings(DraftDocument active)
    {
        var draft  = active.Draft;
        var flying = draft.FlyingSupportedOverride;
        ImGui.SetNextItemWidth(145);

        if (ImGui.BeginCombo
            (
                "飞行支持",
                flying switch
                {
                    null  => "区域默认",
                    true  => "允许飞行",
                    false => "禁止飞行"
                }
            ))
        {
            if (ImGui.Selectable("区域默认", flying == null))
                flying = null;
            if (ImGui.Selectable("允许飞行", flying == true))
                flying = true;
            if (ImGui.Selectable("禁止飞行", flying == false))
                flying = false;
            ImGui.EndCombo();
        }

        if (flying != draft.FlyingSupportedOverride)
        {
            active.Edit();
            draft.FlyingSupportedOverride = flying;
        }

        if (ImGui.RadioButton("基础配置档", profile))
            profile = true;
        ImGui.SameLine();
        if (ImGui.RadioButton("最终构建参数", !profile))
            profile = false;
        ImGui.TextWrapped("勾选字段以覆盖继承值。最终构建参数优先于基础配置档。悬停名称可查看代码字段。");
        ImGui.InputText("筛选参数", ref parameterSearch);
        ImGui.SameLine();

        if (ImGui.SmallButton("重置本组"))
        {
            active.Edit();
            if (profile)
                draft.BuildProfile = new();
            else
                draft.BuildSettings = new();
        }

        ImGui.Separator();
        inspector.Draw
        (
            active,
            profile ?
                draft.BuildProfile :
                draft.BuildSettings,
            world,
            parameterSearch
        );
    }

    private void DrawPreview(DraftDocument active)
    {
        ImGui.TextColored(Accent, "草稿检查");
        var issues = active.Validate(inspector.Defaults);
        if (issues.Count == 0)
            ImGui.TextDisabled("基础参数检查通过。构建时还会核对场景中的网格和索引。");
        foreach (var issue in issues)
            ImGui.TextWrapped(issue);

        ImGui.Separator();
        ImGui.TextColored(Accent, "导航预览");
        ImGui.TextWrapped("构建仅生成独立预览。应用会替换当前区域的导航网格，重载区域或重新进入后恢复插件定制。");
        var unavailable = builder.Running                 ||
                          manager.LoadTaskProgress >= 0   ||
                          manager.PathfindInProgress      ||
                          manager.CurrentKey != layoutKey ||
                          manager.Navmesh    == null;
        if (unavailable)
            ImGui.TextWrapped("应用和恢复需要当前区域已加载导航网格，且没有正在进行的构建或寻路任务。");

        ImGui.BeginDisabled
        (
            unavailable             ||
            preview         == null ||
            previewRevision != active.Revision
        );

        if (ImGui.Button("应用到当前导航") &&
            preview != null)
        {
            var navigation = preview;
            preview = null;
            ReleasePreview();
            manager.ReplaceMesh(navigation);
            status = "已将预览应用到当前导航";
        }

        ImGui.EndDisabled();
        ImGui.SameLine();
        ImGui.BeginDisabled(unavailable);

        if (ImGui.Button("恢复区域导航"))
        {
            manager.Reload(true);
            status = "正在重新加载区域导航";
        }

        ImGui.EndDisabled();
        if (preview == null)
            return;

        ImGui.Separator();
        ImGui.TextWrapped($"网格连接 {preview.Links.Count} · 攀爬 {preview.GeneratedClimbDownLinkCount} · 跳跃 {preview.GeneratedEdgeJumpLinkCount}");
        ImGui.TextDisabled
        (
            preview.Volume == null ?
                "无飞行体积" :
                "已生成飞行体积"
        );
        ImGui.TextWrapped("悬停或选择下方区块和连接节点，在游戏画面中查看预览。");
        visualization?.Draw();
        links?.Draw();
    }
}
