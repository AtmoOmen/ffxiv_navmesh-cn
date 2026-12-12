using System.Diagnostics;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Lumina.Excel.Sheets;
using vnavmesh.Build;
using vnavmesh.Build.Custom;
using vnavmesh.Build.Custom.Editor;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build;
using vnavmesh.Internal;
using vnavmesh.Query;
using vnavmesh.UI.Debug.Collision;
using vnavmesh.UI.Debug.Common;
using vnavmesh.UI.Debug.Mesh;
using Operation = vnavmesh.Build.Custom.Editor.CustomizationPreviewBuilder.Operation;

namespace vnavmesh.UI.Editor;

internal sealed partial class CustomizationEditorView
(
    PluginConfig       config,
    DebugDrawer        drawer,
    DebugGameCollision collision,
    NavmeshManager     manager,
    DirectoryInfo      configDirectory
) : IDisposable
{
    private enum Page
    {
        Draft,
        Scene,
        Settings,
        Preview,
        Workspace
    }

    private readonly CustomizationDraftPersistence persistence   = new(new(Path.Combine(configDirectory.FullName, "customization-editor")));
    private readonly string                        defaultExport = Path.Combine(configDirectory.FullName, "customization-editor", "generated");
    private readonly CustomizationPreviewBuilder   builder       = new(manager);
    private readonly WorldEditor                   world         = new(drawer, collision);
    private readonly DraftInspector                inspector     = new();
    private readonly SceneKeyMonitor               monitor       = new();

    private CustomizationEditorTerritoryStore store = new();
    private DraftDocument?                    document;
    private string                            layoutKey = "";
    private string                            status    = "";
    private string?                           error;
    private string?                           saveError;
    private uint                              failedTerritory;
    private bool                              dirty;
    private long                              saveAt;
    private int                               observedRevision;
    private bool                              visible;
    private Page                              page;

    private SceneBrowser?       browser;
    private SceneExtractor?     scene;
    private Navmesh?            preview;
    private NavmeshQuery?       query;
    private DebugDetourNavmesh? visualization;
    private DebugLinks?         links;
    private Operation           operation;
    private int                 buildRevision;
    private int                 previewRevision = -1;
    private int                 sceneRevision   = -1;
    private bool                originalScene;

    private          string                          search          = "";
    private          string                          parameterSearch = "";
    private          bool                            profile;
    private          bool                            confirmRemoval;
    private          bool                            focusSelection;
    private          int                             listRevision = -1;
    private          DraftDocument.Section?          listSection;
    private readonly List<(int Index, string Title)> rows = [];

    public void Dispose()
    {
        builder.Dispose();
        ReleasePreview();
        if (dirty)
            Save();
    }

    public void Update()
    {
        if (store.TerritoryID == 0)
            return;

        if (!visible)
        {
            world.Cancel();
            document?.EndGesture();

            if (!builder.Running &&
                !dirty           &&
                scene == null)
            {
                layoutKey = "";
                return;
            }
        }

        visible = false;
        if (layoutKey.Length == 0)
            return;
        if (dirty                                         &&
            saveError                             == null &&
            document?.Workspace.Settings.AutoSave == true &&
            Environment.TickCount64               >= saveAt)
            Save();

        if (Service.ClientState.TerritoryType != store.TerritoryID ||
            !SceneKeyMonitor.IsTerritoryFullyLoaded                ||
            (manager.CurrentKey.Length > 0 ?
                 manager.CurrentKey :
                 monitor.GetCurrentKey()) !=
            layoutKey)
        {
            builder.Cancel();
            ReleasePreview();
            world.Cancel();
            browser   = null;
            scene     = null;
            layoutKey = "";
            if (dirty)
                Save();

            return;
        }

        if (!builder.Running)
            return;

        try
        {
            if (builder.Poll() is not { } result)
                return;

            if (result.Imported != null)
            {
                AddWorkspace(result.Imported, "区域定制");
                status = "已导入当前场景的定制，构建草稿后可检查结果";
                return;
            }

            scene         = result.Extractor;
            browser       = new(scene);
            sceneRevision = buildRevision;
            originalScene = result.Mode == Operation.Original;

            if (result.Navigation != null)
            {
                ReleasePreview();
                preview         = result.Navigation;
                query           = new(preview, config);
                visualization   = new(preview.Mesh, query.MeshQuery, query.LastPath, new(), drawer);
                links           = new(preview, drawer);
                previewRevision = buildRevision;
                status          = "构建完成，可在预览页检查导航网格";
            }
            else
                status = $"提取完成，共 {scene.Meshes.Count} 个网格";
        }
        catch (Exception exception)
        {
            if (browser == null &&
                page    == Page.Scene)
                world.Cancel();
            if (operation == Operation.Build)
                ReleasePreview();
            error = exception.GetBaseException().Message;
            Service.Log.Error(exception, "编辑器后台任务失败");
        }
    }

    private void ReleasePreview()
    {
        visualization?.Dispose();
        query?.ReleaseRetainedState();
        preview?.ReleaseRetainedState();
        visualization   = null;
        query           = null;
        preview         = null;
        links           = null;
        previewRevision = -1;
    }

    private bool LoadTerritory()
    {
        var territory = Service.ClientState.TerritoryType;
        if (territory == 0                          ||
            !SceneKeyMonitor.IsTerritoryFullyLoaded ||
            SceneKeyMonitor.IsInCutscene)
            return false;

        if (layoutKey.Length  != 0 &&
            store.TerritoryID == territory)
            return true;

        var key = monitor.GetCurrentKey();
        if (key.Length      == 0 ||
            failedTerritory == territory)
            return false;

        if (store.TerritoryID != territory)
        {
            if (dirty &&
                (saveError != null ||
                 !Save()))
                return false;

            try
            {
                var loaded = persistence.Load(territory);
                var row    = Service.LuminaRow<TerritoryType>(territory);
                loaded.TerritoryName = row?.PlaceName.Value.Name.ToString() ?? territory.ToString();
                loaded.TerritoryKey  = row?.Bg.ToString()                   ?? territory.ToString();

                if (loaded.SchemaVersion    == 0 &&
                    loaded.Workspaces.Count != 0)
                {
                    var layout = new SceneDefinition();
                    layout.FillFromActiveLayout();
                    var customization = NavmeshCustomizationRegistry.GetForScene(layout);
                    var draft         = loaded.Workspaces[0].Draft;
                    var flying        = customization.IsFlyingSupported(layout);
                    if (flying != NavmeshCustomizationRegistry.Default.IsFlyingSupported(layout))
                        draft.FlyingSupportedOverride ??= flying;
                    loaded.SchemaVersion = 1;
                    dirty                = true;
                }

                store           = loaded;
                failedTerritory = 0;
                SelectWorkspace(store.Workspaces.Find(workspace => workspace.WorkspaceId == store.CurrentWorkspaceId));
            }
            catch (Exception exception)
            {
                failedTerritory = territory;
                error           = $"工作区读取失败，原文件已保留。{exception.Message}";
                return false;
            }
        }

        var definition = new SceneDefinition();
        definition.FillFromActiveLayout();
        inspector.Defaults = NavmeshCustomizationRegistry.GetForScene(definition, new()).GetBuildSettings(definition);
        layoutKey          = key;
        return true;
    }

    private void AddWorkspace(CustomizationDraft draft, string name)
    {
        var created = new CustomizationEditorWorkspace
        {
            WorkspaceId   = Guid.NewGuid().ToString("N"),
            WorkspaceName = $"{name} {store.Workspaces.Count + 1}",
            Draft         = draft,
            Settings = new()
            {
                AutoSave        = document?.Workspace.Settings.AutoSave        ?? true,
                ExportDirectory = document?.Workspace.Settings.ExportDirectory ?? defaultExport
            }
        };
        store.Workspaces.Add(created);
        SelectWorkspace(created);
        Save();
    }

    private void SelectWorkspace(CustomizationEditorWorkspace? workspace)
    {
        builder.Cancel();
        ReleasePreview();
        world.Cancel();
        browser                  = null;
        scene                    = null;
        sceneRevision            = -1;
        observedRevision         = 0;
        listRevision             = -1;
        focusSelection           = false;
        confirmRemoval           = false;
        search                   = "";
        parameterSearch          = "";
        error                    = null;
        status                   = "";
        page                     = Page.Draft;
        store.CurrentWorkspaceId = workspace?.WorkspaceId ?? "";
        document                 = null;
        if (workspace == null)
            return;

        workspace.Draft.TerritoryID   = store.TerritoryID;
        workspace.Draft.TerritoryName = store.TerritoryName;
        if (string.IsNullOrWhiteSpace(workspace.Settings.ExportDirectory))
            workspace.Settings.ExportDirectory = defaultExport;
        document = new(workspace);
    }

    private bool Save()
    {
        try
        {
            persistence.Save(store);
            dirty     = false;
            saveError = null;
            status    = "工作区已保存";
            return true;
        }
        catch (Exception exception)
        {
            dirty     = true;
            saveError = $"保存失败，改动仍保留在内存中。{exception.Message}";
            Service.Log.Error(exception, "编辑器保存失败");
            return false;
        }
    }

    private void Start(Operation mode)
    {
        if (builder.Running)
            return;

        if (mode is Operation.Build or Operation.Extract &&
            document!.Validate(inspector.Defaults).Count > 0)
        {
            page  = Page.Preview;
            error = "请先处理草稿检查中的问题";
            return;
        }

        try
        {
            var layout = new SceneDefinition();
            layout.FillFromActiveLayout();
            if (layout.TerritoryID != store.TerritoryID)
                throw new InvalidOperationException("场景与当前区域不一致，请等待加载结束");

            world.Cancel();
            operation     = mode;
            buildRevision = document?.Revision ?? 0;
            builder.Start(mode, layout, document?.Draft ?? new());
            error  = null;
            status = "";
        }
        catch (Exception exception)
        {
            error = exception.Message;
        }
    }

    public void Draw()
    {
        visible = true;

        if (saveError != null)
        {
            ImGui.TextWrapped(saveError);
            if (ImGui.Button("重新保存"))
                Save();
        }

        if (!LoadTerritory())
        {
            if (failedTerritory != 0)
            {
                ImGui.TextWrapped(error ?? "");
                if (ImGui.Button("重新读取"))
                    failedTerritory = 0;
            }
            else
                ImGui.TextDisabled("等待区域和场景加载完成");

            return;
        }

        ImGui.AlignTextToFramePadding();
        ImGui.TextUnformatted($"{store.TerritoryName} · {store.TerritoryID}");
        if (ImGui.IsItemHovered())
            ImGui.SetTooltip(store.TerritoryKey);
        ImGui.SameLine();
        ImGui.SetNextItemWidth(Math.Max(110, ImGui.GetContentRegionAvail().X * 0.42f));

        if (ImGui.BeginCombo("##workspace", document?.Workspace.WorkspaceName ?? "选择工作区"))
        {
            foreach (var workspace in store.Workspaces)
                if (ImGui.Selectable($"{workspace.WorkspaceName}##{workspace.WorkspaceId}", document?.Workspace == workspace) &&
                    document?.Workspace != workspace)
                {
                    SelectWorkspace(workspace);
                    Save();
                }

            ImGui.EndCombo();
        }

        ImGui.SameLine();
        if (ImGui.Button("新建"))
            ImGui.OpenPopup("new-workspace");

        if (ImGui.BeginPopup("new-workspace"))
        {
            if (ImGui.Selectable("空白工作区"))
                AddWorkspace(new(), "工作区");
            if (document != null &&
                ImGui.Selectable("复制当前草稿"))
                AddWorkspace(document.Draft.Clone(), "副本");
            if (!builder.Running &&
                ImGui.Selectable("从区域定制导入"))
                Start(Operation.Import);
            ImGui.EndPopup();
        }

        if (document != null)
        {
            ImGui.SameLine();
            if (ImGui.Button
                (
                    dirty ?
                        "保存 *" :
                        "保存"
                ))
                Save();
        }

        if (builder.Running)
        {
            var title = operation switch
            {
                Operation.Build   => "构建导航预览",
                Operation.Import  => "导入区域定制",
                Operation.Extract => "提取草稿场景",
                _                 => "提取原始场景"
            };

            if (ImGui.SmallButton("取消任务"))
            {
                builder.Cancel();
                if (browser == null &&
                    page    == Page.Scene)
                    world.Cancel();
                status = "任务已取消";
            }

            ImGui.SameLine();
            ImGui.ProgressBar(builder.Progress, new(-1, ImGui.GetTextLineHeight()), $"{title} · {builder.Progress:P0}");
        }

        if (error != null)
        {
            if (ImGui.SmallButton("关闭提示"))
                error = null;
            ImGui.SameLine();
            ImGui.TextWrapped(error ?? "");
        }
        else if (status.Length != 0)
            ImGui.TextWrapped(status);

        ImGui.Separator();

        if (document is not { } active)
        {
            ImGui.Spacing();
            ImGui.TextUnformatted("此区域暂无工作区");
            ImGui.TextWrapped("空白工作区可直接放置碰撞体和连接。导入会读取当前场景的定制并构建网格，完成后生成独立草稿。");
            if (ImGui.Button("创建空白工作区"))
                AddWorkspace(new(), "工作区");
            ImGui.SameLine();
            if (!builder.Running &&
                ImGui.Button("从区域定制导入"))
                Start(Operation.Import);
            return;
        }

        DrawNavigation(active);
        ImGui.BeginChild("##editor-body", Vector2.Zero);
        ImGui.PushID(active.Workspace.WorkspaceId);

        switch (page)
        {
            case Page.Draft:
            case Page.Scene:
                DrawObjects(active);
                break;
            case Page.Settings:
                DrawSettings(active);
                break;
            case Page.Preview:
                DrawPreview(active);
                break;
            case Page.Workspace:
                DrawWorkspace(active);
                break;
        }

        ImGui.PopID();
        ImGui.EndChild();
        if (active != document)
            return;

        if (page is Page.Draft or Page.Scene)
        {
            var selection = active.Selected;
            world.Draw(active, browser, scene, page == Page.Draft);

            if (active.Selected != selection)
            {
                search         = "";
                listRevision   = -1;
                focusSelection = true;
            }
        }

        if (!ImGui.IsAnyItemActive() &&
            !world.Dragging)
            active.EndGesture();

        if (observedRevision != active.Revision)
        {
            observedRevision = active.Revision;
            dirty            = true;
            status           = "";
            saveAt           = Environment.TickCount64 + 650;
        }
    }

    private void DrawWorkspace(DraftDocument active)
    {
        var workspace = active.Workspace;
        var settings  = workspace.Settings;
        ImGui.TextDisabled("工作区设置");
        var changed = ImGui.InputText("名称", ref workspace.WorkspaceName);
        changed |= ImGui.Checkbox("自动保存", ref settings.AutoSave);
        ImGui.TextWrapped("切换工作区、离开区域或卸载插件时会保存全部改动。切换工作区会清空撤销记录。");
        ImGui.Separator();
        ImGui.TextDisabled("导出区域定制");
        changed |= ImGui.InputText("输出目录", ref settings.ExportDirectory);

        if (ImGui.SmallButton("使用默认目录"))
        {
            settings.ExportDirectory = defaultExport;
            changed                  = true;
        }

        if (changed)
        {
            dirty  = true;
            saveAt = Environment.TickCount64 + 650;
        }

        ImGui.TextWrapped("导出的 C# 文件使用项目内的草稿执行器。同一区域的工作区使用相同文件名，导出会覆盖已有文件。同一区域已有手写定制时需先合并。");

        try
        {
            if (ImGui.Button("导出 C#"))
            {
                if (active.Validate(inspector.Defaults).Count != 0)
                {
                    page  = Page.Preview;
                    error = "请先处理草稿检查中的问题";
                    return;
                }

                var result = CustomizationDraftExporter.Export(active.Draft, new(settings.ExportDirectory));
                error  = null;
                status = $"已导出 {result.File.FullName}";
            }

            ImGui.SameLine();

            if (ImGui.Button("打开目录"))
            {
                var directory = Directory.CreateDirectory(settings.ExportDirectory);
                Process.Start
                (
                    new ProcessStartInfo(directory.FullName)
                    {
                        UseShellExecute = true
                    }
                );
            }
        }
        catch (Exception exception)
        {
            error = exception.Message;
        }

        ImGui.Separator();
        ImGui.TextDisabled("移除工作区");
        ImGui.TextWrapped("移除会同时清除该工作区的草稿和撤销记录，已导出的文件会保留。");
        ImGui.Checkbox($"确认移除 {workspace.WorkspaceName}###confirm", ref confirmRemoval);

        if (confirmRemoval &&
            ImGui.Button("移除当前工作区"))
        {
            store.Workspaces.Remove(workspace);
            SelectWorkspace(store.Workspaces.FirstOrDefault());
            Save();
        }
    }
}
