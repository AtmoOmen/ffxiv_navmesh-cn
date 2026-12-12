using Dalamud.Interface.Utility.Raii;
using Dalamud.Interface.Windowing;
using vnavmesh.UI.Debug.Collision;
using vnavmesh.UI.Debug.Common;
using vnavmesh.UI.Debug.Layout;
using vnavmesh.UI.Debug.Mesh;
using vnavmesh.UI.Editor;
using vnavmesh.UI.Views;

namespace vnavmesh.UI.Windows;

internal sealed class MainWindow : Window
{
    private readonly DebugDrawer             debugDrawer;
    private readonly SettingsView            settingsView;
    private readonly WaypointOverlayRenderer waypointOverlay;
    private readonly DebugLayout             debugLayout;
    private readonly DebugGameCollision      debugGameColl;
    private readonly DebugNavmeshManager     debugNavmeshManager;
    private readonly CustomizationEditorView customizationEditor;

    public MainWindow
    (
        DebugDrawer             debugDrawer,
        SettingsView            settingsView,
        WaypointOverlayRenderer waypointOverlay,
        DebugLayout             debugLayout,
        DebugGameCollision      debugGameColl,
        DebugNavmeshManager     debugNavmeshManager,
        CustomizationEditorView customizationEditor
    ) : base($"vnavmesh {Plugin.Version}###vnavmesh.MainWindow")
    {
        this.debugDrawer         = debugDrawer;
        this.settingsView        = settingsView;
        this.waypointOverlay     = waypointOverlay;
        this.debugLayout         = debugLayout;
        this.debugGameColl       = debugGameColl;
        this.debugNavmeshManager = debugNavmeshManager;
        this.customizationEditor = customizationEditor;
    }

    public void StartFrame()
    {
        customizationEditor.Update();
        debugDrawer.StartFrame();
    }

    public void EndFrame()
    {
        debugGameColl.DrawVisualizers();
        debugNavmeshManager.DrawRenderedPaths();
        waypointOverlay.Draw();
        debugDrawer.EndFrame();
    }

    public override void Draw()
    {
        using var tabs = ImRaii.TabBar("Tabs");
        if (!tabs)
            return;

        using (var tab = ImRaii.TabItem("配置"))
        {
            if (tab)
                settingsView.Draw();
        }

        using (var tab = ImRaii.TabItem("布局"))
        {
            if (tab)
                debugLayout.Draw();
        }

        using (var tab = ImRaii.TabItem("碰撞"))
        {
            if (tab)
                debugGameColl.Draw();
        }

        using (var tab = ImRaii.TabItem("管理"))
        {
            if (tab)
                debugNavmeshManager.Draw();
        }

        using (var tab = ImRaii.TabItem("自定义编辑器"))
        {
            if (tab)
                customizationEditor.Draw();
        }
    }
}
