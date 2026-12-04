using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility.Raii;
using vnavmesh.Internal;

namespace vnavmesh.UI.Views;

internal sealed class SettingsView
(
    PluginConfig config
)
{
    private const float              CONFIG_VALUE_WIDTH    = 260f;
    private const ImGuiTreeNodeFlags DEFAULT_SECTION_FLAGS = ImGuiTreeNodeFlags.DefaultOpen;

    public void Draw()
    {
        var text = new Localization(config.UILanguage);
        ImGui.SetNextItemWidth(CONFIG_VALUE_WIDTH);
        var languageIndex = text.LanguageIndex;

        if (ImGui.Combo($"{text.LanguageLabel}###UILanguage", ref languageIndex, Localization.LanguageNames, Localization.LanguageNames.Length))
        {
            config.UILanguage = Localization.Languages[languageIndex];
            config.Save();
            text = new Localization(config.UILanguage);
        }

        ImGui.Spacing();
        DrawSection(text.NavigationAndDisplay, DrawNavigationAndDisplaySection);
        DrawSection(text.MovementAndCamera, DrawMovementAndCameraSection);
    }

    private void DrawNavigationAndDisplaySection()
    {
        var text = new Localization(config.UILanguage);
        DrawCheckbox(text.AutoLoadNavmesh, ref config.AutoLoadNavmesh, text.AutoLoadNavmeshHelp);
        DrawSliderInt(text.CacheRetentionDays, ref config.CacheRetentionDays, 0, 90, "%d", text.CacheRetentionDaysHelp);
        DrawCheckbox(text.ShowWaypoints, ref config.ShowWaypoints, text.ShowWaypointsHelp);
        DrawCheckbox(text.RenderWhenGameUIHidden, ref config.RenderWhenGameUiHidden, text.RenderWhenGameUIHiddenHelp);
        DrawCheckbox(text.EnableDTR, ref config.EnableDTR, text.EnableDTRHelp);
    }

    private void DrawMovementAndCameraSection()
    {
        var text = new Localization(config.UILanguage);
        DrawCheckbox(text.CancelMoveOnUserInput, ref config.CancelMoveOnUserInput, text.CancelMoveOnUserInputHelp);
        DrawSliderFloat(text.PathTolerance, ref config.PathTolerance, 0.01f, 1f, "%.2f", text.PathToleranceHelp);

        ImGui.Spacing();
        DrawCheckbox(text.AlignCameraToMovement, ref config.AlignCameraToMovement, text.AlignCameraToMovementHelp);

        if (config.AlignCameraToMovement)
            DrawSliderFloat(text.AlignCameraHeight, ref config.AlignCameraHeight, -75, 75, "%.0f", text.AlignCameraHeightHelp);

        DrawCheckbox(text.StopOnStuck, ref config.StopOnStuck, text.StopOnStuckHelp);

        ImGui.Spacing();
        using var indent = ImRaii.PushIndent();
        DrawSliderFloat(text.UnstuckDetectionSeconds, ref config.UnstuckDetectionSeconds, 0.5f, 10f, "%.1f", text.UnstuckDetectionSecondsHelp);
        DrawSliderFloat(text.UnstuckCooldownSeconds, ref config.UnstuckCooldownSeconds, 0.5f, 10f, "%.1f", text.UnstuckCooldownSecondsHelp);
    }

    private static void DrawSection
    (
        string title,
        Action drawContent
    )
    {
        if (!ImGui.CollapsingHeader(title, DEFAULT_SECTION_FLAGS))
            return;

        using var id = ImRaii.PushId(title);
        ImGui.Spacing();
        using var indent = ImRaii.PushIndent();
        drawContent();
        ImGui.Spacing();
    }

    private void DrawCheckbox
    (
        string   label,
        ref bool value,
        string?  help = null
    )
    {
        if (ImGui.Checkbox(label, ref value))
            config.Save();

        DrawHelp(help);
    }

    private void DrawSliderFloat
    (
        string    label,
        ref float value,
        float     min,
        float     max,
        string    format,
        string?   help = null
    )
    {
        ImGui.SetNextItemWidth(CONFIG_VALUE_WIDTH);
        if (ImGui.SliderFloat(label, ref value, min, max, format))
            config.Save();

        DrawHelp(help);
    }

    private void DrawSliderInt
    (
        string  label,
        ref int value,
        int     min,
        int     max,
        string  format,
        string? help = null
    )
    {
        ImGui.SetNextItemWidth(CONFIG_VALUE_WIDTH);
        if (ImGui.SliderInt(label, ref value, min, max, format))
            config.Save();

        DrawHelp(help);
    }

    private static void DrawHelp
    (
        string? help
    )
    {
        if (string.IsNullOrWhiteSpace(help))
            return;

        using (ImRaii.PushColor(ImGuiCol.Text, ImGui.GetColorU32(ImGuiCol.TextDisabled)))
            ImGui.TextWrapped(help);
    }
}
