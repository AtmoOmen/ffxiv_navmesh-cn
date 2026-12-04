using System.Globalization;
using System.Numerics;
using Dalamud.Game.ClientState.Conditions;
using FFXIVClientStructs.FFXIV.Client.Game;
using FFXIVClientStructs.FFXIV.Client.LayoutEngine;
using Lumina.Excel.Sheets;

namespace vnavmesh.Build.Scene;

public sealed class SceneKeyMonitor
{
    public static bool IsInCutscene =>
        Service.Condition.Any(ConditionFlag.WatchingCutscene, ConditionFlag.OccupiedInCutSceneEvent);

    public static unsafe bool IsTerritoryFullyLoaded =>
        GameMain.Instance()->TerritoryLoadState == 2;

    public unsafe string GetCurrentKey() =>
        GetCurrentKeyCore();

    internal static unsafe string GetCacheKey
    (
        SceneDefinition scene
    )
    {
        var layout = LayoutWorld.Instance()->ActiveLayout;
        var filter = LayoutUtil.FindFilter(layout);
        var filterKey = filter != null ?
                            filter->Key :
                            0;
        var terrId = filter != null ?
                         filter->TerritoryTypeId :
                         layout->TerritoryTypeId;
        var terrRow = Service.LuminaRow<TerritoryType>(terrId);
        return $"{terrRow?.Bg.ToString().Replace('/', '_')}__{filterKey:X}__{FormatHexNumbers(scene.FestivalLayers)}__{FormatHexNumbers(scene.ZoneSGs)}";
    }

    private static unsafe string GetCurrentKeyCore()
    {
        var layout = LayoutWorld.Instance()->ActiveLayout;
        if (layout == null ||
            layout->InitState != 7 ||
            layout->FestivalStatus is > 0 and < 5)
            return "";

        var filter = LayoutUtil.FindFilter(layout);
        var filterKey = filter != null ?
                            filter->Key :
                            0;
        var terrRow = Service.LuminaRow<TerritoryType>
        (
            filter != null ?
                filter->TerritoryTypeId :
                layout->TerritoryTypeId
        );

        if (terrRow?.TerritoryIntendedUse.RowId == 60)
        {
            var fest = layout->ActiveFestivals[0];
            if (fest is { Id: 0, Phase: 0 })
                return "";
        }

        var sgs = LayoutUtil.GetZoneSharedGroupsEnabled
        (
            filter != null ?
                filter->TerritoryTypeId :
                layout->TerritoryTypeId
        );
        return $"{terrRow?.Bg}//{filterKey:X}//{LayoutUtil.FestivalsString(layout->ActiveFestivals)}//{string.Join('.', sgs)}";
    }

    private static string FormatHexNumbers<T>
    (
        IEnumerable<T> nums
    ) where T : INumber<T> =>
        string.Join('.', nums.Select(n => n.ToString("X", CultureInfo.InvariantCulture)));
}
