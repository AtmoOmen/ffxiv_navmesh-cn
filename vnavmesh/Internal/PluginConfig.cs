using Dalamud.Configuration;
using Lumina.Data;

namespace vnavmesh.Internal;

public class PluginConfig : IPluginConfiguration
{
    public int Version { get; set; } = 1;

    public Language UILanguage = Service.ClientLanguage;

    public bool  AutoLoadNavmesh = true;
    public int   CacheRetentionDays = 7;
    public bool  EnableDTR = true;
    public bool  AlignCameraToMovement;
    public float AlignCameraHeight = -15;
    public bool  ShowWaypoints;
    public bool  RenderWhenGameUiHidden;
    public bool  CancelMoveOnUserInput;
    public bool  StopOnStuck;
    public float UnstuckDetectionSeconds = 2f;
    public float UnstuckCooldownSeconds = 3f;
    public float PathTolerance = 0.05f;

    public void Save() =>
        Service.PluginInterface.SavePluginConfig(this);
}
