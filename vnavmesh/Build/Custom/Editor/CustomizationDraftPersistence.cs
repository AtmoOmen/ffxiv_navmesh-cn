using System.Text;
using System.Text.Json;

namespace vnavmesh.Build.Custom.Editor;

internal sealed class CustomizationDraftPersistence
(
    DirectoryInfo rootDirectory
)
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        IncludeFields              = true,
        WriteIndented              = true,
        RespectNullableAnnotations = true
    };

    public CustomizationEditorTerritoryStore Load
    (
        uint territoryId
    )
    {
        var storePath = GetStorePath(territoryId);

        if (storePath.Exists)
        {
            var json  = File.ReadAllText(storePath.FullName, Encoding.UTF8);
            var store = JsonSerializer.Deserialize<CustomizationEditorTerritoryStore>(json, JsonOptions);
            if (store               == null ||
                store.SchemaVersion > 1)
                throw new InvalidDataException($"无法识别工作区文件 {storePath.Name}");

            return EnsureValid(store, territoryId);
        }

        var legacy = TryLoadLegacyDraft(territoryId);
        return legacy ?? CreateEmptyStore(territoryId);
    }

    public void Save
    (
        CustomizationEditorTerritoryStore store
    )
    {
        rootDirectory.Create();
        var path      = GetStorePath(store.TerritoryID).FullName;
        var temporary = path + ".tmp";
        File.WriteAllBytes(temporary, JsonSerializer.SerializeToUtf8Bytes(store, JsonOptions));
        File.Move(temporary, path, true);
    }

    public FileInfo GetStorePath
    (
        uint territoryId
    ) =>
        new(Path.Combine(rootDirectory.FullName, $"{territoryId:D4}.workspace.json"));

    private CustomizationEditorTerritoryStore? TryLoadLegacyDraft
    (
        uint territoryId
    )
    {
        var legacyPath = GetLegacyPath(territoryId);
        if (!legacyPath.Exists)
            return null;

        var json      = File.ReadAllText(legacyPath.FullName, Encoding.UTF8);
        var workspace = JsonSerializer.Deserialize<CustomizationEditorWorkspace>(json, JsonOptions) ?? throw new InvalidDataException(legacyPath.Name);
        EnsureWorkspaceValid(workspace, territoryId);
        workspace.IsApplied = true;
        var store = CreateEmptyStore(territoryId);
        store.SchemaVersion = 0;
        store.Workspaces.Add(workspace);
        store.CurrentWorkspaceId = workspace.WorkspaceId;
        return store;
    }

    private static CustomizationEditorTerritoryStore EnsureValid
    (
        CustomizationEditorTerritoryStore store,
        uint                              territoryId
    )
    {
        store.TerritoryID = territoryId;
        if (string.IsNullOrWhiteSpace(store.TerritoryKey))
            store.TerritoryKey = territoryId.ToString();

        if (string.IsNullOrWhiteSpace(store.TerritoryName))
            store.TerritoryName = territoryId.ToString();

        if (store.Workspaces.Count == 0)
        {
            store.CurrentWorkspaceId = "";
            return store;
        }

        foreach (var workspace in store.Workspaces)
            EnsureWorkspaceValid(workspace, territoryId);

        if (string.IsNullOrWhiteSpace(store.CurrentWorkspaceId) ||
            store.Workspaces.All(workspace => workspace.WorkspaceId != store.CurrentWorkspaceId))
            store.CurrentWorkspaceId = store.Workspaces[0].WorkspaceId;

        return store;
    }

    private static void EnsureWorkspaceValid
    (
        CustomizationEditorWorkspace workspace,
        uint                         territoryId
    )
    {
        if (workspace.Draft.SchemaVersion != 1)
            throw new InvalidDataException($"工作区 {workspace.WorkspaceName} 中的草稿版本或字段无效");

        if (string.IsNullOrWhiteSpace(workspace.WorkspaceId))
            workspace.WorkspaceId = CreateWorkspaceId();

        if (string.IsNullOrWhiteSpace(workspace.WorkspaceName))
            workspace.WorkspaceName = "默认工作区";

        workspace.Draft.TerritoryID = territoryId;
        workspace.Draft.TerritoryName = string.IsNullOrWhiteSpace(workspace.Draft.TerritoryName) ?
                                            territoryId.ToString() :
                                            workspace.Draft.TerritoryName;
    }

    private static CustomizationEditorTerritoryStore CreateEmptyStore
    (
        uint territoryId
    )
    {
        var store = new CustomizationEditorTerritoryStore
        {
            TerritoryID   = territoryId,
            TerritoryKey  = territoryId.ToString(),
            TerritoryName = territoryId.ToString()
        };
        return store;
    }

    private FileInfo GetLegacyPath
    (
        uint territoryId
    ) =>
        new(Path.Combine(rootDirectory.FullName, $"{territoryId:D4}.draft.json"));

    private static string CreateWorkspaceId() =>
        Convert.ToHexString(Guid.NewGuid().ToByteArray());
}
