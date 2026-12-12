using System.Text.Json;
using System.Text.Json.Serialization;

namespace vnavmesh.Build.Custom.Editor;

internal static class CustomizationDraftExporter
{
    private static readonly JsonSerializerOptions Options = new()
    {
        IncludeFields            = true,
        WriteIndented            = true,
        IgnoreReadOnlyProperties = true,
        DefaultIgnoreCondition   = JsonIgnoreCondition.WhenWritingNull
    };

    public static CustomizationDraftExportResult Export(CustomizationDraft draft, DirectoryInfo outputDirectory)
    {
        var className = $"Z{draft.TerritoryID:D4}TerritoryEditorDraft";
        var source = $$""""
                       using System.Text.Json;
                       using vnavmesh.Build.Custom.Abstractions;
                       using vnavmesh.Build.Custom.Attributes;
                       using vnavmesh.Build.Custom.Editor;

                       namespace vnavmesh.Build.Custom.Implementations.Territory.Generated;

                       [CustomizationTerritory({{draft.TerritoryID}})]
                       internal sealed class {{className}}() : CustomizationDraftCustomization(new NavmeshCustomization(), ReadDraft())
                       {
                           private static CustomizationDraft ReadDraft() =>
                               JsonSerializer.Deserialize<CustomizationDraft>(Source, new JsonSerializerOptions
                               {
                                   IncludeFields = true
                               })!;

                           private const string Source = """
                       {{JsonSerializer.Serialize(draft, Options)}}
                       """;
                       }

                       """";

        outputDirectory.Create();
        var file = new FileInfo(Path.Combine(outputDirectory.FullName, $"{className}.generated.cs"));
        File.WriteAllText(file.FullName, source.ReplaceLineEndings("\n"));
        return new(file, className, draft.ComputeVersion(), draft.ComputeContentHash());
    }
}
