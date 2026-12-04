using vnavmesh.Build.Scene;

namespace vnavmesh.Build.Custom.Abstractions;

public interface INavmeshCustomizationSource
{
    NavmeshCustomization ResolveForScene
    (
        SceneDefinition scene
    );
}
