using vnavmesh.Build.Custom.Abstractions;
using vnavmesh.Build.Scene;

namespace vnavmesh.Build.Custom;

public sealed class DefaultNavmeshCustomizationSource : INavmeshCustomizationSource
{
    public NavmeshCustomization ResolveForScene
    (
        SceneDefinition scene
    ) =>
        NavmeshCustomizationRegistry.GetForScene(scene);
}
