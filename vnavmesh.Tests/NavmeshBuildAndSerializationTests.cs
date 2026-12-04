using System.Numerics;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Enums;
using vnavmesh.Core.Build.Models;
using vnavmesh.Core.Geometry;

namespace vnavmesh.Tests;

public sealed class NavmeshBuildAndSerializationTests
{
    [Fact]
    public void FlatGroundBuildsAndRoundTrips()
    {
        var settings = new NavmeshSettings
        {
            Flyable              = false,
            CustomizationVersion = 1
        };
        var builder = new NavmeshBuilder(CreateFlatGround(), settings);
        builder.Build();

        using var stream = new MemoryStream();
        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true))
            builder.Navmesh.Serialize(writer);

        stream.Position = 0;
        using var reader = new BinaryReader(stream, System.Text.Encoding.UTF8, true);
        var restored = Navmesh.Deserialize(reader, settings.CustomizationVersion, builder.Navmesh.BuildSignature).Navmesh;
        restored.PrepareForQueries();

        Assert.Equal(builder.Navmesh.BuildSignature, restored.BuildSignature);
        Assert.NotEqual(0, restored.Mesh.GetMaxTiles());
    }

    private static BuildScene CreateFlatGround()
    {
        var part = new MeshPart
        {
            Vertices =
            [
                new(-8f, 0f, -8f),
                new(8f, 0f, -8f),
                new(8f, 0f, 8f),
                new(-8f, 0f, 8f)
            ],
            Primitives =
            [
                new(0, 1, 2, PrimitiveFlags.None),
                new(0, 2, 3, PrimitiveFlags.None)
            ],
            LocalBounds = new(new(-8f, 0f, -8f), new(8f, 0f, 8f))
        };
        var mesh = new Mesh
        {
            MeshType    = MeshType.Terrain,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add
        (
            new
            (
                1,
                Matrix4x3.Identity,
                part.LocalBounds,
                0,
                PrimitiveFlags.None,
                PrimitiveFlags.None
            )
        );

        var scene = new BuildScene();
        scene.Meshes.Add("flat-ground", mesh);
        return scene;
    }
}
