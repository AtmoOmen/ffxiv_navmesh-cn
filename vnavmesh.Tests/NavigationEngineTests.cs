using System.Numerics;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Enums;
using vnavmesh.Core.Build.Models;
using vnavmesh.Core.Geometry;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Core.Navigation.Planning;

namespace vnavmesh.Tests;

public sealed class NavigationEngineTests
{
    [Fact]
    public void GroundAndFlightPlansReachTheTarget()
    {
        var settings = new NavmeshSettings
        {
            Flyable                = true,
            CustomizationVersion   = 1,
            VolumeCellSize         = 4f,
            VolumeCellHeight       = 4f,
            VolumeVerticalPadding  = 16f
        };
        var builder = new NavmeshBuilder(CreateOpenGround(), settings);
        builder.Build();
        builder.Navmesh.PrepareForQueries();

        var planner = new RoutePlanner(builder.Navmesh, new NavigationOptions());
        var from = new Vector3(-4f, 0.5f, -4f);
        var to   = new Vector3(4f, 0.5f, 4f);

        var ground = planner.Postprocess(planner.PlanMeshPathDetailed(from, to, 0, CancellationToken.None), CancellationToken.None);
        Assert.Equal(PathfindStatus.Complete, ground.Status);
        Assert.True(ground.Waypoints.Count >= 2);

        var flight = planner.Postprocess(planner.PlanVolumePathDetailed(from, to, CancellationToken.None), CancellationToken.None);
        Assert.True(flight.Succeeded);
        Assert.True(flight.Waypoints.Count >= 2);
    }

    [Fact]
    public void SpatialIndexesSeeTheOpenGround()
    {
        var settings = new NavmeshSettings
        {
            Flyable               = true,
            CustomizationVersion  = 1,
            VolumeCellSize        = 4f,
            VolumeCellHeight      = 4f,
            VolumeVerticalPadding = 16f
        };
        var builder = new NavmeshBuilder(CreateOpenGround(), settings);
        builder.Build();
        builder.Navmesh.PrepareForQueries();

        var planner = new RoutePlanner(builder.Navmesh, new NavigationOptions());
        Assert.True(planner.GroundSpatial.IsPointOnMesh(new Vector3(-4f, 0.5f, -4f)));
        Assert.False(planner.GroundSpatial.IsPointOnMesh(new Vector3(80f, 0.5f, 80f)));

        var floor = planner.GroundSpatial.FindPointOnFloor(new Vector3(-4f, 2f, -4f));
        Assert.NotNull(floor);
        Assert.InRange(floor.Value.Y, -0.5f, 0.5f);

        var volume = planner.VolumeQuery;
        Assert.NotNull(volume);
        var first  = volume.Volume.FindLeafVoxel(new Vector3(-4f, 4f, -4f));
        var second = volume.Volume.FindLeafVoxel(new Vector3(4f, 4f, 4f));
        Assert.True(first.empty);
        Assert.True(second.empty);
        Assert.True(volume.Topology.IsConnected(first.voxel, second.voxel));
    }

    private static BuildScene CreateOpenGround()
    {
        var part = new MeshPart
        {
            Vertices =
            [
                new(-12f, 0f, -12f),
                new(12f, 0f, -12f),
                new(12f, 0f, 12f),
                new(-12f, 0f, 12f)
            ],
            Primitives =
            [
                new(0, 2, 1, PrimitiveFlags.None),
                new(0, 3, 2, PrimitiveFlags.None)
            ],
            LocalBounds = new(new(-12f, 0f, -12f), new(12f, 0f, 12f))
        };
        var mesh = new Mesh
        {
            MeshType    = MeshType.Terrain,
            LocalBounds = part.LocalBounds
        };
        mesh.Parts.Add(part);
        mesh.Instances.Add(new(1, Matrix4x3.Identity, part.LocalBounds, 0, PrimitiveFlags.None, PrimitiveFlags.None));

        var scene = new BuildScene();
        scene.Meshes.Add("open-ground", mesh);
        return scene;
    }
}
