using System.Numerics;
using vnavmesh.Core.Geometry;

namespace vnavmesh.Tests;

public sealed class GeometryTests
{
    [Fact]
    public void AabbRoundTripsThroughBinaryStream()
    {
        var bounds = new AABB(new(-1.5f, 2f, 3.25f), new(4f, 5.5f, 6f));

        using var stream = new MemoryStream();
        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true))
            bounds.Write(writer);

        stream.Position = 0;
        using var reader = new BinaryReader(stream, System.Text.Encoding.UTF8, true);
        var restored = AABB.Read(reader);

        Assert.Equal(bounds.Min, restored.Min);
        Assert.Equal(bounds.Max, restored.Max);
    }

    [Fact]
    public void AngleNormalizesOutsidePrincipalRange()
    {
        var wrapped = new Angle((3f * MathF.PI) + 0.5f).Normalized();

        Assert.InRange(wrapped.Rad, -MathF.PI, MathF.PI);
        Assert.Equal(0.5f - MathF.PI, wrapped.Rad, 0.00001f);
    }

    [Fact]
    public void MatrixTransformsCoordinate()
    {
        var transform = new Matrix4x3
        (
            new(2f, 0f, 0f),
            new(0f, 3f, 0f),
            new(0f, 0f, 4f),
            new(1f, 2f, 3f)
        );

        var result = transform.TransformCoordinate(new Vector3(1f, 1f, 1f));

        Assert.Equal(new Vector3(3f, 5f, 7f), result);
        Assert.Equal(new Vector3(1f, 2f, 3f), Matrix4x3.Identity.TransformCoordinate(new Vector3(1f, 2f, 3f)));
    }
}
