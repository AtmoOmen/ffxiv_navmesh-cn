using System.Diagnostics;
using vnavmesh.Core.Build;

namespace vnavmesh.Tests;

public sealed class OfflineNavmeshBaselineTests
{
    [Fact]
    public void OptionalCacheLoadsForOfflineReplay()
    {
        var path = Environment.GetEnvironmentVariable("VNAVMESH_BASELINE_FILE");
        if (string.IsNullOrWhiteSpace(path)
            || !File.Exists(path))
            return;

        using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
        using var reader = new BinaryReader(stream);
        var timer = Stopwatch.StartNew();
        var header = ReadCacheIdentity(reader);
        stream.Position = 0;
        var result = Navmesh.Deserialize(reader, header.CustomizationVersion, header.BuildSignature);
        result.Navmesh.PrepareForQueries();
        timer.Stop();

        Assert.True(result.Navmesh.Mesh.GetMaxTiles() > 0);
        Assert.True(timer.Elapsed >= TimeSpan.Zero);
    }

    private static (int CustomizationVersion, string BuildSignature) ReadCacheIdentity
    (
        BinaryReader reader
    )
    {
        reader.ReadUInt32();
        reader.ReadUInt32();
        var customizationVersion = reader.ReadInt32();
        var buildSignature       = reader.ReadString();
        return (customizationVersion, buildSignature);
    }
}
