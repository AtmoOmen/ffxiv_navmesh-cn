using System.Numerics;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Build.Ground.Models;
using vnavmesh.Core.Build.Models;

namespace vnavmesh.Core.Build;

public record Navmesh
{
    public const uint MAGIC   = 0x444D564E; // 'NVMD'
    public const uint VERSION = 60;         // v2 扁平化分块 Zstd 容器格式

    public int       CustomizationVersion { get; init; }
    public string    BuildSignature       { get; init; }
    public bool      CustomizationApplied { get; init; }
    public VoxelMap? Volume               { get; init; }

    private          DtNavMesh?         mesh;
    private          Action<DtNavMesh>? deferredMeshMutator;
    private readonly Lock               meshMutationLock = new();

    public DtNavMesh Mesh
    {
        get
        {
            EnsureMeshMaterialized();
            return mesh ?? throw new InvalidOperationException("地面导航网格尚未就绪");
        }
        init => mesh = value;
    }

    public Navmesh
    (
        int       customizationVersion,
        string    buildSignature,
        bool      customizationApplied,
        DtNavMesh mesh,
        VoxelMap? volume
    )
    {
        CustomizationVersion = customizationVersion;
        BuildSignature       = buildSignature;
        CustomizationApplied = customizationApplied;
        this.mesh            = mesh;
        Volume               = volume;
    }

    public int GeneratedClimbDownLinkCount { get; set; }
    public int GeneratedEdgeJumpLinkCount  { get; set; }

    public void PrepareForQueries()
    {
        EnsureMeshMaterialized();
        Volume?.EnsureMaterialized();
    }

    public bool HasHeuristicSensitiveOffMeshLinks
    {
        get
        {
            foreach (var link in offMeshLinksByPolyRef.Values)
            {
                var profile = NavmeshLinkTraversalProfiles.Resolve(link.Kind, link.TraversalProfile);
                if (profile.DistanceScale == 0f)
                    return true;
            }

            EnsureMeshMaterialized();
            if (mesh == null)
                return false;

            for (var tileIndex = 0; tileIndex < mesh.GetMaxTiles(); ++tileIndex)
            {
                var tile = mesh.GetTile(tileIndex);
                if (tile?.data?.header == null)
                    continue;

                for (var polyIndex = tile.data.header.offMeshBase; polyIndex < tile.data.header.polyCount; ++polyIndex)
                {
                    var area = (NavmeshArea)tile.data.polys[polyIndex].GetArea();
                    if (area is NavmeshArea.Teleport or NavmeshArea.ClientPath)
                        return true;
                }
            }

            return false;
        }
    }

    public readonly List<NavmeshLink> Links = [];

    private readonly Dictionary<long, NavmeshLink> offMeshLinksByPolyRef = [];

    public static DeserializeResult Deserialize
    (
        BinaryReader      reader,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        CancellationToken volumeLoadCancel = default
    ) =>
        NavmeshCacheCodec.Deserialize(reader, expectedCustomizationVersion, expectedBuildSignature, volumeLoadCancel);

    public CacheTelemetry Serialize
    (
        BinaryWriter writer
    ) =>
        NavmeshCacheCodec.Serialize(writer, this);

    public void DeferMeshMutation
    (
        Action<DtNavMesh> mutator
    ) =>
        deferredMeshMutator += mutator;

    public void RegisterOffMeshLink
    (
        long        polyRef,
        NavmeshLink link,
        bool        includeInVisualization = false
    )
    {
        offMeshLinksByPolyRef[polyRef] = link;
        if (includeInVisualization)
            Links.Add(link);
    }

    public bool TryGetOffMeshLink
    (
        long            polyRef,
        out NavmeshLink link
    ) =>
        offMeshLinksByPolyRef.TryGetValue(polyRef, out link);

    public void RegisterBuildTimeOffMeshConnections
    (
        IReadOnlyList<OffMeshConnection> connections
    )
    {
        if (connections.Count == 0)
            return;

        EnsureMeshMaterialized();

        foreach (var connection in connections)
        {
            if (!TryFindMatchingOffMeshPolyRef(connection, out var polyRef))
                continue;

            RegisterOffMeshLink
            (
                polyRef,
                new
                (
                    connection.Start,
                    connection.End,
                    (NavmeshOffMeshKind)connection.Kind,
                    connection.Bidirectional,
                    connection.UserId,
                    connection.TraversalProfile
                )
            );
        }
    }

    internal void EnsureMeshMaterialized()
    {
        if (deferredMeshMutator == null)
            return;

        lock (meshMutationLock)
        {
            if (mesh == null)
                throw new InvalidOperationException("地面导航网格尚未就绪");

            if (deferredMeshMutator is not { } mutator)
                return;

            mutator(mesh);
            deferredMeshMutator = null;
        }
    }

    public void ReleaseRetainedState()
    {
        deferredMeshMutator = null;
        Volume?.ReleaseRetainedState();
        offMeshLinksByPolyRef.Clear();
        Links.Clear();
        Links.TrimExcess();
        mesh?.Release();
        mesh = null;
    }

    private bool TryFindMatchingOffMeshPolyRef
    (
        OffMeshConnection connection,
        out long          polyRef
    )
    {
        if (mesh == null)
            throw new InvalidOperationException("地面导航网格尚未就绪");

        for (var tileIndex = 0; tileIndex < mesh.GetMaxTiles(); ++tileIndex)
        {
            var tile = mesh.GetTile(tileIndex);
            if (tile?.data?.header    == null ||
                tile.data.offMeshCons == null)
                continue;

            for (var connectionIndex = 0; connectionIndex < tile.data.header.offMeshConCount; ++connectionIndex)
            {
                var offMeshConnection = tile.data.offMeshCons[connectionIndex];
                var poly              = tile.data.polys[offMeshConnection.poly];

                if ((NavmeshArea)poly.GetArea() != (NavmeshArea)connection.Area ||
                    poly.flags                  != connection.Flags             ||
                    offMeshConnection.userId    != connection.UserId            ||
                    offMeshConnection.flags     != 0 != connection.Bidirectional)
                    continue;

                if (!ApproximatelyEquals(offMeshConnection.pos[0], connection.Start) ||
                    !ApproximatelyEquals(offMeshConnection.pos[1], connection.End))
                    continue;

                polyRef = DtDetour.EncodePolyId(tile.salt, tile.index, offMeshConnection.poly);
                return true;
            }
        }

        polyRef = 0;
        return false;
    }

    private static bool ApproximatelyEquals
    (
        RcVec3f actual,
        Vector3 expected
    )
    {
        var dx = MathF.Abs(actual.X - expected.X);
        var dy = MathF.Abs(actual.Y - expected.Y);
        var dz = MathF.Abs(actual.Z - expected.Z);
        return dx <= 0.05f &&
               dy <= 0.05f &&
               dz <= 0.05f;
    }

    public enum CacheSegmentKind
    {
        Mesh   = 1,
        Volume = 2
    }

    public readonly record struct CacheSegmentTelemetry
    (
        CacheSegmentKind Kind,
        long             CompressedBytes,
        long             UncompressedBytes,
        TimeSpan         Duration
    );

    public readonly record struct CacheTelemetry
    (
        CacheSegmentTelemetry Mesh,
        CacheSegmentTelemetry Volume
    )
    {
        public long TotalCompressedBytes   => Mesh.CompressedBytes   + Volume.CompressedBytes;
        public long TotalUncompressedBytes => Mesh.UncompressedBytes + Volume.UncompressedBytes;
    }

    public readonly record struct DeserializeResult
    (
        Navmesh        Navmesh,
        CacheTelemetry Telemetry,
        bool           RequiresRewrite
    );
}
