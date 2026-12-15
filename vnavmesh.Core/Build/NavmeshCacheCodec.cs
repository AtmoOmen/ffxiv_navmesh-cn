using System.Buffers;
using System.Buffers.Binary;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using DotRecast.Detour;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Utils;
using ZstdSharp;

namespace vnavmesh.Core.Build;

internal static class NavmeshCacheCodec
{
    private const int ZSTD_COMPRESSION_LEVEL = 2;
    private const int VOLUME_CHUNK_RAW_BYTES = 512 * 1024;
    private const int MESH_HEADER_BYTES      = (15 * sizeof(int)) + (10 * sizeof(float));

    private const int VOLUME_TARGET_L0           = 0;
    private const int VOLUME_TARGET_L1           = 1;
    private const int VOLUME_TARGET_L2           = 2;
    private const int VOLUME_TARGET_SURFACE_TOPS = 3;

    private readonly record struct MeshTileChunkEntry
    (
        long TileRef,
        long Offset,
        int  CompressedBytes,
        int  UncompressedBytes
    );

    private readonly record struct VolumeChunkEntry
    (
        long Offset,
        int  CompressedBytes,
        int  UncompressedBytes,
        int  TargetArray,
        int  TargetByteOffset
    );

    private readonly record struct CompressedChunk
    (
        byte[] Data,
        int    CompressedBytes,
        int    UncompressedBytes,
        long   TileRef,
        int    TargetArray,
        int    TargetByteOffset
    );

    public static Navmesh.CacheTelemetry Serialize
    (
        BinaryWriter writer,
        Navmesh      navmesh
    )
    {
        EnsureLittleEndian();

        var meshTimer   = StopWatchTimer.Create();
        var mesh        = navmesh.Mesh;
        var meshParams  = mesh.GetParams();
        var maxVerts    = mesh.GetMaxVertsPerPoly();
        var maxTiles    = mesh.GetMaxTiles();
        var activeTiles = new List<(long TileRef, DtMeshData Data)>(maxTiles);

        for (var i = 0; i < maxTiles; ++i)
        {
            var tile = mesh.GetTile(i);
            if (tile?.data?.header == null)
                continue;

            activeTiles.Add((mesh.GetTileRef(tile), tile.data));
        }

        var meshChunks             = new CompressedChunk[activeTiles.Count];
        var meshCompressedTotal    = 0L;
        var meshUncompressedTotal  = 0L;
        var compressionConcurrency = Math.Clamp(Environment.ProcessorCount, 1, 8);

        Parallel.For
        (
            0,
            activeTiles.Count,
            new ParallelOptions { MaxDegreeOfParallelism = compressionConcurrency },
            () => new Compressor(ZSTD_COMPRESSION_LEVEL),
            (i, _, compressor) =>
            {
                var (tileRef, data) = activeTiles[i];
                var rawSize   = MeasureMeshTileBytes(data);
                var rawBuffer = ArrayPool<byte>.Shared.Rent(rawSize);

                try
                {
                    WriteMeshTile(rawBuffer.AsSpan(0, rawSize), data);
                    var compressed = CompressChunk(compressor, rawBuffer.AsSpan(0, rawSize));
                    meshChunks[i] = new(compressed, compressed.Length, rawSize, tileRef, 0, 0);
                }
                finally
                {
                    ArrayPool<byte>.Shared.Return(rawBuffer);
                }

                return compressor;
            },
            compressor => compressor.Dispose()
        );

        foreach (var chunk in meshChunks)
        {
            meshCompressedTotal   += chunk.CompressedBytes;
            meshUncompressedTotal += chunk.UncompressedBytes;
        }

        var meshDuration = meshTimer.Value();
        var volTimer     = StopWatchTimer.Create();
        var volume       = navmesh.Volume;

        volume?.EnsureMaterialized();

        var volumeSliceSpecs = new List<(int TargetArray, int TargetByteOffset, int Length)>();

        if (volume != null)
        {
            AddSliceSpecs(volumeSliceSpecs, VOLUME_TARGET_L0,           volume.L0Cells.Length     * sizeof(int));
            AddSliceSpecs(volumeSliceSpecs, VOLUME_TARGET_L1,           volume.L1Cells.Length     * sizeof(int));
            AddSliceSpecs(volumeSliceSpecs, VOLUME_TARGET_L2,           volume.L2Bits.Length      * sizeof(ulong));
            AddSliceSpecs(volumeSliceSpecs, VOLUME_TARGET_SURFACE_TOPS, volume.SurfaceTops.Length * Unsafe.SizeOf<VolumeSurfaceTop>());
        }

        var volumeChunks            = new CompressedChunk[volumeSliceSpecs.Count];
        var volumeCompressedTotal   = 0L;
        var volumeUncompressedTotal = 0L;

        if (volume                 != null &&
            volumeSliceSpecs.Count > 0)
        {
            Parallel.For
            (
                0,
                volumeSliceSpecs.Count,
                new ParallelOptions { MaxDegreeOfParallelism = compressionConcurrency },
                () => new Compressor(ZSTD_COMPRESSION_LEVEL),
                (i, _, compressor) =>
                {
                    var (targetArray, targetByteOffset, length) = volumeSliceSpecs[i];
                    var sourceBytes = GetVolumeArrayBytes(volume, targetArray).Slice(targetByteOffset, length);
                    var compressed  = CompressChunk(compressor, sourceBytes);
                    volumeChunks[i] = new(compressed, compressed.Length, length, 0, targetArray, targetByteOffset);
                    return compressor;
                },
                compressor => compressor.Dispose()
            );

            foreach (var chunk in volumeChunks)
            {
                volumeCompressedTotal   += chunk.CompressedBytes;
                volumeUncompressedTotal += chunk.UncompressedBytes;
            }
        }

        var volumeDuration = volTimer.Value();

        writer.Write(Navmesh.MAGIC);
        writer.Write(Navmesh.VERSION);
        writer.Write(navmesh.CustomizationVersion);
        writer.Write(navmesh.BuildSignature);
        writer.Write(navmesh.CustomizationApplied);
        writer.Write(volume != null);

        writer.Write(meshParams.orig.X);
        writer.Write(meshParams.orig.Y);
        writer.Write(meshParams.orig.Z);
        writer.Write(meshParams.tileWidth);
        writer.Write(meshParams.tileHeight);
        writer.Write(meshParams.maxTiles);
        writer.Write(meshParams.maxPolys);
        writer.Write(maxVerts);
        writer.Write(meshChunks.Length);

        if (volume != null)
        {
            for (var level = 0; level < 3; ++level)
            {
                writer.Write(volume.Levels[level].NumCellsX);
                writer.Write(volume.Levels[level].NumCellsY);
                writer.Write(volume.Levels[level].NumCellsZ);
            }

            WriteVector3(writer, volume.BoundsMin);
            WriteVector3(writer, volume.BoundsMax);
            writer.Write(volume.L0Cells.Length);
            writer.Write(volume.L1Cells.Length);
            writer.Write(volume.L2Bits.Length);
            writer.Write(volume.SurfaceTops.Length);
            writer.Write(volumeChunks.Length);
        }

        const int MESH_ENTRY_SIZE   = sizeof(long) + sizeof(long) + sizeof(int) + sizeof(int);
        const int VOLUME_ENTRY_SIZE = sizeof(long) + sizeof(int)  + sizeof(int) + sizeof(int) + sizeof(int);

        var payloadCursor = writer.BaseStream.Position                    +
                            ((long)meshChunks.Length   * MESH_ENTRY_SIZE) +
                            ((long)volumeChunks.Length * VOLUME_ENTRY_SIZE);

        foreach (var chunk in meshChunks)
        {
            writer.Write(chunk.TileRef);
            writer.Write(payloadCursor);
            writer.Write(chunk.CompressedBytes);
            writer.Write(chunk.UncompressedBytes);
            payloadCursor += chunk.CompressedBytes;
        }

        foreach (var chunk in volumeChunks)
        {
            writer.Write(payloadCursor);
            writer.Write(chunk.CompressedBytes);
            writer.Write(chunk.UncompressedBytes);
            writer.Write(chunk.TargetArray);
            writer.Write(chunk.TargetByteOffset);
            payloadCursor += chunk.CompressedBytes;
        }

        foreach (var chunk in meshChunks)
            writer.BaseStream.Write(chunk.Data, 0, chunk.CompressedBytes);

        foreach (var chunk in volumeChunks)
            writer.BaseStream.Write(chunk.Data, 0, chunk.CompressedBytes);

        var meshTelemetry   = new Navmesh.CacheSegmentTelemetry(Navmesh.CacheSegmentKind.Mesh,   meshCompressedTotal,   meshUncompressedTotal,   meshDuration);
        var volumeTelemetry = new Navmesh.CacheSegmentTelemetry(Navmesh.CacheSegmentKind.Volume, volumeCompressedTotal, volumeUncompressedTotal, volumeDuration);
        return new(meshTelemetry, volumeTelemetry);
    }

    public static Navmesh.DeserializeResult Deserialize
    (
        BinaryReader      reader,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        CancellationToken volumeLoadCancel = default
    )
    {
        EnsureLittleEndian();

        var magic   = reader.ReadUInt32();
        var version = reader.ReadUInt32();
        if (magic   != Navmesh.MAGIC ||
            version != Navmesh.VERSION)
            throw new Exception("缓存头无效");

        var customizationVersion = reader.ReadInt32();
        if (customizationVersion != expectedCustomizationVersion)
            throw new Exception("缓存定制版本已过期");

        var buildSignature = reader.ReadString();
        if (buildSignature != expectedBuildSignature)
            throw new Exception("缓存构建签名已过期");

        var customizationApplied = reader.ReadBoolean();
        var hasVolume            = reader.ReadBoolean();

        var meshTimer = StopWatchTimer.Create();
        var meshParams = new DtNavMeshParams
        {
            orig       = new(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle()),
            tileWidth  = reader.ReadSingle(),
            tileHeight = reader.ReadSingle(),
            maxTiles   = reader.ReadInt32(),
            maxPolys   = reader.ReadInt32()
        };
        var maxVertsPerPoly = reader.ReadInt32();
        var meshChunkCount  = reader.ReadInt32();

        if (maxVertsPerPoly is <= 0 or > DtPoly.MAX_VERTS)
            throw new Exception($"缓存多边形顶点数无效: {maxVertsPerPoly}");

        if (meshChunkCount < 0)
            throw new Exception($"缓存网格块数量无效: {meshChunkCount}");

        VoxelMap? volume           = null;
        var       l0Count          = 0;
        var       l1Count          = 0;
        var       l2WordCount      = 0;
        var       surfaceTopCount  = 0;
        var       volumeChunkCount = 0;

        if (hasVolume)
        {
            var tilesPerLevel = new (int X, int Y, int Z)[3];

            for (var level = 0; level < 3; ++level)
            {
                tilesPerLevel[level] = (reader.ReadInt32(), reader.ReadInt32(), reader.ReadInt32());
            }

            var boundsMin = ReadVector3(reader);
            var boundsMax = ReadVector3(reader);
            l0Count          = reader.ReadInt32();
            l1Count          = reader.ReadInt32();
            l2WordCount      = reader.ReadInt32();
            surfaceTopCount  = reader.ReadInt32();
            volumeChunkCount = reader.ReadInt32();
            volume           = new(boundsMin, boundsMax, tilesPerLevel);
        }

        var meshEntries = new MeshTileChunkEntry[meshChunkCount];

        for (var i = 0; i < meshChunkCount; ++i)
        {
            meshEntries[i] = new
            (
                reader.ReadInt64(),
                reader.ReadInt64(),
                reader.ReadInt32(),
                reader.ReadInt32()
            );
        }

        var volumeEntries = new VolumeChunkEntry[volumeChunkCount];

        for (var i = 0; i < volumeChunkCount; ++i)
        {
            volumeEntries[i] = new
            (
                reader.ReadInt64(),
                reader.ReadInt32(),
                reader.ReadInt32(),
                reader.ReadInt32(),
                reader.ReadInt32()
            );
        }

        var source                = reader.BaseStream;
        var meshCompressedTotal   = 0L;
        var meshUncompressedTotal = 0L;

        foreach (var entry in meshEntries)
        {
            meshCompressedTotal   += entry.CompressedBytes;
            meshUncompressedTotal += entry.UncompressedBytes;
        }

        var mesh = new DtNavMesh();
        mesh.Init(meshParams, maxVertsPerPoly);

        if (meshEntries.Length > 0)
        {
            var meshBlockStart = meshEntries[0].Offset;
            var meshBlockLen   = checked((int)meshCompressedTotal);
            var compressedPool = ArrayPool<byte>.Shared.Rent(meshBlockLen);

            try
            {
                source.Position = meshBlockStart;
                source.ReadExactly(compressedPool.AsSpan(0, meshBlockLen));

                var decodedTiles = new DtMeshData[meshEntries.Length];
                var concurrency  = Math.Clamp(Environment.ProcessorCount / 2, 1, 4);

                Parallel.For
                (
                    0,
                    meshEntries.Length,
                    new ParallelOptions { MaxDegreeOfParallelism = concurrency },
                    () => new Decompressor(),
                    (i, _, decompressor) =>
                    {
                        var entry       = meshEntries[i];
                        var localOffset = checked((int)(entry.Offset - meshBlockStart));
                        var rawBuffer   = ArrayPool<byte>.Shared.Rent(entry.UncompressedBytes);

                        try
                        {
                            DecompressChunk
                            (
                                decompressor,
                                compressedPool.AsSpan(localOffset, entry.CompressedBytes),
                                rawBuffer.AsSpan(0, entry.UncompressedBytes)
                            );
                            decodedTiles[i] = ReadMeshTile(rawBuffer.AsSpan(0, entry.UncompressedBytes));
                        }
                        finally
                        {
                            ArrayPool<byte>.Shared.Return(rawBuffer);
                        }

                        return decompressor;
                    },
                    decompressor => decompressor.Dispose()
                );

                for (var i = 0; i < decodedTiles.Length; ++i)
                    mesh.AddTile(decodedTiles[i], 0, meshEntries[i].TileRef, out _);
            }
            finally
            {
                ArrayPool<byte>.Shared.Return(compressedPool);
            }
        }

        var meshDuration = meshTimer.Value();
        var volTimer     = StopWatchTimer.Create();
        var volCompTotal = 0L;
        var volRawTotal  = 0L;

        if (volume != null)
        {
            foreach (var entry in volumeEntries)
            {
                volCompTotal += entry.CompressedBytes;
                volRawTotal  += entry.UncompressedBytes;
            }

            if (volumeEntries.Length == 0)
                volume.LoadFlatData(new int[l0Count], [], [], []);
            else
            {
                var volumeBlockStart = volumeEntries[0].Offset;
                var volumeBlockLen   = checked((int)volCompTotal);
                var compressedVolume = GC.AllocateUninitializedArray<byte>(volumeBlockLen);
                source.Position = volumeBlockStart;
                source.ReadExactly(compressedVolume);

                var capturedVolume   = volume;
                var capturedEntries  = volumeEntries;
                var capturedL0       = l0Count;
                var capturedL1       = l1Count;
                var capturedL2       = l2WordCount;
                var capturedSurfaces = surfaceTopCount;

                void MaterializeVolume(VoxelMap target)
                {
                    var l0       = GC.AllocateUninitializedArray<int>(capturedL0);
                    var l1       = GC.AllocateUninitializedArray<int>(capturedL1);
                    var l2       = GC.AllocateUninitializedArray<ulong>(capturedL2);
                    var surfaces = GC.AllocateUninitializedArray<VolumeSurfaceTop>(capturedSurfaces);
                    var workers  = Math.Clamp(Environment.ProcessorCount / 2, 1, 4);

                    Parallel.For
                    (
                        0,
                        capturedEntries.Length,
                        new ParallelOptions
                        {
                            MaxDegreeOfParallelism = workers,
                            CancellationToken      = volumeLoadCancel
                        },
                        () => new Decompressor(),
                        (i, _, decompressor) =>
                        {
                            var entry       = capturedEntries[i];
                            var localOffset = checked((int)(entry.Offset - volumeBlockStart));
                            var src         = compressedVolume.AsSpan(localOffset, entry.CompressedBytes);
                            var dst         = GetTargetSlice(entry.TargetArray, l0, l1, l2, surfaces).Slice(entry.TargetByteOffset, entry.UncompressedBytes);
                            DecompressChunk(decompressor, src, dst);
                            return decompressor;
                        },
                        decompressor => decompressor.Dispose()
                    );

                    target.LoadFlatData(l0, l1, l2, surfaces);
                }

                capturedVolume.SetDeferredLoader(MaterializeVolume);

                if (volumeLoadCancel.CanBeCanceled)
                {
                    var bgTask = Task.Run
                    (
                        () =>
                        {
                            if (volumeLoadCancel.IsCancellationRequested)
                                return;

                            MaterializeVolume(capturedVolume);
                        },
                        volumeLoadCancel
                    );
                    capturedVolume.SetBackgroundLoadTask(bgTask);
                }
            }
        }

        var volumeDuration  = volTimer.Value();
        var meshTelemetry   = new Navmesh.CacheSegmentTelemetry(Navmesh.CacheSegmentKind.Mesh,   meshCompressedTotal, meshUncompressedTotal, meshDuration);
        var volumeTelemetry = new Navmesh.CacheSegmentTelemetry(Navmesh.CacheSegmentKind.Volume, volCompTotal,        volRawTotal,           volumeDuration);
        var navmesh         = new Navmesh(customizationVersion, buildSignature, customizationApplied, mesh, volume);
        return new(navmesh, new(meshTelemetry, volumeTelemetry), false);
    }

    private static int MeasureMeshTileBytes
    (
        DtMeshData data
    )
    {
        var header = data.header;
        return MESH_HEADER_BYTES                                        +
               (header.vertCount       * 3 * sizeof(float))             +
               (header.polyCount       * Unsafe.SizeOf<DtPoly>())       +
               (header.detailMeshCount * Unsafe.SizeOf<DtPolyDetail>()) +
               (header.detailVertCount * 3 * sizeof(float))             +
               (header.detailTriCount  * 4)                             +
               (header.bvNodeCount     * Unsafe.SizeOf<DtBVNode>())     +
               (header.offMeshConCount * Unsafe.SizeOf<DtOffMeshConnection>());
    }

    private static void WriteMeshTile
    (
        Span<byte> dst,
        DtMeshData data
    )
    {
        var h      = data.header;
        var offset = 0;

        WriteInt32(dst, ref offset, h.magic);
        WriteInt32(dst, ref offset, h.version);
        WriteInt32(dst, ref offset, h.x);
        WriteInt32(dst, ref offset, h.y);
        WriteInt32(dst, ref offset, h.layer);
        WriteInt32(dst, ref offset, h.userId);
        WriteInt32(dst, ref offset, h.polyCount);
        WriteInt32(dst, ref offset, h.vertCount);
        WriteInt32(dst, ref offset, h.maxLinkCount);
        WriteInt32(dst, ref offset, h.detailMeshCount);
        WriteInt32(dst, ref offset, h.detailVertCount);
        WriteInt32(dst, ref offset, h.detailTriCount);
        WriteInt32(dst, ref offset, h.bvNodeCount);
        WriteInt32(dst, ref offset, h.offMeshConCount);
        WriteInt32(dst, ref offset, h.offMeshBase);
        WriteSingle(dst, ref offset, h.walkableHeight);
        WriteSingle(dst, ref offset, h.walkableRadius);
        WriteSingle(dst, ref offset, h.walkableClimb);
        WriteSingle(dst, ref offset, h.bmin.X);
        WriteSingle(dst, ref offset, h.bmin.Y);
        WriteSingle(dst, ref offset, h.bmin.Z);
        WriteSingle(dst, ref offset, h.bmax.X);
        WriteSingle(dst, ref offset, h.bmax.Y);
        WriteSingle(dst, ref offset, h.bmax.Z);
        WriteSingle(dst, ref offset, h.bvQuantFactor);

        WriteStructSpan(dst, ref offset, data.verts.AsSpan(0, h.vertCount * 3));
        WriteStructSpan(dst, ref offset, data.polys.AsSpan(0, h.polyCount));
        WriteStructSpan(dst, ref offset, data.detailMeshes.AsSpan(0, h.detailMeshCount));
        WriteStructSpan(dst, ref offset, data.detailVerts.AsSpan(0, h.detailVertCount * 3));
        WriteStructSpan(dst, ref offset, data.detailTris.AsSpan(0, h.detailTriCount   * 4));

        if (h.bvNodeCount > 0 &&
            data.bvTree   != null)
            WriteStructSpan(dst, ref offset, data.bvTree.AsSpan(0, h.bvNodeCount));

        if (h.offMeshConCount > 0 &&
            data.offMeshCons  != null)
            WriteStructSpan(dst, ref offset, data.offMeshCons.AsSpan(0, h.offMeshConCount));

        if (offset != dst.Length)
            throw new InvalidOperationException($"网格瓦片写入字节数不匹配: 期望 {dst.Length}, 实际 {offset}");
    }

    private static DtMeshData ReadMeshTile
    (
        ReadOnlySpan<byte> src
    )
    {
        var offset = 0;
        var h = new DtMeshHeader
        {
            magic           = ReadInt32(src, ref offset),
            version         = ReadInt32(src, ref offset),
            x               = ReadInt32(src, ref offset),
            y               = ReadInt32(src, ref offset),
            layer           = ReadInt32(src, ref offset),
            userId          = ReadInt32(src, ref offset),
            polyCount       = ReadInt32(src, ref offset),
            vertCount       = ReadInt32(src, ref offset),
            maxLinkCount    = ReadInt32(src, ref offset),
            detailMeshCount = ReadInt32(src, ref offset),
            detailVertCount = ReadInt32(src, ref offset),
            detailTriCount  = ReadInt32(src, ref offset),
            bvNodeCount     = ReadInt32(src, ref offset),
            offMeshConCount = ReadInt32(src, ref offset),
            offMeshBase     = ReadInt32(src, ref offset),
            walkableHeight  = ReadSingle(src, ref offset),
            walkableRadius  = ReadSingle(src, ref offset),
            walkableClimb   = ReadSingle(src, ref offset),
            bmin            = new(ReadSingle(src, ref offset), ReadSingle(src, ref offset), ReadSingle(src, ref offset)),
            bmax            = new(ReadSingle(src, ref offset), ReadSingle(src, ref offset), ReadSingle(src, ref offset)),
            bvQuantFactor   = ReadSingle(src, ref offset)
        };

        var verts        = ReadStructArray<float>(src, ref offset, h.vertCount * 3);
        var polys        = ReadStructArray<DtPoly>(src, ref offset, h.polyCount);
        var detailMeshes = ReadStructArray<DtPolyDetail>(src, ref offset, h.detailMeshCount);
        var detailVerts  = ReadStructArray<float>(src, ref offset, h.detailVertCount * 3);
        var detailTris   = ReadStructArray<byte>(src, ref offset, h.detailTriCount   * 4);
        var bvTree       = ReadStructArray<DtBVNode>(src, ref offset, h.bvNodeCount);
        var offMeshCons  = ReadStructArray<DtOffMeshConnection>(src, ref offset, h.offMeshConCount);

        return new()
        {
            header       = h,
            verts        = verts,
            polys        = polys,
            detailMeshes = detailMeshes,
            detailVerts  = detailVerts,
            detailTris   = detailTris,
            bvTree       = bvTree,
            offMeshCons  = offMeshCons
        };
    }

    private static byte[] CompressChunk
    (
        Compressor         compressor,
        ReadOnlySpan<byte> input
    )
    {
        var maxBound = Compressor.GetCompressBound(input.Length);
        var rented   = ArrayPool<byte>.Shared.Rent(maxBound);

        try
        {
            var written = compressor.Wrap(input, rented);
            var result  = GC.AllocateUninitializedArray<byte>(written);
            Buffer.BlockCopy(rented, 0, result, 0, written);
            return result;
        }
        finally
        {
            ArrayPool<byte>.Shared.Return(rented);
        }
    }

    private static void DecompressChunk
    (
        Decompressor       decompressor,
        ReadOnlySpan<byte> compressed,
        Span<byte>         destination
    )
    {
        var written = decompressor.Unwrap(compressed, destination);
        if (written != destination.Length)
            throw new InvalidOperationException($"Zstd 块解压字节数不匹配: 期望 {destination.Length}, 实际 {written}");
    }

    private static void AddSliceSpecs
    (
        List<(int TargetArray, int TargetByteOffset, int Length)> specs,
        int                                                       targetArray,
        int                                                       totalBytes
    )
    {
        var offset = 0;

        while (offset < totalBytes)
        {
            var length = Math.Min(VOLUME_CHUNK_RAW_BYTES, totalBytes - offset);
            specs.Add((targetArray, offset, length));
            offset += length;
        }
    }

    private static ReadOnlySpan<byte> GetVolumeArrayBytes
    (
        VoxelMap volume,
        int      targetArray
    ) => targetArray switch
    {
        VOLUME_TARGET_L0           => MemoryMarshal.AsBytes(volume.L0Cells.AsSpan()),
        VOLUME_TARGET_L1           => MemoryMarshal.AsBytes(volume.L1Cells.AsSpan()),
        VOLUME_TARGET_L2           => MemoryMarshal.AsBytes(volume.L2Bits.AsSpan()),
        VOLUME_TARGET_SURFACE_TOPS => MemoryMarshal.AsBytes(volume.SurfaceTops.AsSpan()),
        _                          => throw new ArgumentOutOfRangeException(nameof(targetArray))
    };

    private static Span<byte> GetTargetSlice
    (
        int                targetArray,
        int[]              l0,
        int[]              l1,
        ulong[]            l2,
        VolumeSurfaceTop[] surfaces
    ) => targetArray switch
    {
        VOLUME_TARGET_L0           => MemoryMarshal.AsBytes(l0.AsSpan()),
        VOLUME_TARGET_L1           => MemoryMarshal.AsBytes(l1.AsSpan()),
        VOLUME_TARGET_L2           => MemoryMarshal.AsBytes(l2.AsSpan()),
        VOLUME_TARGET_SURFACE_TOPS => MemoryMarshal.AsBytes(surfaces.AsSpan()),
        _                          => throw new ArgumentOutOfRangeException(nameof(targetArray))
    };

    private static void WriteStructSpan<T>
    (
        Span<byte>      dst,
        ref int         offset,
        ReadOnlySpan<T> data
    ) where T : unmanaged
    {
        if (data.IsEmpty)
            return;

        var bytes = MemoryMarshal.AsBytes(data);
        bytes.CopyTo(dst.Slice(offset, bytes.Length));
        offset += bytes.Length;
    }

    private static T[] ReadStructArray<T>
    (
        ReadOnlySpan<byte> src,
        ref int            offset,
        int                count
    ) where T : unmanaged
    {
        if (count == 0)
            return [];

        var result = GC.AllocateUninitializedArray<T>(count);
        var bytes  = MemoryMarshal.AsBytes(result.AsSpan());
        src.Slice(offset, bytes.Length).CopyTo(bytes);
        offset += bytes.Length;
        return result;
    }

    private static void WriteInt32
    (
        Span<byte> dst,
        ref int    offset,
        int        value
    )
    {
        BinaryPrimitives.WriteInt32LittleEndian(dst.Slice(offset, sizeof(int)), value);
        offset += sizeof(int);
    }

    private static int ReadInt32
    (
        ReadOnlySpan<byte> src,
        ref int            offset
    )
    {
        var value = BinaryPrimitives.ReadInt32LittleEndian(src.Slice(offset, sizeof(int)));
        offset += sizeof(int);
        return value;
    }

    private static void WriteSingle
    (
        Span<byte> dst,
        ref int    offset,
        float      value
    )
    {
        BinaryPrimitives.WriteSingleLittleEndian(dst.Slice(offset, sizeof(float)), value);
        offset += sizeof(float);
    }

    private static float ReadSingle
    (
        ReadOnlySpan<byte> src,
        ref int            offset
    )
    {
        var value = BinaryPrimitives.ReadSingleLittleEndian(src.Slice(offset, sizeof(float)));
        offset += sizeof(float);
        return value;
    }

    private static void WriteVector3
    (
        BinaryWriter writer,
        Vector3      v
    )
    {
        writer.Write(v.X);
        writer.Write(v.Y);
        writer.Write(v.Z);
    }

    private static Vector3 ReadVector3
    (
        BinaryReader reader
    ) => new(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle());

    private static void EnsureLittleEndian()
    {
        if (!BitConverter.IsLittleEndian)
            throw new PlatformNotSupportedException("缓存格式仅支持小端架构");
    }
}
