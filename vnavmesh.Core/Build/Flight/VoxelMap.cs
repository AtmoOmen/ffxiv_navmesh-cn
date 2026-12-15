using System.Numerics;
using System.Runtime.CompilerServices;

namespace vnavmesh.Core.Build.Flight;

public sealed class VoxelMap
{
    public const int    CELL_EMPTY        = 0;
    public const int    CELL_SOLID        = -1;
    public const ushort INDEX_LEVEL_MASK  = 0xffff;
    public const int    INDEX_LEVEL_SHIFT = 16;
    public const ulong  INVALID_VOXEL     = ulong.MaxValue;

    public VolumeLevel[] Levels    { get; }
    public Vector3       BoundsMin { get; }
    public Vector3       BoundsMax { get; }

    public int L1CellsPerBlock { get; }
    public int L2CellsPerBlock { get; }
    public int L2WordsPerBlock { get; }

    public int L1BlockCount => L1Cells.Length / L1CellsPerBlock;
    public int L2BlockCount => L2Bits.Length  / L2WordsPerBlock;

    internal int[]              L0Cells     { get; private set; }
    internal int[]              L1Cells     { get; private set; } = [];
    internal ulong[]            L2Bits      { get; private set; } = [];
    internal VolumeSurfaceTop[] SurfaceTops { get; private set; } = [];

    private readonly int[] leafScaleX;
    private readonly int[] leafScaleY;
    private readonly int[] leafScaleZ;
    private readonly int   l2ShiftZ;
    private readonly int   l1ShiftZ;

    private readonly Lock              materializationLock = new();
    private          Task?             backgroundLoadTask;
    private          Action<VoxelMap>? deferredMaterializer;
    private volatile bool              isMaterialized = true;

    public VoxelMap
    (
        Vector3                 boundsMin,
        Vector3                 boundsMax,
        (int X, int Y, int Z)[] tilesPerLevel
    )
    {
        if (tilesPerLevel.Length != 3)
            throw new ArgumentException($"体素层级必须为 3 层，当前为 {tilesPerLevel.Length}", nameof(tilesPerLevel));

        BoundsMin = boundsMin;
        BoundsMax = boundsMax;
        Levels    = new VolumeLevel[3];

        var levelExtent = boundsMax - boundsMin;

        for (var i = 0; i < 3; ++i)
        {
            Levels[i]   = new(levelExtent, tilesPerLevel[i].X, tilesPerLevel[i].Y, tilesPerLevel[i].Z);
            levelExtent = Levels[i].CellSize;
        }

        L1CellsPerBlock = Levels[1].NumCellsTotal;
        L2CellsPerBlock = Levels[2].NumCellsTotal;
        L2WordsPerBlock = (L2CellsPerBlock + 63) >> 6;
        L0Cells         = new int[Levels[0].NumCellsTotal];

        leafScaleX = [Levels[1].NumCellsX * Levels[2].NumCellsX, Levels[2].NumCellsX, 1];
        leafScaleY = [Levels[1].NumCellsY * Levels[2].NumCellsY, Levels[2].NumCellsY, 1];
        leafScaleZ = [Levels[1].NumCellsZ * Levels[2].NumCellsZ, Levels[2].NumCellsZ, 1];

        l2ShiftZ = BitOperations.Log2((uint)Levels[2].NumCellsZ);
        l1ShiftZ = BitOperations.Log2((uint)Levels[1].NumCellsZ);
    }

    public static ulong EncodeIndex
    (
        ushort tileIndex,
        ulong  subIndex = INVALID_VOXEL
    ) =>
        (subIndex << INDEX_LEVEL_SHIFT) + tileIndex;

    public static ulong EncodeSubIndex
    (
        ulong  voxel,
        ushort tileIndex,
        int    level
    )
    {
        var shift = INDEX_LEVEL_SHIFT * level;
        voxel &= ~((ulong)INDEX_LEVEL_MASK << shift);
        voxel |= (ulong)tileIndex << shift;
        return voxel;
    }

    public static ushort DecodeIndex
    (
        ref ulong index
    )
    {
        var tileIndex = (ushort)(index & INDEX_LEVEL_MASK);
        index >>= INDEX_LEVEL_SHIFT;
        return tileIndex;
    }

    internal bool HasDeferredData => !isMaterialized;

    internal void SetDeferredLoader
    (
        Action<VoxelMap> materializer
    )
    {
        lock (materializationLock)
        {
            deferredMaterializer = materializer;
            backgroundLoadTask   = null;
            isMaterialized       = false;
        }
    }

    internal void SetBackgroundLoadTask
    (
        Task loadTask
    )
    {
        lock (materializationLock)
        {
            if (isMaterialized)
                return;

            backgroundLoadTask = loadTask;
        }
    }

    internal void LoadFlatData
    (
        int[]              newL0Cells,
        int[]              newL1Cells,
        ulong[]            newL2Bits,
        VolumeSurfaceTop[] newSurfaceTops
    )
    {
        if (newL0Cells.Length != Levels[0].NumCellsTotal)
            throw new InvalidOperationException($"L0 体素数组长度不匹配: {newL0Cells.Length} != {Levels[0].NumCellsTotal}");

        if (newL1Cells.Length % L1CellsPerBlock != 0)
            throw new InvalidOperationException($"L1 体素数组长度未对齐块大小: {newL1Cells.Length}");

        if (newL2Bits.Length % L2WordsPerBlock != 0)
            throw new InvalidOperationException($"L2 位图数组长度未对齐块大小: {newL2Bits.Length}");

        L0Cells        = newL0Cells;
        L1Cells        = newL1Cells;
        L2Bits         = newL2Bits;
        SurfaceTops    = newSurfaceTops;
        isMaterialized = true;
    }

    public void EnsureMaterialized()
    {
        if (isMaterialized)
            return;

        Task? pendingTask;

        lock (materializationLock)
        {
            if (isMaterialized)
                return;

            pendingTask = backgroundLoadTask;

            if (pendingTask == null &&
                deferredMaterializer is { } materializer)
            {
                materializer(this);
                deferredMaterializer = null;
                isMaterialized       = true;
                return;
            }
        }

        if (pendingTask != null)
        {
            pendingTask.Wait();
            return;
        }

        lock (materializationLock)
        {
            if (isMaterialized)
                return;

            if (deferredMaterializer is { } materializer)
            {
                materializer(this);
                deferredMaterializer = null;
                isMaterialized       = true;
            }
        }
    }

    public void ReleaseRetainedState()
    {
        lock (materializationLock)
        {
            deferredMaterializer = null;
            backgroundLoadTask   = null;
            L0Cells              = [];
            L1Cells              = [];
            L2Bits               = [];
            SurfaceTops          = [];
            isMaterialized       = true;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int GetL0Cell
    (
        int index
    ) => L0Cells[index];

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int GetL1Cell
    (
        int l1BlockIndex,
        int cellIndex
    ) => L1Cells[(l1BlockIndex * L1CellsPerBlock) + cellIndex];

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool IsL2CellSolid
    (
        int l2BlockIndex,
        int cellIndex
    )
    {
        var word = L2Bits[(l2BlockIndex * L2WordsPerBlock) + (cellIndex >> 6)];
        return ((word >> (cellIndex & 63)) & 1UL) != 0;
    }

    public (int x, int y, int z) WorldToRootVoxel
    (
        Vector3 v
    )
    {
        var frac = (v - BoundsMin) * Levels[0].InvCellSize;
        return ((int)frac.X, (int)frac.Y, (int)frac.Z);
    }

    public (Vector3 min, Vector3 max) CalculateL0Bounds
    (
        int x,
        int y,
        int z
    )
    {
        var cellSize = Levels[0].CellSize;
        var min      = BoundsMin + (new Vector3(x, y, z) * cellSize);
        return (min, min         + cellSize);
    }

    public (Vector3 min, Vector3 max) CalculateL0Bounds
    (
        (int x, int y, int z) v
    ) => CalculateL0Bounds(v.x, v.y, v.z);

    public (Vector3 min, Vector3 max) CalculateL1Bounds
    (
        Vector3 l0Min,
        int     x,
        int     y,
        int     z
    )
    {
        var cellSize = Levels[1].CellSize;
        var min      = l0Min + (new Vector3(x, y, z) * cellSize);
        return (min, min     + cellSize);
    }

    public (Vector3 min, Vector3 max) CalculateL2Bounds
    (
        Vector3 l1Min,
        int     x,
        int     y,
        int     z
    )
    {
        var cellSize = Levels[2].CellSize;
        var min      = l1Min + (new Vector3(x, y, z) * cellSize);
        return (min, min     + cellSize);
    }

    public bool TryGetSurfaceTop
    (
        ulong     voxel,
        out float topY
    )
    {
        EnsureMaterialized();

        var array = SurfaceTops;
        var low   = 0;
        var high  = array.Length - 1;

        while (low <= high)
        {
            var mid      = low + ((high - low) >> 1);
            var midVoxel = array[mid].Voxel;

            if (midVoxel == voxel)
            {
                topY = array[mid].TopY;
                return true;
            }

            if (midVoxel < voxel)
                low = mid + 1;
            else
                high = mid - 1;
        }

        topY = 0f;
        return false;
    }

    public bool IsEmpty
    (
        ulong voxel
    )
    {
        EnsureMaterialized();

        var l0Index = DecodeIndex(ref voxel);
        if (l0Index == INDEX_LEVEL_MASK)
            return false;

        var l0Data = L0Cells[l0Index];
        if (l0Data == CELL_EMPTY)
            return true;

        if (l0Data == CELL_SOLID)
            return false;

        var l1Index = DecodeIndex(ref voxel);
        if (l1Index == INDEX_LEVEL_MASK)
            return false;

        var l1Data = GetL1Cell(l0Data - 1, l1Index);
        if (l1Data == CELL_EMPTY)
            return true;

        if (l1Data == CELL_SOLID)
            return false;

        var l2Index = DecodeIndex(ref voxel);
        if (l2Index == INDEX_LEVEL_MASK)
            return false;

        return !IsL2CellSolid(l1Data - 1, l2Index);
    }

    public (ulong voxel, bool empty) FindLeafVoxel
    (
        Vector3 p
    )
    {
        EnsureMaterialized();

        var l0Desc = Levels[0];
        var v0     = WorldToRootVoxel(p);
        if (!l0Desc.InBounds(v0))
            return (INVALID_VOXEL, false);

        var l0Index = l0Desc.VoxelToIndex(v0);
        var l0Data  = L0Cells[l0Index];

        if (l0Data == CELL_EMPTY)
            return (EncodeIndex(l0Index), true);

        if (l0Data == CELL_SOLID)
            return (EncodeIndex(l0Index), false);

        var l1Desc  = Levels[1];
        var l0Min   = BoundsMin + (new Vector3(v0.x, v0.y, v0.z) * l0Desc.CellSize);
        var frac1   = (p - l0Min) * l1Desc.InvCellSize;
        var v1      = l1Desc.Clamp((int)frac1.X, (int)frac1.Y, (int)frac1.Z);
        var l1Index = l1Desc.VoxelToIndex(v1);
        var l1Data  = GetL1Cell(l0Data - 1, l1Index);

        if (l1Data == CELL_EMPTY)
            return (EncodeIndex(l0Index, EncodeIndex(l1Index)), true);

        if (l1Data == CELL_SOLID)
            return (EncodeIndex(l0Index, EncodeIndex(l1Index)), false);

        var l2Desc  = Levels[2];
        var l1Min   = l0Min + (new Vector3(v1.x, v1.y, v1.z) * l1Desc.CellSize);
        var frac2   = (p - l1Min) * l2Desc.InvCellSize;
        var v2      = l2Desc.Clamp((int)frac2.X, (int)frac2.Y, (int)frac2.Z);
        var l2Index = l2Desc.VoxelToIndex(v2);
        var empty   = !IsL2CellSolid(l1Data - 1, l2Index);
        return (EncodeIndex(l0Index, EncodeIndex(l1Index, EncodeIndex(l2Index))), empty);
    }

    public IEnumerable<(ulong index, bool empty)> EnumerateLeafVoxels
    (
        Vector3 bmin,
        Vector3 bmax
    )
    {
        EnsureMaterialized();

        var l0Desc = Levels[0];
        var l1Desc = Levels[1];
        var l2Desc = Levels[2];
        var min0   = l0Desc.ClampMin(WorldToRootVoxel(bmin));
        var max0   = l0Desc.ClampMax(WorldToRootVoxel(bmax));

        for (var z0 = min0.z; z0 <= max0.z; ++z0)
        for (var x0 = min0.x; x0 <= max0.x; ++x0)
        for (var y0 = min0.y; y0 <= max0.y; ++y0)
        {
            var l0Index = l0Desc.VoxelToIndex(x0, y0, z0);
            var l0Data  = L0Cells[l0Index];

            if (l0Data == CELL_EMPTY)
            {
                yield return (EncodeIndex(l0Index), true);
                continue;
            }

            if (l0Data == CELL_SOLID)
            {
                yield return (EncodeIndex(l0Index), false);
                continue;
            }

            var l1Block  = l0Data    - 1;
            var l0Min    = BoundsMin + (new Vector3(x0, y0, z0) * l0Desc.CellSize);
            var frac1Min = (bmin - l0Min) * l1Desc.InvCellSize;
            var frac1Max = (bmax - l0Min) * l1Desc.InvCellSize;
            var min1     = l1Desc.ClampMin((int)frac1Min.X, (int)frac1Min.Y, (int)frac1Min.Z);
            var max1     = l1Desc.ClampMax((int)frac1Max.X, (int)frac1Max.Y, (int)frac1Max.Z);

            for (var z1 = min1.z; z1 <= max1.z; ++z1)
            for (var x1 = min1.x; x1 <= max1.x; ++x1)
            for (var y1 = min1.y; y1 <= max1.y; ++y1)
            {
                var l1Index = l1Desc.VoxelToIndex(x1, y1, z1);
                var l1Data  = GetL1Cell(l1Block, l1Index);

                if (l1Data == CELL_EMPTY)
                {
                    yield return (EncodeIndex(l0Index, EncodeIndex(l1Index)), true);
                    continue;
                }

                if (l1Data == CELL_SOLID)
                {
                    yield return (EncodeIndex(l0Index, EncodeIndex(l1Index)), false);
                    continue;
                }

                var l2Block  = l1Data - 1;
                var l1Min    = l0Min  + (new Vector3(x1, y1, z1) * l1Desc.CellSize);
                var frac2Min = (bmin - l1Min) * l2Desc.InvCellSize;
                var frac2Max = (bmax - l1Min) * l2Desc.InvCellSize;
                var min2     = l2Desc.ClampMin((int)frac2Min.X, (int)frac2Min.Y, (int)frac2Min.Z);
                var max2     = l2Desc.ClampMax((int)frac2Max.X, (int)frac2Max.Y, (int)frac2Max.Z);

                for (var z2 = min2.z; z2 <= max2.z; ++z2)
                for (var x2 = min2.x; x2 <= max2.x; ++x2)
                for (var y2 = min2.y; y2 <= max2.y; ++y2)
                {
                    var l2Index = l2Desc.VoxelToIndex(x2, y2, z2);
                    var empty   = !IsL2CellSolid(l2Block, l2Index);
                    yield return (EncodeIndex(l0Index, EncodeIndex(l1Index, EncodeIndex(l2Index))), empty);
                }
            }
        }
    }

    public (Vector3 min, Vector3 max) VoxelBounds
    (
        ulong voxel,
        float eps
    )
    {
        EnsureMaterialized();

        var eps3    = new Vector3(eps);
        var l0Index = DecodeIndex(ref voxel);
        if (l0Index == INDEX_LEVEL_MASK)
            return (BoundsMin + eps3, BoundsMax - eps3);

        var l0Desc = Levels[0];
        var v0     = l0Desc.IndexToVoxel(l0Index);
        var l0Min  = BoundsMin + (new Vector3(v0.x, v0.y, v0.z) * l0Desc.CellSize);
        var l0Data = L0Cells[l0Index];

        if (l0Data <= 0)
            return (l0Min + eps3, l0Min + l0Desc.CellSize - eps3);

        var l1Index = DecodeIndex(ref voxel);
        if (l1Index == INDEX_LEVEL_MASK)
            return (l0Min + eps3, l0Min + l0Desc.CellSize - eps3);

        var l1Desc = Levels[1];
        var v1     = l1Desc.IndexToVoxel(l1Index);
        var l1Min  = l0Min + (new Vector3(v1.x, v1.y, v1.z) * l1Desc.CellSize);
        var l1Data = GetL1Cell(l0Data - 1, l1Index);

        if (l1Data <= 0)
            return (l1Min + eps3, l1Min + l1Desc.CellSize - eps3);

        var l2Index = DecodeIndex(ref voxel);
        if (l2Index == INDEX_LEVEL_MASK)
            return (l1Min + eps3, l1Min + l1Desc.CellSize - eps3);

        var l2Desc = Levels[2];
        var v2     = l2Desc.IndexToVoxel(l2Index);
        var l2Min  = l1Min + (new Vector3(v2.x, v2.y, v2.z) * l2Desc.CellSize);
        return (l2Min      + eps3, l2Min + l2Desc.CellSize - eps3);
    }

    public bool TryGetLeafVoxelBounds
    (
        ulong                          voxel,
        out (Vector3 min, Vector3 max) bounds
    )
    {
        var l0Index = (ushort)(voxel                              & INDEX_LEVEL_MASK);
        var l1Index = (ushort)((voxel >> INDEX_LEVEL_SHIFT)       & INDEX_LEVEL_MASK);
        var l2Index = (ushort)((voxel >> (INDEX_LEVEL_SHIFT * 2)) & INDEX_LEVEL_MASK);

        if (l1Index == INDEX_LEVEL_MASK ||
            l2Index == INDEX_LEVEL_MASK)
        {
            bounds = default;
            return false;
        }

        var l0  = Levels[0];
        var l1  = Levels[1];
        var l2  = Levels[2];
        var l0C = l0.IndexToVoxel(l0Index);
        var l1C = l1.IndexToVoxel(l1Index);
        var l2C = l2.IndexToVoxel(l2Index);

        var min = BoundsMin +
                  new Vector3
                  (
                      (l0C.x * l0.CellSize.X) + (l1C.x * l1.CellSize.X) + (l2C.x * l2.CellSize.X),
                      (l0C.y * l0.CellSize.Y) + (l1C.y * l1.CellSize.Y) + (l2C.y * l2.CellSize.Y),
                      (l0C.z * l0.CellSize.Z) + (l1C.z * l1.CellSize.Z) + (l2C.z * l2.CellSize.Z)
                  );

        bounds = (min, min + l2.CellSize);
        return true;
    }

    public bool TryFindLeafVoxelFast
    (
        Vector3   p,
        out ulong voxel,
        out bool  empty
    )
    {
        EnsureMaterialized();

        var l0  = Levels[0];
        var l1  = Levels[1];
        var l2  = Levels[2];
        var rel = p - BoundsMin;
        var gx  = (int)(rel.X * l2.InvCellSize.X);
        var gy  = (int)(rel.Y * l2.InvCellSize.Y);
        var gz  = (int)(rel.Z * l2.InvCellSize.Z);

        if ((uint)gx >= (uint)(leafScaleX[0] * l0.NumCellsX) ||
            (uint)gy >= (uint)(leafScaleY[0] * l0.NumCellsY) ||
            (uint)gz >= (uint)(leafScaleZ[0] * l0.NumCellsZ))
        {
            voxel = INVALID_VOXEL;
            empty = false;
            return false;
        }

        var l2x     = gx                 & (l2.NumCellsX - 1);
        var l2y     = gy                 & (l2.NumCellsY - 1);
        var l2z     = gz                 & (l2.NumCellsZ - 1);
        var l1x     = (gx >> l2.ShiftXZ) & (l1.NumCellsX - 1);
        var l1y     = (gy >> l2.ShiftYX) & (l1.NumCellsY - 1);
        var l1z     = (gz >> l2ShiftZ)   & (l1.NumCellsZ - 1);
        var l0x     = gx >> (l2.ShiftXZ                  + l1.ShiftXZ);
        var l0y     = gy >> (l2.ShiftYX                  + l1.ShiftYX);
        var l0z     = gz >> (l2ShiftZ                    + l1ShiftZ);
        var l0Index = l0.VoxelToIndex(l0x, l0y, l0z);
        var l0Data  = L0Cells[l0Index];

        if (l0Data == CELL_EMPTY)
        {
            voxel = EncodeIndex(l0Index);
            empty = true;
            return true;
        }

        if (l0Data == CELL_SOLID)
        {
            voxel = EncodeIndex(l0Index);
            empty = false;
            return true;
        }

        var l1Index = l1.VoxelToIndex(l1x, l1y, l1z);
        var l1Data  = GetL1Cell(l0Data - 1, l1Index);

        if (l1Data == CELL_EMPTY)
        {
            voxel = EncodeIndex(l0Index, EncodeIndex(l1Index));
            empty = true;
            return true;
        }

        if (l1Data == CELL_SOLID)
        {
            voxel = EncodeIndex(l0Index, EncodeIndex(l1Index));
            empty = false;
            return true;
        }

        var l2Index = l2.VoxelToIndex(l2x, l2y, l2z);
        voxel = EncodeIndex(l0Index, EncodeIndex(l1Index, EncodeIndex(l2Index)));
        empty = !IsL2CellSolid(l1Data - 1, l2Index);
        return true;
    }

    public bool TryLineOfSightDDA
    (
        Vector3  fromPos,
        Vector3  toPos,
        out bool visible
    )
    {
        EnsureMaterialized();

        var l0  = Levels[0];
        var l1  = Levels[1];
        var l2  = Levels[2];
        var ab  = toPos   - fromPos;
        var rel = fromPos - BoundsMin;

        var invAbX = ab.X != 0 ?
                         1f / ab.X :
                         0;
        var invAbY = ab.Y != 0 ?
                         1f / ab.Y :
                         0;
        var invAbZ = ab.Z != 0 ?
                         1f / ab.Z :
                         0;

        var gx      = (int)(rel.X * l2.InvCellSize.X);
        var gy      = (int)(rel.Y * l2.InvCellSize.Y);
        var gz      = (int)(rel.Z * l2.InvCellSize.Z);
        var goalRel = toPos - BoundsMin;
        var goalGx  = (int)(goalRel.X * l2.InvCellSize.X);
        var goalGy  = (int)(goalRel.Y * l2.InvCellSize.Y);
        var goalGz  = (int)(goalRel.Z * l2.InvCellSize.Z);
        var totalGx = leafScaleX[0] * l0.NumCellsX;
        var totalGy = leafScaleY[0] * l0.NumCellsY;
        var totalGz = leafScaleZ[0] * l0.NumCellsZ;

        if ((uint)(gx     + 1) > (uint)totalGx ||
            (uint)(gy     + 1) > (uint)totalGy ||
            (uint)(gz     + 1) > (uint)totalGz ||
            (uint)(goalGx + 1) > (uint)totalGx ||
            (uint)(goalGy + 1) > (uint)totalGy ||
            (uint)(goalGz + 1) > (uint)totalGz)
        {
            visible = false;
            return false;
        }

        gx     = Math.Clamp(gx,     0, totalGx - 1);
        gy     = Math.Clamp(gy,     0, totalGy - 1);
        gz     = Math.Clamp(gz,     0, totalGz - 1);
        goalGx = Math.Clamp(goalGx, 0, totalGx - 1);
        goalGy = Math.Clamp(goalGy, 0, totalGy - 1);
        goalGz = Math.Clamp(goalGz, 0, totalGz - 1);

        var stepX = Math.Sign(ab.X);
        var stepY = Math.Sign(ab.Y);
        var stepZ = Math.Sign(ab.Z);

        float tMaxX,   tMaxY,   tMaxZ;
        float tDeltaX, tDeltaY, tDeltaZ;

        var cellSizeX = l2.CellSize.X;
        var cellSizeY = l2.CellSize.Y;
        var cellSizeZ = l2.CellSize.Z;

        if (stepX > 0)
        {
            tMaxX   = (((gx + 1) * cellSizeX) - rel.X) * invAbX;
            tDeltaX = cellSizeX                        * invAbX;
        }
        else if (stepX < 0)
        {
            tMaxX   = ((gx * cellSizeX) - rel.X) * invAbX;
            tDeltaX = -cellSizeX                 * invAbX;
        }
        else
        {
            tMaxX   = float.MaxValue;
            tDeltaX = 0;
        }

        if (stepY > 0)
        {
            tMaxY   = (((gy + 1) * cellSizeY) - rel.Y) * invAbY;
            tDeltaY = cellSizeY                        * invAbY;
        }
        else if (stepY < 0)
        {
            tMaxY   = ((gy * cellSizeY) - rel.Y) * invAbY;
            tDeltaY = -cellSizeY                 * invAbY;
        }
        else
        {
            tMaxY   = float.MaxValue;
            tDeltaY = 0;
        }

        if (stepZ > 0)
        {
            tMaxZ   = (((gz + 1) * cellSizeZ) - rel.Z) * invAbZ;
            tDeltaZ = cellSizeZ                        * invAbZ;
        }
        else if (stepZ < 0)
        {
            tMaxZ   = ((gz * cellSizeZ) - rel.Z) * invAbZ;
            tDeltaZ = -cellSizeZ                 * invAbZ;
        }
        else
        {
            tMaxZ   = float.MaxValue;
            tDeltaZ = 0;
        }

        var l0ShiftX = l2.ShiftXZ + l1.ShiftXZ;
        var l0ShiftY = l2.ShiftYX + l1.ShiftYX;
        var l0ShiftZ = l2ShiftZ   + l1ShiftZ;

        var l1MaskX = l1.NumCellsX - 1;
        var l1MaskY = l1.NumCellsY - 1;
        var l1MaskZ = l1.NumCellsZ - 1;
        var l2MaskX = l2.NumCellsX - 1;
        var l2MaskY = l2.NumCellsY - 1;
        var l2MaskZ = l2.NumCellsZ - 1;

        var curL0X = gx >> l0ShiftX;
        var curL0Y = gy >> l0ShiftY;
        var curL0Z = gz >> l0ShiftZ;
        var l0Data = L0Cells[l0.VoxelToIndex(curL0X, curL0Y, curL0Z)];

        var curL1X = -1;
        var curL1Y = -1;
        var curL1Z = -1;
        var l1Data = 0;

        const int MAX_DDA_ITERATIONS = 32768;
        var       iterations         = 0;

        while (gx != goalGx ||
               gy != goalGy ||
               gz != goalGz)
        {
            if (++iterations > MAX_DDA_ITERATIONS)
            {
                visible = false;
                return true;
            }

            var newL0X = gx >> l0ShiftX;
            var newL0Y = gy >> l0ShiftY;
            var newL0Z = gz >> l0ShiftZ;

            if (newL0X != curL0X ||
                newL0Y != curL0Y ||
                newL0Z != curL0Z)
            {
                curL0X = newL0X;
                curL0Y = newL0Y;
                curL0Z = newL0Z;
                l0Data = L0Cells[l0.VoxelToIndex(curL0X, curL0Y, curL0Z)];
                curL1X = -1;
            }

            if (l0Data == CELL_EMPTY)
            {
                if (goalGx >> l0ShiftX == curL0X &&
                    goalGy >> l0ShiftY == curL0Y &&
                    goalGz >> l0ShiftZ == curL0Z)
                {
                    visible = true;
                    return true;
                }

                FastForwardArithmetic
                (
                    l0ShiftX,
                    l0ShiftY,
                    l0ShiftZ,
                    ref gx,
                    ref gy,
                    ref gz,
                    goalGx,
                    goalGy,
                    goalGz,
                    stepX,
                    stepY,
                    stepZ,
                    ref tMaxX,
                    ref tMaxY,
                    ref tMaxZ,
                    tDeltaX,
                    tDeltaY,
                    tDeltaZ
                );
                continue;
            }

            if (l0Data == CELL_SOLID)
            {
                visible = false;
                return true;
            }

            var newL1X = (gx >> l2.ShiftXZ) & l1MaskX;
            var newL1Y = (gy >> l2.ShiftYX) & l1MaskY;
            var newL1Z = (gz >> l2ShiftZ)   & l1MaskZ;

            if (newL1X != curL1X ||
                newL1Y != curL1Y ||
                newL1Z != curL1Z)
            {
                curL1X = newL1X;
                curL1Y = newL1Y;
                curL1Z = newL1Z;
                l1Data = GetL1Cell(l0Data - 1, l1.VoxelToIndex(curL1X, curL1Y, curL1Z));
            }

            if (l1Data == CELL_EMPTY)
            {
                if (goalGx >> l2.ShiftXZ == gx >> l2.ShiftXZ &&
                    goalGy >> l2.ShiftYX == gy >> l2.ShiftYX &&
                    goalGz >> l2ShiftZ   == gz >> l2ShiftZ)
                {
                    visible = true;
                    return true;
                }

                FastForwardArithmetic
                (
                    l2.ShiftXZ,
                    l2.ShiftYX,
                    l2ShiftZ,
                    ref gx,
                    ref gy,
                    ref gz,
                    goalGx,
                    goalGy,
                    goalGz,
                    stepX,
                    stepY,
                    stepZ,
                    ref tMaxX,
                    ref tMaxY,
                    ref tMaxZ,
                    tDeltaX,
                    tDeltaY,
                    tDeltaZ
                );
                continue;
            }

            if (l1Data == CELL_SOLID)
            {
                visible = false;
                return true;
            }

            var l2Index = l2.VoxelToIndex(gx & l2MaskX, gy & l2MaskY, gz & l2MaskZ);

            if (IsL2CellSolid(l1Data - 1, l2Index))
            {
                visible = false;
                return true;
            }

            var nextBoundaryX = gx == goalGx ?
                                    float.MaxValue :
                                    tMaxX;
            var nextBoundaryY = gy == goalGy ?
                                    float.MaxValue :
                                    tMaxY;
            var nextBoundaryZ = gz == goalGz ?
                                    float.MaxValue :
                                    tMaxZ;

            if (nextBoundaryX < nextBoundaryY)
            {
                if (nextBoundaryX < nextBoundaryZ)
                {
                    gx    += stepX;
                    tMaxX += tDeltaX;
                }
                else
                {
                    gz    += stepZ;
                    tMaxZ += tDeltaZ;
                }
            }
            else
            {
                if (nextBoundaryY < nextBoundaryZ)
                {
                    gy    += stepY;
                    tMaxY += tDeltaY;
                }
                else
                {
                    gz    += stepZ;
                    tMaxZ += tDeltaZ;
                }
            }
        }

        visible = true;
        return true;
    }

    public Vector3 ClampPointToVoxel
    (
        ulong   voxel,
        Vector3 p,
        float   eps = 0.1f
    )
    {
        var (min, max) = VoxelBounds(voxel, eps);
        return Vector3.Clamp(p, min, max);
    }

    public VolumeRootColumnBuildResult BuildRootColumn
    (
        Voxelizer vox,
        int       tx,
        int       tz
    )
    {
        var l0Desc        = Levels[0];
        var l1Desc        = Levels[1];
        var l2Desc        = Levels[2];
        var ny            = l0Desc.NumCellsY;
        var l0ColumnCells = new int[ny];
        var l1Buffer      = new List<int>(L1CellsPerBlock   * 8);
        var l2Buffer      = new List<ulong>(L2WordsPerBlock * 32);
        var surfaceTops   = new List<VolumeSurfaceTop>();
        var l1BlockCount  = 0;
        var l2BlockCount  = 0;

        var l0ScaleX = leafScaleX[0];
        var l0ScaleY = leafScaleY[0];
        var l0ScaleZ = leafScaleZ[0];
        var l1ScaleX = leafScaleX[1];
        var l1ScaleY = leafScaleY[1];
        var l1ScaleZ = leafScaleZ[1];

        for (var ty = 0; ty < ny; ++ty)
        {
            var (l0Solid, l0Empty) = vox.ClassifyBox(0, ty * l0ScaleY, 0, l0ScaleX, l0ScaleY, l0ScaleZ);

            if (!l0Solid)
            {
                l0ColumnCells[ty] = CELL_EMPTY;
                continue;
            }

            if (!l0Empty)
            {
                l0ColumnCells[ty] = CELL_SOLID;
                continue;
            }

            var l1BlockId = ++l1BlockCount;
            l0ColumnCells[ty] = l1BlockId;

            var l1BaseOffset = l1Buffer.Count;
            for (var pad = 0; pad < L1CellsPerBlock; ++pad)
                l1Buffer.Add(CELL_EMPTY);

            var l0Index  = l0Desc.VoxelToIndex(tx, ty, tz);
            var l0Prefix = EncodeSubIndex(0, l0Index, 0);
            var l0LeafY  = ty * l0ScaleY;
            var l1CellI  = 0;

            for (var z1 = 0; z1 < l1Desc.NumCellsZ; ++z1)
            for (var x1 = 0; x1 < l1Desc.NumCellsX; ++x1)
            for (var y1 = 0; y1 < l1Desc.NumCellsY; ++y1, ++l1CellI)
            {
                var leafX1 = x1 * l1ScaleX;
                var leafY1 = l0LeafY + (y1 * l1ScaleY);
                var leafZ1 = z1 * l1ScaleZ;
                var (l1Solid, l1Empty) = vox.ClassifyBox(leafX1, leafY1, leafZ1, l1ScaleX, l1ScaleY, l1ScaleZ);

                if (!l1Solid)
                    continue;

                if (!l1Empty)
                {
                    l1Buffer[l1BaseOffset + l1CellI] = CELL_SOLID;
                    continue;
                }

                var l2BlockId = ++l2BlockCount;
                l1Buffer[l1BaseOffset + l1CellI] = l2BlockId;

                var l2WordOffset = l2Buffer.Count;
                for (var pad = 0; pad < L2WordsPerBlock; ++pad)
                    l2Buffer.Add(0UL);

                var l1Prefix = EncodeSubIndex(l0Prefix, (ushort)l1CellI, 1);
                var l2CellI  = 0;

                for (var z2 = 0; z2 < l2Desc.NumCellsZ; ++z2)
                for (var x2 = 0; x2 < l2Desc.NumCellsX; ++x2)
                for (var y2 = 0; y2 < l2Desc.NumCellsY; ++y2, ++l2CellI)
                {
                    var lx = leafX1 + x2;
                    var ly = leafY1 + y2;
                    var lz = leafZ1 + z2;

                    if (!vox.GetCellState(lx, ly, lz).solid)
                        continue;

                    var wordIdx = l2WordOffset + (l2CellI >> 6);
                    l2Buffer[wordIdx] |= 1UL << (l2CellI & 63);

                    if ((ly + 1 >= vox.SizeY || !vox.GetCellState(lx, ly + 1, lz).solid) &&
                        vox.TryGetSurfaceTop(lx, ly, lz, out var topY))
                    {
                        var leafVoxel = EncodeSubIndex(l1Prefix, (ushort)l2CellI, 2) |
                                        ((ulong)INDEX_LEVEL_MASK << 48);
                        surfaceTops.Add(new(leafVoxel, topY));
                    }
                }
            }
        }

        return new()
        {
            L0ColumnCells = l0ColumnCells,
            L1Cells       = [.. l1Buffer],
            L2Bits        = [.. l2Buffer],
            L1BlockCount  = l1BlockCount,
            L2BlockCount  = l2BlockCount,
            SurfaceTops   = surfaceTops
        };
    }

    public void MergeBuiltColumns
    (
        IReadOnlyList<VolumeRootColumnBuildResult?> columns,
        int                                         numTilesX
    )
    {
        var totalL1Blocks    = 0;
        var totalL2Blocks    = 0;
        var totalSurfaceTops = 0;

        foreach (var col in columns)
        {
            if (col == null)
                continue;

            totalL1Blocks    += col.L1BlockCount;
            totalL2Blocks    += col.L2BlockCount;
            totalSurfaceTops += col.SurfaceTops.Count;
        }

        var mergedL0          = new int[Levels[0].NumCellsTotal];
        var mergedL1          = new int[totalL1Blocks   * L1CellsPerBlock];
        var mergedL2          = new ulong[totalL2Blocks * L2WordsPerBlock];
        var mergedSurfaceTops = new VolumeSurfaceTop[totalSurfaceTops];

        var l1BlockCursor = 0;
        var l2BlockCursor = 0;
        var surfaceCursor = 0;
        var cellYCount    = Levels[0].NumCellsY;

        for (var tileIndex = 0; tileIndex < columns.Count; ++tileIndex)
        {
            var col = columns[tileIndex];
            if (col == null)
                continue;

            var parentIndex = Levels[0].VoxelToIndex(tileIndex % numTilesX, 0, tileIndex / numTilesX);

            for (var y = 0; y < cellYCount; ++y)
            {
                var cell = col.L0ColumnCells[y];
                if (cell > 0)
                    cell += l1BlockCursor;

                mergedL0[parentIndex + y] = cell;
            }

            if (col.L1Cells.Length > 0)
            {
                var l1DestOffset = l1BlockCursor * L1CellsPerBlock;

                for (var i = 0; i < col.L1Cells.Length; ++i)
                {
                    var cell = col.L1Cells[i];
                    if (cell > 0)
                        cell += l2BlockCursor;

                    mergedL1[l1DestOffset + i] = cell;
                }
            }

            if (col.L2Bits.Length > 0)
                Array.Copy(col.L2Bits, 0, mergedL2, l2BlockCursor * L2WordsPerBlock, col.L2Bits.Length);

            foreach (var surfaceTop in col.SurfaceTops)
                mergedSurfaceTops[surfaceCursor++] = surfaceTop;

            l1BlockCursor += col.L1BlockCount;
            l2BlockCursor += col.L2BlockCount;
        }

        if (mergedSurfaceTops.Length > 1)
        {
            Array.Sort(mergedSurfaceTops, static (a, b) => a.Voxel.CompareTo(b.Voxel));

            var uniqueCount = 1;

            for (var i = 1; i < mergedSurfaceTops.Length; ++i)
            {
                if (mergedSurfaceTops[i].Voxel == mergedSurfaceTops[uniqueCount - 1].Voxel)
                {
                    if (mergedSurfaceTops[i].TopY > mergedSurfaceTops[uniqueCount - 1].TopY)
                        mergedSurfaceTops[uniqueCount                             - 1] = mergedSurfaceTops[i];
                }
                else
                    mergedSurfaceTops[uniqueCount++] = mergedSurfaceTops[i];
            }

            if (uniqueCount != mergedSurfaceTops.Length)
                Array.Resize(ref mergedSurfaceTops, uniqueCount);
        }

        LoadFlatData(mergedL0, mergedL1, mergedL2, mergedSurfaceTops);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void FastForwardArithmetic
    (
        int       shiftX,
        int       shiftY,
        int       shiftZ,
        ref int   gx,
        ref int   gy,
        ref int   gz,
        int       goalGx,
        int       goalGy,
        int       goalGz,
        int       stepX,
        int       stepY,
        int       stepZ,
        ref float tMaxX,
        ref float tMaxY,
        ref float tMaxZ,
        float     tDeltaX,
        float     tDeltaY,
        float     tDeltaZ
    )
    {
        var tExit = float.MaxValue;

        if (stepX > 0)
        {
            var cellEnd = ((gx >> shiftX) + 1) << shiftX;
            var nCross  = cellEnd - gx;
            tExit = tMaxX + ((nCross - 1) * tDeltaX);
        }
        else if (stepX < 0)
        {
            var cellStart = (gx >> shiftX) << shiftX;
            var nCross    = gx - cellStart + 1;
            tExit = tMaxX + ((nCross - 1) * tDeltaX);
        }

        if (stepY > 0)
        {
            var cellEnd = ((gy >> shiftY) + 1) << shiftY;
            var nCross  = cellEnd - gy;
            var tExitY  = tMaxY   + ((nCross - 1) * tDeltaY);
            if (tExitY < tExit)
                tExit = tExitY;
        }
        else if (stepY < 0)
        {
            var cellStart = (gy >> shiftY) << shiftY;
            var nCross    = gy - cellStart + 1;
            var tExitY    = tMaxY          + ((nCross - 1) * tDeltaY);
            if (tExitY < tExit)
                tExit = tExitY;
        }

        if (stepZ > 0)
        {
            var cellEnd = ((gz >> shiftZ) + 1) << shiftZ;
            var nCross  = cellEnd - gz;
            var tExitZ  = tMaxZ   + ((nCross - 1) * tDeltaZ);
            if (tExitZ < tExit)
                tExit = tExitZ;
        }
        else if (stepZ < 0)
        {
            var cellStart = (gz >> shiftZ) << shiftZ;
            var nCross    = gz - cellStart + 1;
            var tExitZ    = tMaxZ          + ((nCross - 1) * tDeltaZ);
            if (tExitZ < tExit)
                tExit = tExitZ;
        }

        if (stepX != 0 &&
            tExit >= tMaxX)
        {
            var remaining = stepX > 0 ?
                                goalGx - gx :
                                gx     - goalGx;
            var n = Math.Min((int)(((tExit - tMaxX) / tDeltaX) + 1e-6f) + 1, remaining);

            if (n > 0)
            {
                gx    += stepX * n;
                tMaxX += n     * tDeltaX;
            }
        }

        if (stepY != 0 &&
            tExit >= tMaxY)
        {
            var remaining = stepY > 0 ?
                                goalGy - gy :
                                gy     - goalGy;
            var n = Math.Min((int)(((tExit - tMaxY) / tDeltaY) + 1e-6f) + 1, remaining);

            if (n > 0)
            {
                gy    += stepY * n;
                tMaxY += n     * tDeltaY;
            }
        }

        if (stepZ != 0 &&
            tExit >= tMaxZ)
        {
            var remaining = stepZ > 0 ?
                                goalGz - gz :
                                gz     - goalGz;
            var n = Math.Min((int)(((tExit - tMaxZ) / tDeltaZ) + 1e-6f) + 1, remaining);

            if (n > 0)
            {
                gz    += stepZ * n;
                tMaxZ += n     * tDeltaZ;
            }
        }
    }
}
