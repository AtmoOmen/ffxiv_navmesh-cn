namespace vnavmesh.Core.Build.Flight;

public sealed class VolumeRootColumnBuildResult
{
    public required int[]                  L0ColumnCells { get; init; }
    public required int[]                  L1Cells       { get; init; }
    public required ulong[]                L2Bits        { get; init; }
    public required int                    L1BlockCount  { get; init; }
    public required int                    L2BlockCount  { get; init; }
    public required List<VolumeSurfaceTop> SurfaceTops   { get; init; }
}
