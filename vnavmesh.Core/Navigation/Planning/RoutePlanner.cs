using System.Numerics;
using DotRecast.Detour;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Flight;
using vnavmesh.Core.Logging;
using vnavmesh.Core.Navigation.Enums;
using vnavmesh.Core.Navigation.Ground;
using vnavmesh.Core.Navigation.Ground.Models;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Core.Navigation.Flight;
using vnavmesh.Core.Navigation.Flight.Models;

namespace vnavmesh.Core.Navigation.Planning;

public sealed class RoutePlanner
{
    public Navmesh NavmeshData { get; }

    public NavigationOptions Options { get; }

    public INavigationLogger Logger { get; }

    public IDtQueryFilter AllTraversableFilter => GroundSpatial.AllTraversableFilter;

    public GroundAreaCostFilter GroundAreaFilter => GroundSpatial.GroundAreaFilter;

    public GroundSpatialIndex GroundSpatial { get; }

    public FlightSpatialIndex FlightSpatial { get; }

    public NavmeshGroundQuery GroundQuery { get; }

    public NavmeshFlightQuery FlightQuery { get; }

    public DtNavMeshQuery MeshQuery => GroundSpatial.MeshQuery;

    public VoxelPathfind? VolumeQuery =>
        released ?
            null :
            volumeQuery ??= NavmeshData.Volume != null ?
                                new(NavmeshData.Volume, Logger) :
                                null;

    public List<long> LastPath { get; } = [];

    public static bool UnusedSegmentEntersAvoid
    (
        Vector3 from,
        Vector3 to,
        Vector3 center,
        float   radius
    )
    {
        var   abx   = to.X        - from.X;
        var   abz   = to.Z        - from.Z;
        var   lenSq = (abx * abx) + (abz * abz);
        float t;

        if (lenSq < 1e-6f)
            t = 0;
        else
        {
            t = (((center.X - from.X) * abx) + ((center.Z - from.Z) * abz)) / lenSq;
            t = Math.Clamp(t, 0f, 1f);
        }

        var dx           = from.X + (abx * t) - center.X;
        var dz           = from.Z + (abz * t) - center.Z;
        var fromDx       = from.X             - center.X;
        var fromDz       = from.Z             - center.Z;
        var minAllowedSq = MathF.Min(radius * radius, (fromDx * fromDx) + (fromDz * fromDz));
        return (dx * dx) + (dz * dz) + 1e-3f < minAllowedSq;
    }

    private readonly GroundPathPostprocessor groundPostprocessor;

    private VoxelPathfind? volumeQuery;
    private bool           released;

    public RoutePlanner
    (
        Navmesh            navmesh,
        NavigationOptions  options,
        INavigationLogger? logger = null
    )
    {
        NavmeshData         = navmesh;
        Options             = options;
        Logger              = logger ?? NullNavigationLogger.Instance;
        GroundSpatial       = new(navmesh, options);
        FlightSpatial       = new(() => VolumeQuery, (p, halfExtentXZ) => GroundSpatial.FindPointOnFloor(p, halfExtentXZ), options, Logger);
        groundPostprocessor = new(() => MeshQuery, () => GroundAreaFilter);
        GroundQuery         = new(this);
        FlightQuery         = new(this, GroundQuery);
    }

    public void ReleaseRetainedState()
    {
        LastPath.Clear();
        LastPath.TrimExcess();
        GroundSpatial.ReleaseRetainedState();
        volumeQuery?.ReleaseRetainedState();
        volumeQuery = null;
        released    = true;
    }

    public PostprocessedPath Postprocess
    (
        PlannerResult     result,
        CancellationToken cancel
    )
    {
        cancel.ThrowIfCancellationRequested();

        List<PostprocessedPathSegment> segments = new(result.Segments.Count);

        foreach (var segment in result.Segments)
            segments.Add(ProcessSegment(segment, cancel));

        return BuildPostprocessedPath(result, segments);
    }

    public PostprocessedPath PostprocessStraightPath
    (
        PlannerResult     result,
        CancellationToken cancel,
        int               straightPathOptions = 0
    )
    {
        cancel.ThrowIfCancellationRequested();

        List<PostprocessedPathSegment> segments = new(result.Segments.Count);

        foreach (var segment in result.Segments)
            segments.Add(ProcessStraightPathSegment(segment, straightPathOptions, cancel));

        return BuildPostprocessedPath(result, segments);
    }

    private PostprocessedPathSegment ProcessSegment
    (
        PlannerPathSegment segment,
        CancellationToken  cancel
    ) =>
        segment.GeometryKind switch
        {
            PlannerSegmentGeometryKind.MeshCorridor   => groundPostprocessor.ProcessSegment(segment, cancel),
            PlannerSegmentGeometryKind.DiscretePoints => VoxelPathfind.ProcessSegment(segment, cancel),
            _                                         => throw new ArgumentOutOfRangeException(nameof(segment), segment.GeometryKind, "未知粗路径几何类型")
        };

    private PostprocessedPathSegment ProcessStraightPathSegment
    (
        PlannerPathSegment segment,
        int                straightPathOptions,
        CancellationToken  cancel
    ) =>
        segment.GeometryKind switch
        {
            PlannerSegmentGeometryKind.MeshCorridor   => groundPostprocessor.ProcessStraightPathSegment(segment, straightPathOptions, cancel),
            PlannerSegmentGeometryKind.DiscretePoints => VoxelPathfind.ProcessStraightPathSegment(segment, cancel),
            _                                         => throw new ArgumentOutOfRangeException(nameof(segment), segment.GeometryKind, "未知粗路径几何类型")
        };

    private static PostprocessedPath BuildPostprocessedPath
    (
        PlannerResult                           result,
        IReadOnlyList<PostprocessedPathSegment> segments
    ) =>
        new()
        {
            Status               = result.Status,
            RequestedMode        = result.RequestedMode,
            RequestedDestination = result.RequestedDestination,
            FinalDestination     = result.FinalDestination,
            DestinationTolerance = result.DestinationTolerance,
            Segments             = segments
        };

    public GroundPathDiagnosticsSnapshot GetGroundDiagnostics() =>
        GroundQuery.GetGroundDiagnostics();

    public PlannerResult PlanMeshPathDetailed
    (
        Vector3           from,
        Vector3           to,
        float             range,
        CancellationToken cancel,
        Vector3?          avoidCenter = null,
        float             avoidRadius = 0
    ) =>
        GroundQuery.PlanMeshPathDetailed(from, to, range, cancel, avoidCenter, avoidRadius);

    public PlannerResult PlanVolumePathDetailed
    (
        Vector3           from,
        Vector3           to,
        CancellationToken cancel,
        Vector3?          avoidCenter = null,
        float             avoidRadius = 0
    ) =>
        FlightQuery.PlanVolumePathDetailed(from, to, cancel, avoidCenter, avoidRadius);

    public (int X, int Z) FindMeshTile
    (
        Vector3 position
    ) =>
        GroundSpatial.FindMeshTile(position);

    public (Vector3 Min, Vector3 Max) GetMeshTileBounds
    (
        int tileX,
        int tileZ
    ) =>
        GroundSpatial.GetMeshTileBounds(tileX, tileZ);

    public bool IsPointOnMesh
    (
        Vector3 p,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.IsPointOnMesh(p, halfExtentY, allowUnreachable);

    public bool ContainsPointOnMesh
    (
        Vector3 p,
        Vector3 halfExtents,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.ContainsPoint(p, halfExtents, allowUnreachable);

    public long FindNearestMeshPoly
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.FindNearestMeshPoly(p, halfExtentXZ, halfExtentY, allowUnreachable);

    public List<long> FindIntersectingMeshPolys
    (
        Vector3 p,
        Vector3 halfExtent,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.FindIntersectingMeshPolys(p, halfExtent, allowUnreachable);

    public Vector3? FindNearestPointOnMeshPoly
    (
        Vector3 p,
        long    poly
    ) =>
        GroundSpatial.FindNearestPointOnMeshPoly(p, poly);

    public Vector3? FindNearestPointOnMesh
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.FindNearestPointOnMesh(p, halfExtentXZ, halfExtentY, allowUnreachable);

    public Vector3? FindNearestPointOnMesh
    (
        Vector3 p,
        Vector3 halfExtents,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.FindNearestPointOnMesh(p, halfExtents, allowUnreachable);

    public bool IsReachableOnMesh
    (
        Vector3 from,
        Vector3 to
    ) =>
        GroundSpatial.IsReachable(from, to);

    public Vector3? FindRandomPointOnMeshAroundCircle
    (
        Vector3 center,
        float   maxRadius,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.FindRandomPointOnMeshAroundCircle(center, maxRadius, allowUnreachable);

    public Vector3? FindReachablePointOnFloor
    (
        Vector3 sourcePosition,
        Vector3 p,
        float   halfExtentXZ     = 5,
        bool    allowUnreachable = true
    )
    {
        if (!float.IsFinite(sourcePosition.X) ||
            !float.IsFinite(sourcePosition.Y) ||
            !float.IsFinite(sourcePosition.Z) ||
            !float.IsFinite(p.X)              ||
            !float.IsFinite(p.Y)              ||
            !float.IsFinite(p.Z)              ||
            !float.IsFinite(halfExtentXZ)     ||
            halfExtentXZ < 0)
            return null;

        var flight      = VolumeQuery;
        var sourceVoxel = VoxelMap.INVALID_VOXEL;

        if (flight != null)
        {
            sourceVoxel = FlightSpatial.FindNearestVolumeVoxelSurfaceAware(sourcePosition).Voxel;
            if (sourceVoxel == VoxelMap.INVALID_VOXEL)
                return null;
        }

        return GroundSpatial.QueryFloorPoint
        (
            sourcePosition,
            p,
            halfExtentXZ,
            allowUnreachable,
            flight?.Volume,
            sourceVoxel,
            flight == null ?
                null :
                flight.IsConnected,
            flight == null
        );
    }

    public Vector3? FindPointOnFloor
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        bool    allowUnreachable = true
    ) =>
        GroundSpatial.FindPointOnFloor(p, halfExtentXZ, allowUnreachable);

    public Vector3? FindNearestPointInVolume
    (
        Vector3 sourcePosition,
        Vector3 point,
        float   halfExtentXZ,
        float   halfExtentY
    ) =>
        FlightSpatial.FindNearestPointInVolume(sourcePosition, point, halfExtentXZ, halfExtentY);

    public Vector3? FindNearestPointInVolume
    (
        Vector3 sourcePosition,
        Vector3 point,
        Vector3 halfExtents,
        bool    allowUnreachable
    ) =>
        FlightSpatial.FindNearestPointInVolume(sourcePosition, point, halfExtents, allowUnreachable);

    public bool ContainsPointInVolume
    (
        Vector3 sourcePosition,
        Vector3 point,
        Vector3 halfExtents,
        bool    allowUnreachable
    ) =>
        FlightSpatial.ContainsPointInVolume(sourcePosition, point, halfExtents, allowUnreachable);

    public bool IsReachableInVolume
    (
        Vector3 from,
        Vector3 to
    ) =>
        FlightSpatial.IsReachable(from, to);

    public SurfaceAwareVolumeVoxelResolution FindNearestVolumeVoxelSurfaceAware
    (
        Vector3 point,
        float   halfExtentXZ = 5,
        float   halfExtentY  = 5
    ) =>
        FlightSpatial.FindNearestVolumeVoxelSurfaceAware(point, halfExtentXZ, halfExtentY);

    public ulong FindNearestVolumeVoxel
    (
        Vector3 p,
        float   halfExtentXZ   = 5,
        float   halfExtentY    = 5,
        bool    preferNonBelow = false,
        float?  minCandidateY  = null
    ) =>
        FlightSpatial.FindNearestVolumeVoxel(p, halfExtentXZ, halfExtentY, preferNonBelow, minCandidateY);

    public HashSet<long> FindReachableMeshPolys
    (
        params long[] starting
    ) =>
        GroundSpatial.FindReachableMeshPolys(starting);
}
