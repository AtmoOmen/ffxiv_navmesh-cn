using System.Numerics;
using DotRecast.Detour;
using FFXIVClientStructs.FFXIV.Client.UI.Agent;
using vnavmesh.Core.Build;
using vnavmesh.Core.Navigation.Flight;
using vnavmesh.Core.Navigation.Flight.Models;
using vnavmesh.Core.Navigation.Ground;
using vnavmesh.Core.Navigation.Ground.Models;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Core.Navigation.Planning;
using vnavmesh.Internal;

namespace vnavmesh.Query;

public class NavmeshQuery
{
    private readonly RoutePlanner planner;

    public NavmeshQuery
    (
        Navmesh      navmesh,
        PluginConfig config
    )
    {
        planner = new(navmesh, new(config.PathTolerance), DalamudNavigationLogger.Instance);
    }

    internal Navmesh NavmeshData => planner.NavmeshData;

    internal DtNavMeshQuery MeshQuery => planner.MeshQuery;

    internal VoxelPathfind? VolumeQuery => planner.VolumeQuery;

    internal List<long> LastPath => planner.LastPath;

    internal GroundPathDiagnosticsSnapshot GetGroundDiagnostics() =>
        planner.GetGroundDiagnostics();

    internal void ReleaseRetainedState() =>
        planner.ReleaseRetainedState();

    internal PlannerResult PlanMeshPathDetailed
    (
        Vector3           from,
        Vector3           to,
        float             range,
        CancellationToken cancel,
        Vector3?          avoidCenter = null,
        float             avoidRadius = 0
    ) =>
        planner.PlanMeshPathDetailed(from, to, range, cancel, avoidCenter, avoidRadius);

    internal PlannerResult PlanVolumePathDetailed
    (
        Vector3           from,
        Vector3           to,
        CancellationToken cancel,
        Vector3?          avoidCenter = null,
        float             avoidRadius = 0
    ) =>
        planner.PlanVolumePathDetailed(from, to, cancel, avoidCenter, avoidRadius);

    internal PostprocessedPath Postprocess
    (
        PlannerResult     result,
        CancellationToken cancel
    ) =>
        planner.Postprocess(result, cancel);

    internal PostprocessedPath PostprocessStraightPath
    (
        PlannerResult     result,
        CancellationToken cancel,
        int               straightPathOptions = 0
    ) =>
        planner.PostprocessStraightPath(result, cancel, straightPathOptions);

    internal long FindNearestMeshPoly
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        planner.FindNearestMeshPoly(p, halfExtentXZ, halfExtentY, allowUnreachable);

    internal HashSet<long> FindReachableMeshPolys
    (
        params long[] starting
    ) =>
        planner.FindReachableMeshPolys(starting);

    internal bool IsPointOnMesh
    (
        Vector3 p,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        planner.IsPointOnMesh(p, halfExtentY, allowUnreachable);

    internal Vector3? FindNearestPointOnMesh
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        float   halfExtentY      = 5,
        bool    allowUnreachable = true
    ) =>
        planner.FindNearestPointOnMesh(p, halfExtentXZ, halfExtentY, allowUnreachable);

    internal unsafe bool TryGetFlagMarker
    (
        out Vector3 playerPosition,
        out Vector3 flagMarker
    )
    {
        playerPosition = default;
        flagMarker     = default;

        var map = AgentMap.Instance();
        if (map                  == null ||
            map->FlagMarkerCount == 0    ||
            Service.ObjectTable.LocalPlayer is not { } player)
            return false;

        var marker = map->FlagMapMarkers[0];
        playerPosition = player.Position;
        flagMarker     = new(marker.XFloat, float.MaxValue, marker.YFloat);
        return true;
    }

    internal unsafe Vector3? FindFlagPoint() =>
        TryGetFlagMarker(out var playerPosition, out var flagMarker) ?
            planner.FindReachablePointOnFloor(playerPosition, flagMarker, 0) :
            null;

    internal Vector3? FindReachablePointOnFloor
    (
        Vector3 sourcePosition,
        Vector3 p,
        float   halfExtentXZ     = 5,
        bool    allowUnreachable = true
    ) =>
        planner.FindReachablePointOnFloor(sourcePosition, p, halfExtentXZ, allowUnreachable);

    internal Vector3? FindReachablePointOnFloor
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        bool    allowUnreachable = true
    )
    {
        if (Service.ObjectTable.LocalPlayer is not { } player)
            return null;

        return planner.FindReachablePointOnFloor(player.Position, p, halfExtentXZ, allowUnreachable);
    }

    internal Vector3? FindNearestPointInVolume
    (
        Vector3 point,
        float   halfExtentXZ,
        float   halfExtentY
    )
    {
        if (Service.ObjectTable.LocalPlayer is not { } player)
            return null;

        return planner.FindNearestPointInVolume(player.Position, point, halfExtentXZ, halfExtentY);
    }

    internal Vector3? FindRandomPointOnMeshAroundCircle
    (
        Vector3 center,
        float   maxRadius,
        bool    allowUnreachable = true
    ) =>
        planner.FindRandomPointOnMeshAroundCircle(center, maxRadius, allowUnreachable);

    internal Vector3? FindPointOnFloor
    (
        Vector3 p,
        float   halfExtentXZ     = 5,
        bool    allowUnreachable = true
    ) =>
        planner.FindPointOnFloor(p, halfExtentXZ, allowUnreachable);

    internal SurfaceAwareVolumeVoxelResolution FindNearestVolumeVoxelSurfaceAware
    (
        Vector3 point,
        float   halfExtentXZ = 5,
        float   halfExtentY  = 5
    ) =>
        planner.FindNearestVolumeVoxelSurfaceAware(point, halfExtentXZ, halfExtentY);

    internal ulong FindNearestVolumeVoxel
    (
        Vector3 p,
        float   halfExtentXZ   = 5,
        float   halfExtentY    = 5,
        bool    preferNonBelow = false,
        float?  minCandidateY  = null
    ) =>
        planner.FindNearestVolumeVoxel(p, halfExtentXZ, halfExtentY, preferNonBelow, minCandidateY);
}
