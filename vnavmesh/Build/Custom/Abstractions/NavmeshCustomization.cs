using System.Numerics;
using DotRecast.Core.Numerics;
using DotRecast.Detour;
using Lumina.Excel.Sheets;
using vnavmesh.Build.Scene;
using vnavmesh.Core.Build;
using vnavmesh.Core.Build.Ground;
using vnavmesh.Core.Build.Ground.Enums;
using vnavmesh.Core.Build.Ground.Models;
using vnavmesh.Core.Extensions;

namespace vnavmesh.Build.Custom.Abstractions;

using static DtDetour;

public class NavmeshCustomization
{
    private static readonly NavmeshSettings DefaultSettings = new();

    #region 覆写

    public virtual int Version => 0;

    public virtual NavmeshSettings GetBuildSettings
    (
        SceneDefinition definition
    )
    {
        var settings = new NavmeshSettings();
        ApplyBuildSettings(definition, settings);
        return settings;
    }

    // 野外、无人岛、云冠群岛
    public virtual bool IsFlyingSupported
    (
        SceneDefinition definition
    ) =>
        Service.LuminaRow<TerritoryType>(definition.TerritoryID)?.TerritoryIntendedUse.RowId is 1 or 49 or 47;

    public virtual void CustomizeScene
    (
        SceneExtractor scene
    )
    {
    }

    public virtual void CustomizeBuildProfile
    (
        SceneDefinition     definition,
        NavmeshBuildProfile profile
    )
    {
    }

    public virtual void CustomizeBuildSettings
    (
        SceneDefinition definition,
        NavmeshSettings settings
    )
    {
    }

    public virtual void CustomizeSettings
    (
        DtNavMeshCreateParams config
    )
    {
    }

    public virtual void CustomizeMesh
    (
        Navmesh    mesh,
        List<uint> festivalLayers
    )
    {
    }

    #endregion

    #region 保护

    protected NavmeshSettings Settings = new();

    protected static void LinkPoints
    (
        Navmesh                      meshData,
        Vector3                      startPos,
        Vector3                      endPos,
        bool                         bidirectional    = false,
        NavmeshLinkTraversalProfile? traversalProfile = null
    ) =>
        LinkPoints(meshData, startPos, endPos, NavmeshArea.Teleport, NavmeshPolyFlags.Teleport, NavmeshOffMeshKind.Teleport, bidirectional, traversalProfile);

    protected static void LinkShortcut
    (
        Navmesh                      meshData,
        Vector3                      startPos,
        Vector3                      endPos,
        bool                         bidirectional    = false,
        NavmeshLinkTraversalProfile? traversalProfile = null
    ) =>
        LinkPoints(meshData, startPos, endPos, NavmeshArea.Shortcut, NavmeshPolyFlags.Shortcut, NavmeshOffMeshKind.Shortcut, bidirectional, traversalProfile);

    protected static void LinkClientPath
    (
        Navmesh                      meshData,
        Vector3                      startPos,
        Vector3                      endPos,
        bool                         bidirectional    = false,
        NavmeshLinkTraversalProfile? traversalProfile = null
    ) =>
        LinkPoints(meshData, startPos, endPos, NavmeshArea.ClientPath, NavmeshPolyFlags.ClientPath, NavmeshOffMeshKind.ClientPath, bidirectional, traversalProfile);

    protected internal virtual void ApplyBuildSettings
    (
        SceneDefinition definition,
        NavmeshSettings settings
    )
    {
        ApplyLegacySettingsOverrides(settings);

        var profile = new NavmeshBuildProfile();
        CustomizeBuildProfile(definition, profile);
        profile.ApplyTo(settings);
        CustomizeBuildSettings(definition, settings);
    }

    #endregion

    private void ApplyLegacySettingsOverrides
    (
        NavmeshSettings settings
    )
    {
        if (Settings.CellSize != DefaultSettings.CellSize)
            settings.CellSize = Settings.CellSize;
        if (Settings.CellHeight != DefaultSettings.CellHeight)
            settings.CellHeight = Settings.CellHeight;
        if (Settings.AgentHeight != DefaultSettings.AgentHeight)
            settings.AgentHeight = Settings.AgentHeight;
        if (Settings.AgentRadius != DefaultSettings.AgentRadius)
            settings.AgentRadius = Settings.AgentRadius;
        if (Settings.AgentMaxClimb != DefaultSettings.AgentMaxClimb)
            settings.AgentMaxClimb = Settings.AgentMaxClimb;
        if (Settings.AgentMaxSlopeDeg != DefaultSettings.AgentMaxSlopeDeg)
            settings.AgentMaxSlopeDeg = Settings.AgentMaxSlopeDeg;
        if (Settings.Filtering != DefaultSettings.Filtering)
            settings.Filtering = Settings.Filtering;
        if (Settings.RegionMinSize != DefaultSettings.RegionMinSize)
            settings.RegionMinSize = Settings.RegionMinSize;
        if (Settings.RegionMergeSize != DefaultSettings.RegionMergeSize)
            settings.RegionMergeSize = Settings.RegionMergeSize;
        if (Settings.Partitioning != DefaultSettings.Partitioning)
            settings.Partitioning = Settings.Partitioning;
        if (Settings.PolyMaxEdgeLen != DefaultSettings.PolyMaxEdgeLen)
            settings.PolyMaxEdgeLen = Settings.PolyMaxEdgeLen;
        if (Settings.PolyMaxSimplificationError != DefaultSettings.PolyMaxSimplificationError)
            settings.PolyMaxSimplificationError = Settings.PolyMaxSimplificationError;
        if (Settings.PolyMaxVerts != DefaultSettings.PolyMaxVerts)
            settings.PolyMaxVerts = Settings.PolyMaxVerts;
        if (Settings.DetailSampleDist != DefaultSettings.DetailSampleDist)
            settings.DetailSampleDist = Settings.DetailSampleDist;
        if (Settings.DetailMaxSampleError != DefaultSettings.DetailMaxSampleError)
            settings.DetailMaxSampleError = Settings.DetailMaxSampleError;
        if (Settings.FastBuild != DefaultSettings.FastBuild)
            settings.FastBuild = Settings.FastBuild;
        if (Settings.GenerateEdgeClimbLinks != DefaultSettings.GenerateEdgeClimbLinks)
            settings.GenerateEdgeClimbLinks = Settings.GenerateEdgeClimbLinks;
        if (Settings.GenerateEdgeJumpLinks != DefaultSettings.GenerateEdgeJumpLinks)
            settings.GenerateEdgeJumpLinks = Settings.GenerateEdgeJumpLinks;
        if (Settings.GroundTolerance != DefaultSettings.GroundTolerance)
            settings.GroundTolerance = Settings.GroundTolerance;
        if (Settings.ClimbDownMaxHeight != DefaultSettings.ClimbDownMaxHeight)
            settings.ClimbDownMaxHeight = Settings.ClimbDownMaxHeight;
        if (Settings.ClimbDownMinHeight != DefaultSettings.ClimbDownMinHeight)
            settings.ClimbDownMinHeight = Settings.ClimbDownMinHeight;
        if (Settings.EdgeJumpMaxDrop != DefaultSettings.EdgeJumpMaxDrop)
            settings.EdgeJumpMaxDrop = Settings.EdgeJumpMaxDrop;
        if (Settings.EdgeJumpMinDrop != DefaultSettings.EdgeJumpMinDrop)
            settings.EdgeJumpMinDrop = Settings.EdgeJumpMinDrop;
        if (Settings.GroundTileSize != DefaultSettings.GroundTileSize)
            settings.GroundTileSize = Settings.GroundTileSize;
        if (Settings.GroundTileCountMax != DefaultSettings.GroundTileCountMax)
            settings.GroundTileCountMax = Settings.GroundTileCountMax;
        if (Settings.VolumeCellSize != DefaultSettings.VolumeCellSize)
            settings.VolumeCellSize = Settings.VolumeCellSize;
        if (!Settings.VolumeCellHeight.Equals(DefaultSettings.VolumeCellHeight))
            settings.VolumeCellHeight = Settings.VolumeCellHeight;
        if (Settings.VolumeVerticalPadding != DefaultSettings.VolumeVerticalPadding)
            settings.VolumeVerticalPadding = Settings.VolumeVerticalPadding;
        if (Settings.VolumeWallThickenNormalYThreshold != DefaultSettings.VolumeWallThickenNormalYThreshold)
            settings.VolumeWallThickenNormalYThreshold = Settings.VolumeWallThickenNormalYThreshold;
        if (Settings.VolumeWallThickenHorizontalRadius != DefaultSettings.VolumeWallThickenHorizontalRadius)
            settings.VolumeWallThickenHorizontalRadius = Settings.VolumeWallThickenHorizontalRadius;
        if (Settings.VolumeThinWallStripNormalYThreshold != DefaultSettings.VolumeThinWallStripNormalYThreshold)
            settings.VolumeThinWallStripNormalYThreshold = Settings.VolumeThinWallStripNormalYThreshold;
        if (Settings.VolumeThinWallStripMaxProjectedThickness != DefaultSettings.VolumeThinWallStripMaxProjectedThickness)
            settings.VolumeThinWallStripMaxProjectedThickness = Settings.VolumeThinWallStripMaxProjectedThickness;
        if (Settings.VolumeThinWallStripBaseRadius != DefaultSettings.VolumeThinWallStripBaseRadius)
            settings.VolumeThinWallStripBaseRadius = Settings.VolumeThinWallStripBaseRadius;
        if (Settings.VolumeThinWallStripExtraPadding != DefaultSettings.VolumeThinWallStripExtraPadding)
            settings.VolumeThinWallStripExtraPadding = Settings.VolumeThinWallStripExtraPadding;
    }

    private static void LinkPoints
    (
        Navmesh                      meshData,
        Vector3                      startPos,
        Vector3                      endPos,
        NavmeshArea                  area,
        NavmeshPolyFlags             flags,
        NavmeshOffMeshKind           kind,
        bool                         bidirectional    = false,
        NavmeshLinkTraversalProfile? traversalProfile = null
    )
    {
        var mesh = meshData.Mesh;
        var (startRef, startTile, startPoly, projectedStart) = ResolvePointPoly(mesh, startPos);
        var (endRef, endTile, endPoly, projectedEnd)         = ResolvePointPoly(mesh, endPos);
        LinkResolvedPoints
            (meshData, startRef, startTile, startPoly, endRef, endTile, endPoly, projectedStart, projectedEnd, area, flags, kind, bidirectional, traversalProfile);
    }

    private static void LinkResolvedPoints
    (
        Navmesh                      meshData,
        long                         startRef,
        DtMeshTile                   startTile,
        DtPoly                       startPoly,
        long                         endRef,
        DtMeshTile                   endTile,
        DtPoly                       endPoly,
        RcVec3f                      projectedStart,
        RcVec3f                      projectedEnd,
        NavmeshArea                  area,
        NavmeshPolyFlags             flags,
        NavmeshOffMeshKind           kind,
        bool                         bidirectional    = false,
        NavmeshLinkTraversalProfile? traversalProfile = null
    )
    {
        var mesh        = meshData.Mesh;
        var polyIndex   = startTile.data.header.polyCount;
        var vertexIndex = startTile.data.header.vertCount;
        var offMeshPoly = new DtPoly(polyIndex, mesh.GetMaxVertsPerPoly())
        {
            firstLink = DT_NULL_LINK,
            vertCount = 2,
            flags     = (int)flags
        };
        offMeshPoly.SetArea((int)area);
        offMeshPoly.SetPolyType(DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION);
        offMeshPoly.verts[0] = (ushort)vertexIndex;
        offMeshPoly.verts[1] = (ushort)(vertexIndex + 1);

        startTile.data.header.polyCount       += 1;
        startTile.data.header.vertCount       += 2;
        startTile.data.header.offMeshConCount += 1;
        Array.Resize(ref startTile.data.polys,       startTile.data.header.polyCount);
        Array.Resize(ref startTile.data.verts,       startTile.data.header.vertCount * 3);
        Array.Resize(ref startTile.data.offMeshCons, startTile.data.header.offMeshConCount);

        startTile.data.polys[^1]                          = offMeshPoly;
        startTile.data.verts[vertexIndex * 3]             = projectedStart.X;
        startTile.data.verts[(vertexIndex * 3) + 1]       = projectedStart.Y;
        startTile.data.verts[(vertexIndex * 3) + 2]       = projectedStart.Z;
        startTile.data.verts[(vertexIndex + 1) * 3]       = projectedEnd.X;
        startTile.data.verts[((vertexIndex + 1) * 3) + 1] = projectedEnd.Y;
        startTile.data.verts[((vertexIndex + 1) * 3) + 2] = projectedEnd.Z;

        var offMeshConnection = new DtOffMeshConnection
        {
            poly = polyIndex,
            rad  = 0.5f,
            flags = bidirectional ?
                        DT_OFFMESH_CON_BIDIR :
                        0,
            side   = DtNavMeshBuilder.ClassifyOffMeshPoint(projectedEnd, startTile.data.header.bmin, startTile.data.header.bmax),
            userId = 0
        };
        offMeshConnection.pos[0]       = projectedStart;
        offMeshConnection.pos[1]       = projectedEnd;
        startTile.data.offMeshCons[^1] = offMeshConnection;

        var offMeshRef = EncodePolyId(DecodePolyIdSalt(startRef), startTile.index, polyIndex);
        meshData.RegisterOffMeshLink
        (
            offMeshRef,
            new(projectedStart.ToSystem(), projectedEnd.ToSystem(), kind, bidirectional, 0, traversalProfile),
            true
        );

        ref var storedOffMeshPoly = ref startTile.data.polys[^1];
        ref var storedStartPoly   = ref startTile.data.polys[startPoly.index];

        var     idx   = AllocLink(startTile);
        ref var link0 = ref startTile.links[idx];
        link0.refs                  = startRef;
        link0.edge                  = 0;
        link0.side                  = 0xff;
        link0.bmin                  = link0.bmax = 0;
        link0.next                  = storedOffMeshPoly.firstLink;
        storedOffMeshPoly.firstLink = idx;

        idx = AllocLink(startTile);
        ref var link1 = ref startTile.links[idx];
        link1.refs                = offMeshRef;
        link1.edge                = 0xff;
        link1.side                = 0xff;
        link1.bmin                = link1.bmax = 0;
        link1.next                = storedStartPoly.firstLink;
        storedStartPoly.firstLink = idx;

        idx = AllocLink(startTile);
        ref var link2 = ref startTile.links[idx];
        link2.refs                  = endRef;
        link2.edge                  = 1;
        link2.side                  = (byte)offMeshConnection.side;
        link2.bmin                  = link2.bmax = 0;
        link2.next                  = storedOffMeshPoly.firstLink;
        storedOffMeshPoly.firstLink = idx;

        if (bidirectional)
        {
            var reverseSide = offMeshConnection.side == 0xff ?
                                  (byte)0xff :
                                  (byte)DtUtils.OppositeTile(offMeshConnection.side);
            ref var storedEndPoly = ref endTile.data.polys[endPoly.index];
            idx = AllocLink(endTile);
            ref var link3 = ref endTile.links[idx];
            link3.refs              = offMeshRef;
            link3.edge              = 0xff;
            link3.side              = reverseSide;
            link3.bmin              = link3.bmax = 0;
            link3.next              = storedEndPoly.firstLink;
            storedEndPoly.firstLink = idx;
        }
    }

    private static (long PolyRef, DtMeshTile Tile, DtPoly Poly, RcVec3f ProjectedPoint) ResolvePointPoly
    (
        DtNavMesh mesh,
        Vector3   pos
    )
    {
        var query = new DtNavMeshQuery(mesh);

        var status = query.FindNearestPoly(pos.ToRecast(), new(5, 5, 5), new DtQueryDefaultFilter(), out var polyRef, out var projectedPoint, out _);
        if (status.Failed() || polyRef == 0)
            throw new ArgumentException($"无法为传送端点定位地面多边形: {pos:f3}");

        mesh.GetTileAndPolyByRefUnsafe(polyRef, out var tile, out var poly);
        return (polyRef, tile, poly, projectedPoint);
    }

    private static int AllocLink
    (
        DtMeshTile tile
    )
    {
        if (tile.linksFreeList == DT_NULL_LINK)
            throw new InvalidOperationException("导航网格链接池已耗尽");

        var linkIndex = tile.linksFreeList;
        tile.linksFreeList = tile.links[linkIndex].next;
        return linkIndex;
    }
}
