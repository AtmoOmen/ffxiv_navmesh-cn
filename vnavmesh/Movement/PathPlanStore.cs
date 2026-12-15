using vnavmesh.Build;
using vnavmesh.Core.Build;
using vnavmesh.Core.Navigation.Models;
using vnavmesh.Query;

namespace vnavmesh.Movement;

public sealed class PathPlanStore : IDisposable
{
    private const int MAX_CACHED_PLANS = 32;

    private readonly NavmeshManager                                     manager;
    private readonly Lock                                               syncRoot = new();
    private readonly Dictionary<ulong, LinkedListNode<CachedPlanEntry>> entries  = [];
    private readonly LinkedList<CachedPlanEntry>                        lruOrder = [];
    private          ulong                                              nextPlanID;

    public PathPlanStore
    (
        NavmeshManager manager
    )
    {
        this.manager                  =  manager;
        this.manager.OnNavmeshChanged += OnNavmeshChanged;
    }

    public void Dispose()
    {
        manager.OnNavmeshChanged -= OnNavmeshChanged;
        Clear();
    }

    public ulong Store
    (
        PostprocessedPath path
    )
    {
        if (!path.Succeeded)
            return 0;

        lock (syncRoot)
        {
            var planID = ++nextPlanID;
            var node   = lruOrder.AddLast(new CachedPlanEntry(planID, path));
            entries[planID] = node;

            while (entries.Count > MAX_CACHED_PLANS &&
                   lruOrder.First is { } oldest)
            {
                lruOrder.RemoveFirst();
                entries.Remove(oldest.Value.PlanID);
            }

            return planID;
        }
    }

    public bool TryConsume
    (
        ulong                 planID,
        out PostprocessedPath path
    )
    {
        if (planID == 0)
        {
            path = null!;
            return false;
        }

        lock (syncRoot)
        {
            if (!entries.Remove(planID, out var node))
            {
                path = null!;
                return false;
            }

            lruOrder.Remove(node);
            path = node.Value.Path;
            return true;
        }
    }

    public void Release
    (
        ulong planID
    )
    {
        if (planID == 0)
            return;

        lock (syncRoot)
        {
            if (entries.Remove(planID, out var node))
                lruOrder.Remove(node);
        }
    }

    public void Clear()
    {
        lock (syncRoot)
        {
            entries.Clear();
            lruOrder.Clear();
        }
    }

    private void OnNavmeshChanged
    (
        Navmesh?      navmesh,
        NavmeshQuery? query
    ) =>
        Clear();

    private readonly record struct CachedPlanEntry
    (
        ulong             PlanID,
        PostprocessedPath Path
    );
}
