using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;

namespace QuantumDynamix.Geometry;

/// <summary>An indexed object with a stable numeric ID and caller-supplied conservative bounds.</summary>
public readonly record struct SpatialItem<T>(long Id, AxisAlignedBox3d Bounds, T Value);

/// <summary>Number of overlapping objects and number of IDs copied to a caller-owned buffer.</summary>
public readonly record struct SpatialOverlapCount(int Total, int Written);

/// <summary>An indexed box and its conservative proximity lower bound in metres.</summary>
public readonly record struct NearestSpatialBounds<T>(SpatialItem<T> Item, double DistanceLowerBound);

/// <summary>Immutable deterministic median-split BVH for conservative boxes, with topology-preserving refits.</summary>
public sealed class SpatialIndex3d<T>
{
    internal readonly record struct Node(AxisAlignedBox3d Bounds, int Left, int Right, int Item);
    private readonly SpatialItem<T>[] items;
    private readonly Node[] nodes;
    private readonly Dictionary<long, int> indexes;

    /// <summary>Copies entries. IDs must be unique within the index.</summary>
    public SpatialIndex3d(IEnumerable<SpatialItem<T>> items)
    {
        ArgumentNullException.ThrowIfNull(items);
        this.items = items.OrderBy(x => x.Id).ToArray();
        indexes = this.items.Select((item, i) => (item.Id, i)).ToDictionary(x => x.Id, x => x.i);
        nodes = new Node[this.items.Length == 0 ? 0 : checked(this.items.Length * 2 - 1)];
        int[] order = Enumerable.Range(0, this.items.Length).ToArray();
        int offset = 0;
        if (order.Length > 0) { Build(0, order.Length); }

        int Build(int first, int count)
        {
            int index = offset++;
            AxisAlignedBox3d bounds = this.items[order[first]].Bounds;
            for (int i = first + 1; i < first + count; i++) { bounds = bounds.Union(this.items[order[i]].Bounds); }
            if (count == 1) { nodes[index] = new(bounds, -1, -1, order[first]); return index; }
            int axis = LongestAxis(bounds);
            Array.Sort(order, first, count, Comparer<int>.Create((a, b) =>
            {
                int compare = Center(this.items[a].Bounds, axis).CompareTo(Center(this.items[b].Bounds, axis));
                return compare == 0 ? this.items[a].Id.CompareTo(this.items[b].Id) : compare;
            }));
            int middle = count / 2;
            int left = Build(first, middle);
            int right = Build(first + middle, count - middle);
            nodes[index] = new(bounds, left, right, -1);
            return index;
        }
    }

    private SpatialIndex3d(SpatialItem<T>[] items, Node[] nodes, Dictionary<long, int> indexes)
    { this.items = items; this.nodes = nodes; this.indexes = indexes; }

    /// <summary>Gets the number of indexed objects.</summary>
    public int Count => items.Length;

    /// <summary>Gets the union of all indexed bounds, or null for an empty index.</summary>
    public AxisAlignedBox3d? Bounds => Root < 0 ? null : nodes[0].Bounds;

    /// <summary>Looks up an object by ID.</summary>
    public bool TryGetItem(long id, out SpatialItem<T> item)
    {
        bool found = indexes.TryGetValue(id, out int index);
        item = found ? items[index] : default;
        return found;
    }

    /// <summary>Returns a new index with replacement bounds for known IDs and the original split topology.</summary>
    public SpatialIndex3d<T> Refit(IEnumerable<SpatialItem<T>> updates)
    {
        ArgumentNullException.ThrowIfNull(updates);
        var replacement = (SpatialItem<T>[])items.Clone();
        var seen = new HashSet<long>();
        foreach (var item in updates)
        {
            if (!indexes.TryGetValue(item.Id, out int i) || !seen.Add(item.Id))
            { throw new ArgumentException("A refit requires known, unique IDs.", nameof(updates)); }
            replacement[i] = item;
        }
        var tree = (Node[])nodes.Clone();
        for (int i = tree.Length - 1; i >= 0; i--)
        {
            Node node = tree[i];
            tree[i] = node with { Bounds = node.Item >= 0 ? replacement[node.Item].Bounds
                : tree[node.Left].Bounds.Union(tree[node.Right].Bounds) };
        }
        return new(replacement, tree, indexes);
    }

    /// <summary>Inserts or replaces entries and removes requested known IDs, rebuilding if the set of IDs changes.</summary>
    public SpatialIndex3d<T> Update(IEnumerable<SpatialItem<T>> entries, IEnumerable<long> removals)
    {
        ArgumentNullException.ThrowIfNull(entries);
        ArgumentNullException.ThrowIfNull(removals);
        var updated = entries.ToDictionary(item => item.Id);
        long[] removed = removals.ToArray();
        if (removed.Length == 0 && updated.Keys.All(indexes.ContainsKey)) { return Refit(updated.Values); }
        var next = items.ToDictionary(item => item.Id);
        foreach (long id in removed)
        {
            if (!next.Remove(id) || updated.ContainsKey(id))
            { throw new ArgumentException("Remove each known ID at most once and do not replace an ID being removed.", nameof(removals)); }
        }
        foreach (var item in updated.Values) { next[item.Id] = item; }
        return new(next.Values);
    }

    /// <summary>Finds closed-box overlaps. Reports the full match count even when the output span is too short.</summary>
    public SpatialOverlapCount QueryOverlaps(AxisAlignedBox3d query, Span<long> destination)
    {
        if (Root < 0) { return default; }
        Span<int> pending = stackalloc int[64];
        pending[0] = Root;
        int next = 1;
        int count = 0;
        while (next > 0)
        {
            Node node = nodes[pending[--next]];
            if (!node.Bounds.Overlaps(query)) { continue; }
            if (node.Item >= 0)
            {
                if (count < destination.Length) { destination[count] = items[node.Item].Id; }
                count++;
            }
            else
            {
                pending[next++] = node.Right;
                pending[next++] = node.Left;
            }
        }
        return new(count, System.Math.Min(count, destination.Length));
    }

    /// <summary>Writes one broad-phase overlap count per query into caller-owned storage.</summary>
    public void CountOverlaps(ReadOnlySpan<AxisAlignedBox3d> queries, Span<int> counts)
    {
        if (counts.Length < queries.Length) { throw new ArgumentException("The destination is too short.", nameof(counts)); }
        for (int i = 0; i < queries.Length; i++) { counts[i] = QueryOverlaps(queries[i], []).Total; }
    }

    /// <summary>Ranks indexed boxes by conservative distance lower bound, using smallest ID on a tie.</summary>
    /// <remarks>Use a narrow-phase geometry query to decide distance to actual geometry.</remarks>
    public NearestSpatialBounds<T>? NearestBounds(Vector3d point)
    {
        if (Root < 0) { return null; }
        var query = new AxisAlignedBox3d(point, point);
        Span<int> pending = stackalloc int[64];
        pending[0] = Root;
        int next = 1;
        double best = double.PositiveInfinity;
        int bestIndex = -1;
        while (next > 0)
        {
            Node node = nodes[pending[--next]];
            double d = node.Bounds.DistanceLowerBound(query);
            if (d > best) { continue; }
            if (node.Item >= 0)
            {
                if (bestIndex < 0 || d < best || items[node.Item].Id < items[bestIndex].Id)
                { best = d; bestIndex = node.Item; }
            }
            else
            {
                int left = node.Left;
                int right = node.Right;
                if (nodes[left].Bounds.DistanceLowerBound(query) > nodes[right].Bounds.DistanceLowerBound(query))
                { (left, right) = (right, left); }
                pending[next++] = right;
                pending[next++] = left;
            }
        }
        return new(items[bestIndex], best);
    }

    internal int Root => nodes.Length == 0 ? -1 : 0;
    internal Node At(int node) => nodes[node];
    internal SpatialItem<T> Leaf(int index) => items[index];

    private static int LongestAxis(AxisAlignedBox3d box)
    {
        double x = box.Maximum.X * 0.5 - box.Minimum.X * 0.5;
        double y = box.Maximum.Y * 0.5 - box.Minimum.Y * 0.5;
        double z = box.Maximum.Z * 0.5 - box.Minimum.Z * 0.5;
        return x >= y && x >= z ? 0 : y >= z ? 1 : 2;
    }

    private static double Center(AxisAlignedBox3d box, int axis) => axis switch
    {
        0 => box.Minimum.X * 0.5 + box.Maximum.X * 0.5,
        1 => box.Minimum.Y * 0.5 + box.Maximum.Y * 0.5,
        _ => box.Minimum.Z * 0.5 + box.Maximum.Z * 0.5
    };
}
