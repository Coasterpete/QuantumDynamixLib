using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Geometry;

/// <summary>A sided point on one operand. U and V are absent for a supplied query point.</summary>
public readonly record struct GeometryPointWitness(Vector3d Position, double? U = null, double? V = null,
    EvaluationSide USide = EvaluationSide.Automatic, EvaluationSide VSide = EvaluationSide.Automatic);

/// <summary>Corresponding points on the two inputs of a proximity query.</summary>
public readonly record struct DistanceWitness(GeometryPointWitness First, GeometryPointWitness Second);

/// <summary>A remaining region tuple in a geometric search. A point operand has no parameter region.</summary>
public readonly record struct GeometrySearchRegion(GeometryRegion? First, GeometryRegion? Second);

/// <summary>A conservative distance bracket and an optional evaluated witness.</summary>
public sealed class GeometryDistanceResult
{
    internal GeometryDistanceResult(GeometryStop stop, double lower, double? upper, DistanceWitness? witness,
        IEnumerable<GeometrySearchRegion> pending, int samples, int work)
    {
        Stop = stop; LowerBound = lower; UpperBound = upper; Witness = witness;
        UnresolvedRegions = Array.AsReadOnly(pending.ToArray()); CandidateCount = samples; WorkUsed = work;
    }

    /// <summary>Gets termination and whether the global distance tolerance was established.</summary>
    public GeometryStop Stop { get; }
    /// <summary>Gets a conservative lower bound in metres over the full search domain.</summary>
    public double LowerBound { get; }
    /// <summary>Gets a conservative upper bound in metres from the best evaluated witness, when available.</summary>
    public double? UpperBound { get; }
    /// <summary>Gets the best available sided witness. Reported witness coordinates are FP64 representatives.</summary>
    public DistanceWitness? Witness { get; }
    /// <summary>Gets remaining regions unless the requested global distance tolerance was established.</summary>
    public IReadOnlyList<GeometrySearchRegion> UnresolvedRegions { get; }
    /// <summary>Gets the number of evaluated witness candidates.</summary>
    public int CandidateCount { get; }
    /// <summary>Gets charged work.</summary>
    public int WorkUsed { get; }
}

/// <summary>Conservative spatial proximity queries over positive-weight spline curves and surfaces.</summary>
public static partial class SplineProximity
{
    /// <summary>Brackets the global point-to-curve distance in metres to an absolute distance tolerance.</summary>
    public static GeometryDistanceResult ClosestPoint(SplineCurve3d curve, Vector3d point, double tolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return Search(tolerance, budget, cancellationToken, work => CurveRoot(curve, work), _ => new(new Shape(Point: point)),
            new(new(new(curve.Minimum, curve.Maximum)), null));
    }

    /// <summary>Brackets the global point-to-surface distance in metres to an absolute distance tolerance.</summary>
    public static GeometryDistanceResult ClosestPoint(SplineSurface3d surface, Vector3d point, double tolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return Search(tolerance, budget, cancellationToken, work => SurfaceRoot(surface, work), _ => new(new Shape(Point: point)),
            new(SurfaceRegion(surface), null));
    }

    /// <summary>Brackets the global minimum curve-to-curve distance in metres to an absolute distance tolerance.</summary>
    public static GeometryDistanceResult MinimumDistance(SplineCurve3d first, SplineCurve3d second, double tolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        return Search(tolerance, budget, cancellationToken, work => CurveRoot(first, work), work => CurveRoot(second, work),
            new(new(new(first.Minimum, first.Maximum)), new(new(second.Minimum, second.Maximum))));
    }

    /// <summary>Brackets the global curve-to-surface distance in metres. A small distance is a proximity witness.</summary>
    public static GeometryDistanceResult MinimumDistance(SplineCurve3d curve, SplineSurface3d surface, double tolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(surface);
        return Search(tolerance, budget, cancellationToken, work => CurveRoot(curve, work), work => SurfaceRoot(surface, work),
            new(new(new(curve.Minimum, curve.Maximum)), SurfaceRegion(surface)));
    }

    /// <summary>Brackets the distance from a curve to a closed axis-aligned solid box.</summary>
    public static GeometryDistanceResult MinimumDistance(SplineCurve3d curve, AxisAlignedBox3d obstacle, double tolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return Search(tolerance, budget, cancellationToken, work => CurveRoot(curve, work), _ => new(new Shape(SolidBox: obstacle)),
            new(new(new(curve.Minimum, curve.Maximum)), null));
    }

    private static GeometryRegion SurfaceRegion(SplineSurface3d s) =>
        new(new(s.UAxis.Minimum, s.UAxis.Maximum), new(s.VAxis.Minimum, s.VAxis.Maximum));

    private static GeometryDistanceResult Search(double tolerance, GeometryBudget? budget, CancellationToken token,
        Func<GeometryWork, Branch> first, Func<GeometryWork, Branch> second, GeometrySearchRegion whole)
    {
        ValidateTolerance(tolerance);
        var work = new GeometryWork(budget, token);
        var pending = new PriorityQueue<Pair, (double Lower, int Order)>();
        var terminal = new List<(GeometrySearchRegion Region, double Lower)>();
        Pair? current = null;
        double currentLower = 0;
        double terminalLower = double.PositiveInfinity;
        double best = double.PositiveInfinity;
        DistanceWitness? witness = null;
        int count = 0;
        int order = 0;
        bool initialized = false;
        GeometryStop stop = GeometryStop.Complete;
        try
        {
            Enqueue(new(first(work), second(work)));
            initialized = true;
            while (pending.TryDequeue(out Pair pair, out var priority))
            {
                current = pair;
                currentLower = priority.Lower;
                work.Charge(1);
                if (priority.Lower >= best) { current = null; continue; }
                if (Within(best, System.Math.Min(terminalLower, priority.Lower), tolerance)) { break; }

                if (pair.A.IsLeaf && pair.B.IsLeaf)
                {
                    work.Charge(pair.A.Shape!.SampleCost + pair.B.Shape!.SampleCost);
                    Probe(pair.A.Shape, pair.B.Shape);
                    if (Within(best, System.Math.Min(terminalLower, priority.Lower), tolerance)) { break; }
                }

                if (!Expand(pair, work, Enqueue))
                {
                    terminal.Add((Region(pair, whole), priority.Lower));
                    terminalLower = System.Math.Min(terminalLower, priority.Lower);
                }
                current = null;
            }
        }
        catch (GeometryHalt e) { stop = e.Stop; }
        catch (ArithmeticException) { stop = GeometryStop.NumericalFailure; }
        catch (ArgumentOutOfRangeException) { stop = GeometryStop.NumericalFailure; }

        var unresolved = terminal.ToList();
        if (current.HasValue) { unresolved.Add((Region(current.Value, whole), currentLower)); }
        unresolved.AddRange(pending.UnorderedItems.Select(x => (Region(x.Element, whole), x.Priority.Lower)));
        if (!initialized) { unresolved.Add((whole, 0)); }
        double lower = System.Math.Min(best, unresolved.Count == 0 ? best : unresolved.Min(x => x.Lower));
        if (!double.IsFinite(lower)) { lower = 0; }
        if (stop == GeometryStop.Complete && !Within(best, lower, tolerance)) { stop = GeometryStop.Unresolved; }
        return new(stop, lower, double.IsFinite(best) ? best : null, witness,
            stop == GeometryStop.Complete ? [] : unresolved.Select(x => x.Region).Distinct(), count, work.Used);

        void Enqueue(Pair pair)
        {
            work.Charge(1);
            double floor = pair.A.Bounds.DistanceLowerBound(pair.B.Bounds);
            if (floor < best) { pending.Enqueue(pair, (floor, order++)); }
        }

        void Probe(Shape a, Shape b)
        {
            var left = a.Sample(0);
            var right = b.Sample(0, left.Witness.Position);
            Observe(left, right);
            if (a.Curve is not null)
            {
                var start = a.Sample(-1);
                var end = a.Sample(1);
                Observe(start, b.Sample(0, start.Witness.Position));
                Observe(end, b.Sample(0, end.Witness.Position));
            }
            if (b.Curve is not null)
            {
                Observe(left, b.Sample(-1));
                Observe(left, b.Sample(1));
            }
        }

        void Observe((GeometryPointWitness Witness, EnclosedVector Point) a, (GeometryPointWitness Witness, EnclosedVector Point) b)
        {
            count++;
            double value = (a.Point - b.Point).Norm().High;
            if (value < best)
            { best = value; witness = new(a.Witness, b.Witness); }
        }
    }

    private static bool Expand(Pair pair, GeometryWork work, Action<Pair> enqueue)
    {
        bool aTree = !pair.A.IsLeaf;
        bool bTree = !pair.B.IsLeaf;
        if (aTree || bTree)
        {
            bool splitA = aTree && (!bTree || Size(pair.A.Bounds) >= Size(pair.B.Bounds));
            var (left, right) = (splitA ? pair.A : pair.B).Descend();
            enqueue(splitA ? new(left, pair.B) : new(pair.A, left));
            if (right.HasValue) { enqueue(splitA ? new(right.Value, pair.B) : new(pair.A, right.Value)); }
            return true;
        }

        bool splitLeft = pair.A.CanSplit(work.Budget) && (!pair.B.CanSplit(work.Budget) || Size(pair.A.Bounds) >= Size(pair.B.Bounds));
        Branch chosen = splitLeft ? pair.A : pair.B;
        if (!chosen.CanSplit(work.Budget)) { return false; }
        work.Charge(chosen.Shape!.SampleCost);
        var (a, b) = chosen.Split(work.Budget);
        enqueue(splitLeft ? new(a, pair.B) : new(pair.A, a));
        enqueue(splitLeft ? new(b, pair.B) : new(pair.A, b));
        return true;
    }

    private static GeometrySearchRegion Region(Pair pair, GeometrySearchRegion fallback) =>
        new(pair.A.IsLeaf ? pair.A.Shape!.Region : fallback.First, pair.B.IsLeaf ? pair.B.Shape!.Region : fallback.Second);

    private static bool Within(double upper, double lower, double tolerance) => double.IsFinite(upper)
        && Enclosure.Subtract(QuantumDynamix.Mathematics.Interval.Point(upper), QuantumDynamix.Mathematics.Interval.Point(lower)).High <= tolerance;

    private static double Size(AxisAlignedBox3d box) => System.Math.Max(box.Maximum.X * 0.5 - box.Minimum.X * 0.5,
        System.Math.Max(box.Maximum.Y * 0.5 - box.Minimum.Y * 0.5, box.Maximum.Z * 0.5 - box.Minimum.Z * 0.5));

    private static void ValidateTolerance(double tolerance)
    {
        if (!(tolerance > 0) || !double.IsFinite(tolerance)) { throw new ArgumentOutOfRangeException(nameof(tolerance)); }
    }

    private static Branch CurveRoot(SplineCurve3d curve, GeometryWork work) =>
        Index(BezierEnclosures.Extract(curve, work).Select(s => new Shape(Curve: s)), work);
    private static Branch SurfaceRoot(SplineSurface3d surface, GeometryWork work) =>
        Index(BezierEnclosures.Extract(surface, work).Select(s => new Shape(Surface: s)), work);
    private static Branch Index(IEnumerable<Shape> items, GeometryWork work)
    {
        var array = items.Select((s, i) => new SpatialItem<Shape>(i, s.Bounds, s)).ToArray();
        int levels = System.Numerics.BitOperations.Log2((uint)array.Length) + 1;
        work.Charge((long)array.Length * levels * levels);
        var tree = new SpatialIndex3d<Shape>(array);
        return new(tree, tree.Root);
    }

    private readonly record struct Pair(Branch A, Branch B);

    private readonly record struct Branch
    {
        private readonly SpatialIndex3d<Shape>? tree;
        private readonly int index;
        internal Shape? Shape { get; }
        internal AxisAlignedBox3d Bounds { get; }
        private int Depth { get; }
        internal bool IsLeaf => Shape is not null;

        internal Branch(Shape shape, int depth = 0)
        { Shape = shape; Depth = depth; Bounds = shape.Bounds; tree = null; index = -1; }
        internal Branch(SpatialIndex3d<Shape> tree, int index)
        { this.tree = tree; this.index = index; Depth = 0; Shape = null; Bounds = tree.At(index).Bounds; }
        internal (Branch Left, Branch? Right) Descend()
        {
            var node = tree!.At(index);
            return node.Item >= 0 ? (new(tree.Leaf(node.Item).Value), null)
                : (new(tree, node.Left), new(tree, node.Right));
        }
        internal bool CanSplit(GeometryBudget budget) => IsLeaf && Depth < budget.MaximumDepth
            && (Shape!.Curve?.Domain.CanSplit == true || Shape.Surface?.U.CanSplit == true || Shape.Surface?.V.CanSplit == true);
        internal (Branch Left, Branch Right) Split(GeometryBudget budget)
        {
            if (Shape!.Curve is BoundedCurveSpan curve)
            {
                var (a, b) = curve.Split();
                return (new(new Shape(Curve: a), Depth + 1), new(new Shape(Curve: b), Depth + 1));
            }
            BoundedSurfacePatch patch = Shape.Surface!;
            bool u = patch.U.CanSplit && (!patch.V.CanSplit || patch.DepthU <= patch.DepthV);
            var (left, right) = patch.Split(u);
            return (new(new Shape(Surface: left), Depth + 1), new(new Shape(Surface: right), Depth + 1));
        }
    }

    private sealed record Shape(BoundedCurveSpan? Curve = null, BoundedSurfacePatch? Surface = null, Vector3d Point = default, AxisAlignedBox3d? SolidBox = null)
    {
        internal AxisAlignedBox3d Bounds => Curve?.Bounds ?? Surface?.Bounds ?? SolidBox ?? new(Point, Point);
        internal GeometryRegion? Region => Curve?.Region ?? Surface?.Region;
        internal long SampleCost => Curve is not null ? Curve.Controls.Length * (long)Curve.Controls.Length
            : Surface is not null ? Surface.ControlCount * (long)Surface.ControlCount : 1;

        internal (GeometryPointWitness Witness, EnclosedVector Point) Sample(int endpoint, Vector3d? otherPoint = null)
        {
            if (Curve is not null)
            {
                double u = endpoint < 0 ? Curve.Domain.Minimum : endpoint > 0 ? Curve.Domain.Maximum : Curve.Domain.Middle;
                var p = endpoint < 0 ? Curve.Start : endpoint > 0 ? Curve.End : Curve.At(u);
                return (new(p.Middle, u, null, endpoint < 0 ? EvaluationSide.Right
                    : endpoint > 0 ? EvaluationSide.Left : EvaluationSide.Automatic), p);
            }
            if (Surface is not null)
            {
                double u = Surface.U.Middle;
                double v = Surface.V.Middle;
                EnclosedVector p = Surface.At(u, v);
                return (new(p.Middle, u, v), p);
            }
            Vector3d point = Point;
            if (SolidBox is AxisAlignedBox3d box)
            {
                Vector3d n = otherPoint ?? box.Minimum;
                point = new(System.Math.Clamp(n.X, box.Minimum.X, box.Maximum.X),
                    System.Math.Clamp(n.Y, box.Minimum.Y, box.Maximum.Y),
                    System.Math.Clamp(n.Z, box.Minimum.Z, box.Maximum.Z));
            }
            return (new(point), EnclosedVector.Point(point));
        }
    }
}
