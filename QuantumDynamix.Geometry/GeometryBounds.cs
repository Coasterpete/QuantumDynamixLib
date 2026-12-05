using System;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Geometry;

/// <summary>Lower and upper parameters of a geometric interval. Bounds include sided limits.</summary>
public readonly record struct ParameterInterval(double Minimum, double Maximum)
{
    internal double Middle => Minimum * 0.5 + Maximum * 0.5;
    internal bool CanSplit => Middle > Minimum && Middle < Maximum;
    internal (ParameterInterval Left, ParameterInterval Right) Bisect() => (new(Minimum, Middle), new(Middle, Maximum));
}

/// <summary>A parameter interval on a curve, or a Cartesian product of two intervals on a surface.</summary>
public readonly record struct GeometryRegion(ParameterInterval U, ParameterInterval? V = null);

/// <summary>Termination of a bounded geometric operation.</summary>
public enum GeometryStop
{
    /// <summary>The requested numerical contract was established.</summary>
    Complete,
    /// <summary>The work budget was exhausted.</summary>
    WorkLimit,
    /// <summary>The configured subdivision depth or parameter resolution was exhausted.</summary>
    Unresolved,
    /// <summary>The operation was cancelled.</summary>
    Cancelled,
    /// <summary>A finite conservative enclosure could not be established.</summary>
    NumericalFailure
}

/// <summary>Resource limits for subdivision and spatial searches.</summary>
public readonly record struct GeometryBudget(int MaximumWork = 2_000_000, int MaximumDepth = 24)
{
    /// <summary>Gets the default resource limits.</summary>
    public static GeometryBudget Default => new(2_000_000, 24);
}

internal sealed class GeometryWork
{
    private readonly CancellationToken token;
    internal GeometryBudget Budget { get; }
    internal int Used { get; private set; }
    internal GeometryWork(GeometryBudget? budget, CancellationToken token)
    {
        Budget = budget ?? GeometryBudget.Default;
        if (Budget.MaximumWork < 1 || Budget.MaximumDepth is < 0 or > 60)
        { throw new ArgumentOutOfRangeException(nameof(budget)); }
        this.token = token;
    }
    internal void Charge(long amount)
    {
        if (token.IsCancellationRequested) { throw new GeometryHalt(GeometryStop.Cancelled); }
        if (amount > Budget.MaximumWork - Used) { throw new GeometryHalt(GeometryStop.WorkLimit); }
        Used += checked((int)amount);
    }
}

internal sealed class GeometryHalt(GeometryStop stop) : Exception
{
    internal GeometryStop Stop { get; } = stop;
}

/// <summary>A closed, finite axis-aligned box in metres. A zero-width direction is permitted.</summary>
public readonly record struct AxisAlignedBox3d
{
    /// <summary>Creates a box from ordered lower and upper corners.</summary>
    public AxisAlignedBox3d(Vector3d minimum, Vector3d maximum)
    {
        if (minimum.X > maximum.X || minimum.Y > maximum.Y || minimum.Z > maximum.Z)
        { throw new ArgumentException("The box corners are out of order."); }
        Minimum = minimum;
        Maximum = maximum;
    }

    /// <summary>Gets the lower corner in metres.</summary>
    public Vector3d Minimum { get; }

    /// <summary>Gets the upper corner in metres.</summary>
    public Vector3d Maximum { get; }

    /// <summary>Gets the smallest box containing both boxes.</summary>
    public AxisAlignedBox3d Union(AxisAlignedBox3d other) => new(
        new(System.Math.Min(Minimum.X, other.Minimum.X), System.Math.Min(Minimum.Y, other.Minimum.Y), System.Math.Min(Minimum.Z, other.Minimum.Z)),
        new(System.Math.Max(Maximum.X, other.Maximum.X), System.Math.Max(Maximum.Y, other.Maximum.Y), System.Math.Max(Maximum.Z, other.Maximum.Z)));

    /// <summary>Expands the box outward on every side by at least the given finite distance.</summary>
    public AxisAlignedBox3d Expand(double metres)
    {
        if (!double.IsFinite(metres) || metres < 0) { throw new ArgumentOutOfRangeException(nameof(metres)); }
        EnclosedVector radial = new(new(-metres, metres), new(-metres, metres), new(-metres, metres));
        return (EnclosedVector.FromBox(this) + radial).Box;
    }

    /// <summary>Tests closed-box overlap, including touching boundaries.</summary>
    public bool Overlaps(AxisAlignedBox3d other) =>
        Minimum.X <= other.Maximum.X && Maximum.X >= other.Minimum.X &&
        Minimum.Y <= other.Maximum.Y && Maximum.Y >= other.Minimum.Y &&
        Minimum.Z <= other.Maximum.Z && Maximum.Z >= other.Minimum.Z;

    /// <summary>Tests whether the point is contained, including the box boundary.</summary>
    public bool Contains(Vector3d point) => Overlaps(new(point, point));

    /// <summary>Gets an outward-rounded lower bound on the distance between the boxes in metres.</summary>
    public double DistanceLowerBound(AxisAlignedBox3d other)
    {
        EnclosedVector gap = new(
            AxisGap(Minimum.X, Maximum.X, other.Minimum.X, other.Maximum.X),
            AxisGap(Minimum.Y, Maximum.Y, other.Minimum.Y, other.Maximum.Y),
            AxisGap(Minimum.Z, Maximum.Z, other.Minimum.Z, other.Maximum.Z));
        // A finite lower bound remains usable when a physical separation exceeds double.MaxValue.
        if (!gap.IsFinite) { return System.Math.Max(gap.X.Low, System.Math.Max(gap.Y.Low, gap.Z.Low)); }
        return gap.Norm().Low;

        static Interval AxisGap(double a, double b, double c, double d) =>
            b < c ? Enclosure.Subtract(Interval.Point(c), Interval.Point(b))
            : d < a ? Enclosure.Subtract(Interval.Point(a), Interval.Point(d)) : default;
    }
}

internal static class Enclosure
{
    internal static Interval Subtract(Interval a, Interval b) => a == b && a.Low == a.High ? default : a - b;
    internal static Interval Hull(Interval a, Interval b) => new(System.Math.Min(a.Low, b.Low), System.Math.Max(a.High, b.High));
    internal static double Middle(Interval a) => a.Low * 0.5 + a.High * 0.5;
    internal static double Lower(Interval a) => System.Math.Max(0, a.Low);
}

internal readonly record struct EnclosedVector(Interval X, Interval Y, Interval Z)
{
    internal bool IsFinite => X.IsFinite && Y.IsFinite && Z.IsFinite;
    internal Vector3d Middle => new(Enclosure.Middle(X), Enclosure.Middle(Y), Enclosure.Middle(Z));
    internal AxisAlignedBox3d Box
    {
        get
        {
            if (!IsFinite) { throw new ArithmeticException("A geometry enclosure exceeds the finite coordinate range."); }
            return new(new(X.Low, Y.Low, Z.Low), new(X.High, Y.High, Z.High));
        }
    }
    internal static EnclosedVector Point(Vector3d p) => new(Interval.Point(p.X), Interval.Point(p.Y), Interval.Point(p.Z));
    internal static EnclosedVector FromBox(AxisAlignedBox3d b) => new(
        new(b.Minimum.X, b.Maximum.X), new(b.Minimum.Y, b.Maximum.Y), new(b.Minimum.Z, b.Maximum.Z));
    internal static EnclosedVector Hull(EnclosedVector a, EnclosedVector b) => new(
        Enclosure.Hull(a.X, b.X), Enclosure.Hull(a.Y, b.Y), Enclosure.Hull(a.Z, b.Z));
    internal EnclosedVector Divide(Interval d) => new(X.DividePositive(d), Y.DividePositive(d), Z.DividePositive(d));
    internal Interval Dot(EnclosedVector b) => X * b.X + Y * b.Y + Z * b.Z;
    internal EnclosedVector Cross(EnclosedVector b) => new(
        Enclosure.Subtract(Y * b.Z, Z * b.Y), Enclosure.Subtract(Z * b.X, X * b.Z), Enclosure.Subtract(X * b.Y, Y * b.X));

    internal Interval Norm()
    {
        double scale = System.Math.Max(X.AbsoluteMaximum, System.Math.Max(Y.AbsoluteMaximum, Z.AbsoluteMaximum));
        if (scale == 0) { return default; }
        if (!double.IsFinite(scale)) { return new(0, double.PositiveInfinity); }
        Interval s = Interval.Point(scale);
        Interval sum = Square(X, s) + Square(Y, s) + Square(Z, s);
        Interval value = new Interval(Enclosure.Lower(sum), sum.High).SquareRoot() * s;
        return new(Enclosure.Lower(value), value.High);

        static Interval Square(Interval x, Interval s)
        {
            double lower = x.Low > 0 ? x.Low : x.High < 0 ? -x.High : 0;
            Interval y = new Interval(lower, x.AbsoluteMaximum).DividePositive(s);
            y = new(Enclosure.Lower(y), y.High);
            return y * y;
        }
    }

    internal double AngleDiameter()
    {
        if (!IsFinite) { return double.PositiveInfinity; }
        Vector3d center = Middle;
        if (center == Vector3d.Zero) { return double.PositiveInfinity; }
        var axis = Point(center.Normalized());
        double along = Dot(axis).Low;
        if (!(along > 0)) { return double.PositiveInfinity; }
        // atan(x) <= x. Both directions are in the same cone about this axis.
        return (Cross(axis).Norm() * Interval.Two).DividePositive(Interval.Point(along)).High;
    }

    public static EnclosedVector operator +(EnclosedVector a, EnclosedVector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static EnclosedVector operator -(EnclosedVector a, EnclosedVector b) => new(
        Enclosure.Subtract(a.X, b.X), Enclosure.Subtract(a.Y, b.Y), Enclosure.Subtract(a.Z, b.Z));
    public static EnclosedVector operator *(EnclosedVector a, Interval s) => new(a.X * s, a.Y * s, a.Z * s);
}
