using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Geometry;

/// <summary>Numerical evidence for a pair of geometric parameter regions.</summary>
public enum SplineContactKind
{
    /// <summary>A common point exists and the isolated intersection is unique in the reported regions.</summary>
    Isolated,
    /// <summary>The reported geometry has a proved non-isolated coincidence.</summary>
    Coincident,
    /// <summary>A pair of points was proved to be within the requested physical tolerance.</summary>
    WithinTolerance,
    /// <summary>The search could not exclude contact or establish a within-tolerance witness.</summary>
    Possible
}

/// <summary>Paired parameter regions and any available representative witness.</summary>
public readonly record struct SplineContact(SplineContactKind Kind, GeometrySearchRegion Region,
    DistanceWitness? Witness = null, double? WitnessDistanceUpperBound = null);

/// <summary>Intersection or contact candidates, with explicit uncovered parameter regions.</summary>
public sealed class SplineIntersectionResult
{
    internal SplineIntersectionResult(GeometryStop stop, List<SplineContact> contacts, List<GeometrySearchRegion> pending, int work)
    { Stop = stop; Contacts = contacts.AsReadOnly(); UnresolvedRegions = pending.AsReadOnly(); WorkUsed = work; }
    /// <summary>Gets completeness at the requested physical and parameter tolerances.</summary>
    public GeometryStop Stop { get; }
    /// <summary>Gets isolated roots, coincidences and toleranced candidates.</summary>
    public IReadOnlyList<SplineContact> Contacts { get; }
    /// <summary>Gets regions still lacking coverage.</summary>
    public IReadOnlyList<GeometrySearchRegion> UnresolvedRegions { get; }
    /// <summary>Gets charged work.</summary>
    public int WorkUsed { get; }
}

public static partial class SplineProximity
{
    /// <summary>Finds curve intersection candidates, with exact classifications for coincident definitions and simple line segments.</summary>
    /// <remarks>For general splines an accepted candidate means contact within the physical tolerance.
    /// Parameter tolerances apply independently to the native parameters on both curves.</remarks>
    public static SplineIntersectionResult Intersections(SplineCurve3d first, SplineCurve3d second, double distanceTolerance,
        double parameterTolerance, GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateTolerance(distanceTolerance);
        ValidateTolerance(parameterTolerance);
        GeometrySearchRegion region = new(new(new(first.Minimum, first.Maximum)), new(new(second.Minimum, second.Maximum)));
        var work = new GeometryWork(budget, cancellationToken);
        try
        {
            work.Charge((long)first.ControlPoints.Count + second.ControlPoints.Count);
            if (SameCurve(first, second))
            { return new(GeometryStop.Complete, [new(SplineContactKind.Coincident, region)], [], work.Used); }
            if (SingleLine(first) && SingleLine(second) && LineIntersection(first, second, region) is SplineContact hit)
            { return new(GeometryStop.Complete, [hit], [], work.Used); }
        }
        catch (GeometryHalt halt) { return new(halt.Stop, [], [region], work.Used); }
        return Contacts(distanceTolerance, parameterTolerance, work, w => CurveRoot(first, w), w => CurveRoot(second, w), region);
    }

    /// <summary>Searches curve-to-surface contact candidates within a physical tolerance.</summary>
    /// <remarks>Parameter tolerance applies independently along the curve and both surface axes.
    /// A proximity witness does not establish an exact root of three simultaneous equations.</remarks>
    public static SplineIntersectionResult Intersections(SplineCurve3d curve, SplineSurface3d surface, double distanceTolerance,
        double parameterTolerance, GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(surface);
        ValidateTolerance(distanceTolerance);
        ValidateTolerance(parameterTolerance);
        return Contacts(distanceTolerance, parameterTolerance, new(budget, cancellationToken),
            w => CurveRoot(curve, w), w => SurfaceRoot(surface, w),
            new(new(new(curve.Minimum, curve.Maximum)), SurfaceRegion(surface)));
    }

    private static SplineIntersectionResult Contacts(double tol, double parameterTolerance, GeometryWork work,
        Func<GeometryWork, Branch> first, Func<GeometryWork, Branch> second, GeometrySearchRegion whole)
    {
        var pending = new Stack<Pair>();
        var hits = new List<SplineContact>();
        var missing = new List<GeometrySearchRegion>();
        GeometrySearchRegion? active = whole;
        GeometryStop stop = GeometryStop.Complete;
        try
        {
            Push(new(first(work), second(work)));
            active = null;
            while (pending.TryPop(out Pair pair))
            {
                active = Region(pair, whole);
                if (!pair.A.IsLeaf || !pair.B.IsLeaf)
                { _ = Expand(pair, work, Push); active = null; continue; }

                GeometrySearchRegion region = active.Value;
                if (Small(region.First) && Small(region.Second))
                {
                    Shape a = pair.A.Shape!, b = pair.B.Shape!;
                    work.Charge(a.SampleCost + b.SampleCost);
                    var p = a.Sample(0);
                    var q = b.Sample(0);
                    double upper = (p.Point - q.Point).Norm().High;
                    bool found = upper <= tol;
                    hits.Add(new(found ? SplineContactKind.WithinTolerance : SplineContactKind.Possible,
                        region, new(p.Witness, q.Witness), double.IsFinite(upper) ? upper : null));
                    if (!found) { missing.Add(region); stop = GeometryStop.Unresolved; }
                }
                else if (!Expand(pair, work, Push))
                { hits.Add(new(SplineContactKind.Possible, region)); missing.Add(region); stop = GeometryStop.Unresolved; }
                active = null;
            }
        }
        catch (GeometryHalt halt) { stop = halt.Stop; }
        catch (ArithmeticException) { stop = GeometryStop.NumericalFailure; }
        catch (ArgumentOutOfRangeException) { stop = GeometryStop.NumericalFailure; }
        if (active.HasValue) { missing.Add(active.Value); }
        missing.AddRange(pending.Select(pair => Region(pair, whole)));
        return new(stop, hits, missing, work.Used);

        void Push(Pair pair)
        {
            work.Charge(1);
            if (pair.A.Bounds.DistanceLowerBound(pair.B.Bounds) <= tol) { pending.Push(pair); }
        }
        bool Small(GeometryRegion? region) => region.HasValue && SmallAxis(region.Value.U) &&
            (!region.Value.V.HasValue || SmallAxis(region.Value.V.Value));
        bool SmallAxis(ParameterInterval axis) => axis.Maximum - axis.Minimum <= parameterTolerance;
    }

    private static bool SameCurve(SplineCurve3d a, SplineCurve3d b) => ReferenceEquals(a, b) ||
        a.Definition.Degree == b.Definition.Degree && a.Definition.Knots.SequenceEqual(b.Definition.Knots) &&
        a.Definition.Weights.SequenceEqual(b.Definition.Weights) && a.ControlPoints.SequenceEqual(b.ControlPoints);

    private static bool SingleLine(SplineCurve3d c) => c.Definition.Degree == 1 && c.ControlPoints.Count == 2 &&
        c.Definition.Knots[0] == c.Minimum && c.Definition.Knots[^1] == c.Maximum && c.ControlPoints[0] != c.ControlPoints[1];

    private static SplineContact? LineIntersection(SplineCurve3d a, SplineCurve3d b, GeometrySearchRegion region)
    {
        // Exact integer representations of dyadic coordinates scaled by 2^1074.
        IntegerPoint first = IntegerPoint.From(a.ControlPoints[0]);
        IntegerPoint second = IntegerPoint.From(b.ControlPoints[0]);
        IntegerPoint r = IntegerPoint.From(a.ControlPoints[1]) - first;
        IntegerPoint s = IntegerPoint.From(b.ControlPoints[1]) - second;
        IntegerPoint delta = second - first;
        IntegerPoint cross = r.Cross(s);
        if (cross == default)
        {
            if (delta.Cross(r) != default) { return null; }
            int axis = r.NonzeroAxis;
            BigInteger firstLow = BigInteger.Min(first[axis], first[axis] + r[axis]);
            BigInteger firstHigh = BigInteger.Max(first[axis], first[axis] + r[axis]);
            BigInteger secondLow = BigInteger.Min(second[axis], second[axis] + s[axis]);
            BigInteger secondHigh = BigInteger.Max(second[axis], second[axis] + s[axis]);
            BigInteger lo = BigInteger.Max(firstLow, secondLow);
            BigInteger hi = BigInteger.Min(firstHigh, secondHigh);
            if (hi < lo) { return null; }
            if (hi > lo) { return new(SplineContactKind.Coincident, region); }
            return Make(lo - first[axis], r[axis], lo - second[axis], s[axis]);
        }
        if (cross.Dot(delta) != 0) { return null; }
        int k = cross.NonzeroAxis;
        BigInteger d = cross[k];
        BigInteger x = delta.Cross(s)[k];
        BigInteger y = delta.Cross(r)[k];
        if (d.Sign < 0) { d = -d; x = -x; y = -y; }
        return x < 0 || x > d || y < 0 || y > d ? null : Make(x, d, y, d);

        SplineContact Make(BigInteger x, BigInteger dx, BigInteger y, BigInteger dy)
        {
            try
            {
                double u = Parameter(a, Ratio(x, dx));
                double v = Parameter(b, Ratio(y, dy));
                var p = new GeometryPointWitness(a.Evaluate(u, EvaluationSide.Automatic, 0).Position, u);
                var q = new GeometryPointWitness(b.Evaluate(v, EvaluationSide.Automatic, 0).Position, v);
                return new(SplineContactKind.Isolated, region, new(p, q));
            }
            catch (Exception e) when (e is ArithmeticException or ArgumentOutOfRangeException)
            {
                // The exact existence test remains valid if witness conversion exceeds FP64 precision.
                return new(SplineContactKind.Isolated, region);
            }
        }

        static double Parameter(SplineCurve3d line, double fraction)
        {
            if (fraction == 0) { return line.Minimum; }
            if (fraction == 1) { return line.Maximum; }
            double scale = System.Math.Max(line.Definition.Weights[0], line.Definition.Weights[1]);
            double x = fraction * (line.Definition.Weights[0] / scale);
            double y = (1 - fraction) * (line.Definition.Weights[1] / scale);
            double normalized = x / (x + y);
            return System.Math.Clamp(System.Math.FusedMultiplyAdd(normalized, line.Maximum - line.Minimum, line.Minimum),
                line.Minimum, line.Maximum);
        }

        static double Ratio(BigInteger numerator, BigInteger denominator)
        {
            int shift = (int)System.Math.Max(0L, BigInteger.Abs(denominator).GetBitLength() - 900);
            return (double)(BigInteger.Abs(numerator) >> shift) / (double)(BigInteger.Abs(denominator) >> shift);
        }
    }

    private readonly record struct IntegerPoint(BigInteger X, BigInteger Y, BigInteger Z)
    {
        internal BigInteger this[int axis] => axis == 0 ? X : axis == 1 ? Y : Z;
        internal int NonzeroAxis => X != 0 ? 0 : Y != 0 ? 1 : 2;
        internal static IntegerPoint From(Vector3d p) => new(Integer(p.X), Integer(p.Y), Integer(p.Z));
        internal IntegerPoint Cross(IntegerPoint p) => new(Y * p.Z - Z * p.Y, Z * p.X - X * p.Z, X * p.Y - Y * p.X);
        internal BigInteger Dot(IntegerPoint p) => X * p.X + Y * p.Y + Z * p.Z;
        public static IntegerPoint operator -(IntegerPoint a, IntegerPoint b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        private static BigInteger Integer(double x)
        {
            ulong bits = BitConverter.DoubleToUInt64Bits(x);
            int exponent = (int)((bits >> 52) & 2047);
            ulong fraction = bits & 0x000f_ffff_ffff_ffffUL;
            BigInteger integer = exponent == 0 ? new(fraction) : new BigInteger(fraction | (1UL << 52)) << (exponent - 1);
            return (bits >> 63) == 0 ? integer : -integer;
        }
    }
}
