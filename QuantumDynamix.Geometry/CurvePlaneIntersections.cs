using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Geometry;

/// <summary>A plane through a world point with a nonzero normal direction.</summary>
public readonly record struct GeometryPlane(Vector3d Point, Vector3d Normal);

/// <summary>Strength of the evidence for a curve-plane intersection.</summary>
public enum CurvePlaneContact
{
    /// <summary>Existence and uniqueness of the root within the reported parameter bracket are established.</summary>
    Isolated,
    /// <summary>The selected endpoint lies exactly on the plane by the interval test.</summary>
    Endpoint,
    /// <summary>The full reported span was proved to lie in the plane.</summary>
    Coincident,
    /// <summary>The hull or parameter resolution could not exclude a root, including tangencies.</summary>
    PossibleRoot
}

/// <summary>A bounded plane-root interval with a representative sided curve sample.</summary>
public readonly record struct CurvePlaneHit(CurvePlaneContact Contact, ParameterInterval Parameter, CurvePointSample Witness);

/// <summary>Curve-plane root coverage, including unresolved intervals.</summary>
public sealed class CurvePlaneResult
{
    internal CurvePlaneResult(List<CurvePlaneHit> hits, List<ParameterInterval> missing, GeometryStop stop, int work)
    {
        Hits = hits.AsReadOnly(); UnresolvedIntervals = missing.AsReadOnly(); Stop = stop; WorkUsed = work;
    }
    /// <summary>Gets proven intersections and retained possible roots.</summary>
    public IReadOnlyList<CurvePlaneHit> Hits { get; }
    /// <summary>Gets all uncovered or undecided intervals.</summary>
    public IReadOnlyList<ParameterInterval> UnresolvedIntervals { get; }
    /// <summary>Gets the search termination status.</summary>
    public GeometryStop Stop { get; }
    /// <summary>Gets work charged by the root search.</summary>
    public int WorkUsed { get; }
}

public static partial class SplineProximity
{
    /// <summary>Isolates roots of the signed homogeneous plane polynomial in Bernstein form.</summary>
    /// <remarks>Root brackets use native curve units. Unresolved tangencies and multiple roots remain explicit.</remarks>
    public static CurvePlaneResult IntersectPlane(SplineCurve3d curve, GeometryPlane plane, double parameterTolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ValidateTolerance(parameterTolerance);
        if (plane.Normal == Vector3d.Zero) { throw new ArgumentException("A plane needs a nonzero normal.", nameof(plane)); }
        // A positive power-of-two scale preserves the exact plane direction used for the signed polynomial.
        double s = System.Math.ScaleB(1, System.Math.ILogB(plane.Normal.MaxAbsComponent));
        var normal = EnclosedVector.Point(plane.Normal).Divide(Interval.Point(s));
        var work = new GeometryWork(budget, cancellationToken);
        var hits = new List<CurvePlaneHit>();
        var missing = new List<ParameterInterval>();
        var pending = new Stack<(BoundedCurveSpan Span, Interval[] Signed, int Depth)>();
        ParameterInterval? active = new(curve.Minimum, curve.Maximum);
        GeometryStop stop = GeometryStop.Complete;
        try
        {
            var roots = BezierEnclosures.Extract(curve, work);
            for (int i = roots.Length - 1; i >= 0; i--)
            {
                var span = roots[i];
                var offset = span.Origin - EnclosedVector.Point(plane.Point);
                Interval[] signed = span.Controls.Select(c => (c.A + offset * c.W).Dot(normal)).ToArray();
                if (signed.Any(x => !x.IsFinite)) { throw new ArithmeticException("The plane polynomial exceeds finite range."); }
                pending.Push((span, signed, 0));
            }
            active = null;
            while (pending.TryPop(out var node))
            {
                active = node.Span.Domain;
                work.Charge(node.Signed.Length);
                int first = Sign(node.Signed[0]);
                int last = Sign(node.Signed[^1]);
                if (node.Signed.All(x => Sign(x) == 1) || node.Signed.All(x => Sign(x) == -1))
                { active = null; continue; }

                if (node.Signed.All(x => x == default))
                { Add(CurvePlaneContact.Coincident, node.Span, node.Span.Domain, 0); active = null; continue; }

                bool monotone = Monotone(node.Signed);
                if (first * last == -1 && monotone)
                {
                    ParameterInterval root = Refine(node.Span.Domain, node.Signed, first, parameterTolerance, work);
                    Add(CurvePlaneContact.Isolated, node.Span, root, 0);
                    if (root.Maximum - root.Minimum > parameterTolerance) { missing.Add(root); stop = GeometryStop.Unresolved; }
                    active = null;
                    continue;
                }

                bool firstIsRoot = node.Signed[0] == default;
                bool lastIsRoot = node.Signed[^1] == default;
                if (firstIsRoot) { Add(CurvePlaneContact.Endpoint, node.Span, new(node.Span.Domain.Minimum, node.Span.Domain.Minimum), -1); }
                if (lastIsRoot) { Add(CurvePlaneContact.Endpoint, node.Span, new(node.Span.Domain.Maximum, node.Span.Domain.Maximum), 1); }
                if ((firstIsRoot || lastIsRoot) && monotone) { active = null; continue; }
                if (OpenSign(node.Signed))
                {
                    if (first == 0 && !firstIsRoot) { UndecidedEndpoint(node.Span, false); }
                    if (last == 0 && !lastIsRoot) { UndecidedEndpoint(node.Span, true); }
                    active = null;
                    continue;
                }
                if (node.Depth == work.Budget.MaximumDepth || !node.Span.Domain.CanSplit
                    || node.Span.Domain.Maximum - node.Span.Domain.Minimum <= parameterTolerance)
                {
                    Add(CurvePlaneContact.PossibleRoot, node.Span, node.Span.Domain, 0);
                    missing.Add(node.Span.Domain);
                    stop = GeometryStop.Unresolved;
                }
                else
                {
                    work.Charge(node.Signed.Length * (long)node.Signed.Length);
                    var pair = node.Span.Split();
                    var (a, b) = SplitSigned(node.Signed, new KnotBlend(node.Span.Domain.Middle, node.Span.Domain.Minimum,
                        node.Span.Domain.Maximum).Enclosure);
                    pending.Push((pair.Right, b, node.Depth + 1));
                    pending.Push((pair.Left, a, node.Depth + 1));
                }
                active = null;
            }
        }
        catch (GeometryHalt e) { stop = e.Stop; }
        catch (ArithmeticException) { stop = GeometryStop.NumericalFailure; }
        catch (ArgumentOutOfRangeException) { stop = GeometryStop.NumericalFailure; }
        if (active.HasValue) { missing.Add(active.Value); }
        missing.AddRange(pending.Select(x => x.Span.Domain));
        return new(hits.Distinct().OrderBy(x => x.Parameter.Minimum).ToList(), missing.Distinct().OrderBy(x => x.Minimum).ToList(), stop, work.Used);

        void UndecidedEndpoint(BoundedCurveSpan span, bool last)
        {
            double value = last ? span.Domain.Maximum : span.Domain.Minimum;
            ParameterInterval interval = new(value, value);
            Add(CurvePlaneContact.PossibleRoot, span, interval, last ? 1 : -1);
            missing.Add(interval);
            stop = GeometryStop.Unresolved;
        }

        void Add(CurvePlaneContact contact, BoundedCurveSpan span, ParameterInterval parameters, int endpoint)
        {
            double p = endpoint < 0 ? parameters.Minimum : endpoint > 0 ? parameters.Maximum : parameters.Middle;
            Vector3d point = endpoint < 0 ? span.Start.Middle : endpoint > 0 ? span.End.Middle : span.At(p).Middle;
            var side = endpoint < 0 ? EvaluationSide.Right : endpoint > 0 ? EvaluationSide.Left : EvaluationSide.Automatic;
            hits.Add(new(contact, parameters, new(p, side, point)));
        }
    }

    private static int Sign(Interval x) => x.Low > 0 ? 1 : x.High < 0 ? -1 : 0;

    private static bool Monotone(Interval[] c)
    {
        int sign = Sign(Enclosure.Subtract(c[1], c[0]));
        if (sign == 0) { return false; }
        for (int i = 2; i < c.Length; i++)
        {
            if (Sign(Enclosure.Subtract(c[i], c[i - 1])) != sign) { return false; }
        }
        return true;
    }

    private static bool OpenSign(Interval[] c) => (c.All(x => x.Low >= 0) && c.Any(x => x.Low > 0))
        || (c.All(x => x.High <= 0) && c.Any(x => x.High < 0));

    private static ParameterInterval Refine(ParameterInterval domain, Interval[] coefficients, int sign, double tol, GeometryWork work)
    {
        double a = domain.Minimum, b = domain.Maximum;
        for (int i = 0; i < work.Budget.MaximumDepth && b - a > tol; i++)
        {
            double m = a * 0.5 + b * 0.5;
            if (!(a < m && m < b)) { break; }
            int middle = At(m);
            if (middle == sign) { a = m; }
            else if (middle == -sign) { b = m; }
            else
            {
                double lo = a * 0.5 + m * 0.5;
                double hi = b * 0.5 + m * 0.5;
                int left = At(lo);
                int right = At(hi);
                if (left == 0 && right == 0) { break; }
                if (left == sign && right == -sign) { a = lo; b = hi; }
                else if (left == sign) { a = lo; }
                else if (right == -sign) { b = hi; }
                else if (left == -sign) { b = lo; }
                else if (right == sign) { a = hi; }
            }
        }
        return new(a, b);

        int At(double p)
        {
            work.Charge(coefficients.Length * (long)coefficients.Length);
            var (prefix, _) = SplitSigned(coefficients, new KnotBlend(p, domain.Minimum, domain.Maximum).Enclosure);
            return Sign(prefix[^1]);
        }
    }

    private static (Interval[] Left, Interval[] Right) SplitSigned(Interval[] coefficients, Interval t)
    {
        var copy = (Interval[])coefficients.Clone();
        var left = new Interval[copy.Length];
        var right = new Interval[copy.Length];
        left[0] = copy[0];
        right[^1] = copy[^1];
        Interval complement = (Interval.One - t).Unit();
        for (int i = 1; i < copy.Length; i++)
        {
            for (int j = 0; j < copy.Length - i; j++) { copy[j] = copy[j] * complement + copy[j + 1] * t; }
            left[i] = copy[0];
            right[^(i + 1)] = copy[copy.Length - i - 1];
        }
        return (left, right);
    }
}
