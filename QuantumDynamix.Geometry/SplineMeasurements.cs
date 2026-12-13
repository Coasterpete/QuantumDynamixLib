using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Geometry;

/// <summary>A conservative box for a sided Bézier span or tensor-product patch.</summary>
public readonly record struct BoundedGeometryRegion(GeometryRegion Region, AxisAlignedBox3d Bounds);

/// <summary>A bounds result with an explicit termination status and the returned regions.</summary>
public sealed class SplineBoundsResult
{
    internal SplineBoundsResult(GeometryStop stop, BoundedGeometryRegion[] regions, int work)
    { Stop = stop; Regions = Array.AsReadOnly(regions); WorkUsed = work; }
    /// <summary>Gets the coverage status. Only Complete establishes bounds over the entire domain.</summary>
    public GeometryStop Stop { get; }
    /// <summary>Gets the source span or patch boxes.</summary>
    public IReadOnlyList<BoundedGeometryRegion> Regions { get; }
    /// <summary>Gets the charged work.</summary>
    public int WorkUsed { get; }
}

/// <summary>Numerical integral with an estimated, rather than certified, absolute error.</summary>
public readonly record struct GeometryIntegral(GeometryStop Stop, double? Value, double? EstimatedAbsoluteError, int Evaluations);

/// <summary>Curve length, surface area, and conservative spline bounds.</summary>
public static class SplineMeasurements
{
    /// <summary>Constructs outward-rounded hull boxes covering all curve spans.</summary>
    public static SplineBoundsResult Bounds(SplineCurve3d curve, GeometryBudget? budget = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return BuildBounds(budget, cancellationToken, work => BezierEnclosures.Extract(curve, work)
            .Select(span => new BoundedGeometryRegion(span.Region, span.Bounds)));
    }

    /// <summary>Constructs outward-rounded hull boxes covering all surface patches.</summary>
    public static SplineBoundsResult Bounds(SplineSurface3d surface, GeometryBudget? budget = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return BuildBounds(budget, cancellationToken, work => BezierEnclosures.Extract(surface, work)
            .Select(patch => new BoundedGeometryRegion(patch.Region, patch.Bounds)));
    }

    /// <summary>Integrates curve speed in metres over an ordered parameter interval, split at authored knots.</summary>
    /// <remarks>A jump at a full knot contributes no connecting segment. Constant and linear spans
    /// require no speed samples. Quadrature estimates exclude floating-point roundoff in geometric
    /// operations. Unresolved or failed measurements return no length.</remarks>
    public static GeometryIntegral CurveLength(SplineCurve3d curve, double minimum, double maximum,
        QuadratureSettings? settings = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        double[] knots = Breaks(curve.Minimum, curve.Maximum, minimum, maximum, curve.Definition.Breakpoints);
        settings ??= new();
        double value = 0;
        double error = 0;
        int used = 0;
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (int i = 1; i < knots.Length; i++)
            {
                double right = knots[i];
                void Count() => Charge(settings, cancellationToken, ref used);
                var result = CurveLengthIntegration.Integrate(curve, knots[i - 1], right, p =>
                {
                    Count();
                    return curve.Evaluate(p, p == right ? EvaluationSide.Left : EvaluationSide.Right, 1).FirstDerivative.Length;
                }, Share(settings, knots.Length - 1).Limits, charge: Count, token: cancellationToken);
                value += result.Value;
                error += result.EstimatedAbsoluteError;
            }
            return Finish(value, error, used);
        }
        catch (GeometryHalt e) { return new(e.Stop, null, null, used); }
        catch (OperationCanceledException) { return new(GeometryStop.Cancelled, null, null, used); }
        catch (NumericalConvergenceException) { return new(GeometryStop.Unresolved, null, null, used); }
        catch (ArithmeticException) { return new(GeometryStop.NumericalFailure, null, null, used); }
        catch (ArgumentOutOfRangeException) { return new(GeometryStop.NumericalFailure, null, null, used); }
    }

    /// <summary>Integrates oriented-patch area magnitude in square metres over the entire surface domain.</summary>
    public static GeometryIntegral SurfaceArea(SplineSurface3d surface, QuadratureSettings? settings = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return SurfaceArea(surface, new(surface.UAxis.Minimum, surface.UAxis.Maximum),
            new(surface.VAxis.Minimum, surface.VAxis.Maximum), settings, cancellationToken);
    }

    /// <summary>Integrates the magnitude of the cross product of surface partials over a parameter rectangle.</summary>
    public static GeometryIntegral SurfaceArea(SplineSurface3d surface, ParameterInterval u, ParameterInterval v,
        QuadratureSettings? settings = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        double[] us = Breaks(surface.UAxis.Minimum, surface.UAxis.Maximum, u.Minimum, u.Maximum, surface.UAxis.Definition.Breakpoints);
        double[] vs = Breaks(surface.VAxis.Minimum, surface.VAxis.Maximum, v.Minimum, v.Maximum, surface.VAxis.Definition.Breakpoints);
        settings ??= new();
        int used = 0;
        double value = 0;
        double error = 0;
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            int cells = checked((us.Length - 1) * (vs.Length - 1));
            for (int i = 1; i < us.Length; i++)
            {
                double ua = us[i - 1], ub = us[i];
                for (int j = 1; j < vs.Length; j++)
                {
                    double va = vs[j - 1], vb = vs[j];
                    double maxInnerError = 0;
                    var outer = AdaptiveGaussKronrod.Integrate(pu =>
                    {
                        var inner = AdaptiveGaussKronrod.Integrate(pv =>
                        {
                            Charge(settings, cancellationToken, ref used);
                            var jet = surface.Evaluate(pu, pv, pu == ub ? EvaluationSide.Left : EvaluationSide.Right,
                                pv == vb ? EvaluationSide.Left : EvaluationSide.Right);
                            return Vector3d.Cross(jet.Derivative(1, 0), jet.Derivative(0, 1)).Length;
                        }, va, vb, Share(settings, 2.0 * cells * (ub - ua)));
                        maxInnerError = System.Math.Max(maxInnerError, inner.EstimatedAbsoluteError);
                        return inner.Value;
                    }, ua, ub, Share(settings, 2.0 * cells));
                    value += outer.Value;
                    error += outer.EstimatedAbsoluteError + maxInnerError * (ub - ua);
                }
            }
            return Finish(value, error, used);
        }
        catch (GeometryHalt e) { return new(e.Stop, null, null, used); }
        catch (OperationCanceledException) { return new(GeometryStop.Cancelled, null, null, used); }
        catch (NumericalConvergenceException) { return new(GeometryStop.Unresolved, null, null, used); }
        catch (ArithmeticException) { return new(GeometryStop.NumericalFailure, null, null, used); }
        catch (ArgumentOutOfRangeException) { return new(GeometryStop.NumericalFailure, null, null, used); }
    }

    private static SplineBoundsResult BuildBounds(GeometryBudget? budget, CancellationToken token,
        Func<GeometryWork, IEnumerable<BoundedGeometryRegion>> get)
    {
        var work = new GeometryWork(budget, token);
        var results = new List<BoundedGeometryRegion>();
        try
        {
            foreach (var item in get(work))
            { work.Charge(1); results.Add(item); }
            return new(GeometryStop.Complete, results.ToArray(), work.Used);
        }
        catch (GeometryHalt e) { return new(e.Stop, results.ToArray(), work.Used); }
        catch (ArithmeticException) { return new(GeometryStop.NumericalFailure, results.ToArray(), work.Used); }
        catch (ArgumentOutOfRangeException) { return new(GeometryStop.NumericalFailure, results.ToArray(), work.Used); }
    }

    private static double[] Breaks(double min, double max, double a, double b, IReadOnlyList<double> knots)
    {
        if (!(min <= a && a <= b && b <= max)) { throw new ArgumentOutOfRangeException(nameof(a)); }
        return a == b ? [a] : knots.Where(x => x > a && x < b).Prepend(a).Append(b).ToArray();
    }

    private static QuadratureSettings Share(QuadratureSettings source, double count)
    {
        double tolerance = source.AbsoluteTolerance / count;
        if (!(tolerance > 0) || !double.IsFinite(tolerance)) { throw new ArithmeticException("Quadrature budget could not be scaled."); }
        return new(tolerance, source.RelativeTolerance, source.MaximumDepth, source.MaximumEvaluations);
    }
    private static GeometryIntegral Finish(double value, double error, int used) =>
        double.IsFinite(value) && double.IsFinite(error) ? new(GeometryStop.Complete, value, error, used)
            : new(GeometryStop.NumericalFailure, null, null, used);

    private static void Charge(QuadratureSettings settings, CancellationToken token, ref int count)
    {
        token.ThrowIfCancellationRequested();
        if (count == settings.MaximumEvaluations) { throw new GeometryHalt(GeometryStop.WorkLimit); }
        count++;
    }
}
