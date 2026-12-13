using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Splines.Fitting;

/// <summary>Dimensionless strength after domain/value normalization. Geometry roughness uses the fixed
/// original arc-length coordinate. Scalar roughness uses the original scalar argument. No knots or weights change.</summary>
public sealed class SmoothingSettings
{
    /// <summary>Relative penalty on roughness.</summary>
    public double Strength { get; }
    /// <summary>Null selects order two for scalar profiles and order three for spatial geometry.</summary>
    public int? RoughnessOrder { get; }
    /// <summary>Lower parameter limit of the smoothing region.</summary>
    public double? RegionMinimum { get; }
    /// <summary>Upper parameter limit of the smoothing region.</summary>
    public double? RegionMaximum { get; }
    /// <summary>Whether to constrain the original boundary data.</summary>
    public bool LockBoundaries { get; }
    /// <summary>Highest derivative to preserve at locked boundaries.</summary>
    public int BoundaryDerivativeOrder { get; }
    /// <summary>Integration subdivisions used to estimate roughness.</summary>
    public int QuadratureSubdivisions { get; }
    /// <summary>Reference magnitude for scaling the fitted values.</summary>
    public double ValueScale { get; }
    /// <summary>Allowed relative discrepancy of hard constraints.</summary>
    public double ConstraintTolerance { get; }
    /// <summary>Weight applied to the roughness penalty.</summary>
    public Func<double, double>? RoughnessWeight { get; }

    /// <summary>Sets the roughness penalty and boundary preservation requirements.</summary>
    public SmoothingSettings(double strength = 0, int? roughnessOrder = null, double? regionMinimum = null, double? regionMaximum = null,
        bool lockBoundaries = true, int boundaryDerivativeOrder = 3, int quadratureSubdivisions = 2,
        double valueScale = 1, double constraintTolerance = 1e-9, Func<double, double>? roughnessWeight = null)
    {
        if (!double.IsFinite(strength) || strength < 0 || roughnessOrder is < 1 or > 3 || boundaryDerivativeOrder is < 0 or > 3
            || quadratureSubdivisions < 1 || !double.IsFinite(valueScale) || valueScale <= 0)
        { throw new ArgumentOutOfRangeException(nameof(strength), "Invalid smoothing strength, derivative order, quadrature count, or value scale."); }
        if (regionMinimum.HasValue != regionMaximum.HasValue) { throw new ArgumentException("Supply both region endpoints or neither."); }
        if (regionMinimum.HasValue) { Check.Interval(regionMinimum.Value, regionMaximum!.Value); }
        ConstrainedSplineFitter.ValidateTolerance(constraintTolerance);
        Strength = strength;
        RoughnessOrder = roughnessOrder;
        RegionMinimum = regionMinimum;
        RegionMaximum = regionMaximum;
        LockBoundaries = lockBoundaries;
        BoundaryDerivativeOrder = boundaryDerivativeOrder;
        QuadratureSubdivisions = quadratureSubdivisions;
        ValueScale = valueScale;
        ConstraintTolerance = constraintTolerance;
        RoughnessWeight = roughnessWeight;
    }
}

/// <summary>Original and candidate scalar jets at a common argument.</summary>
/// <param name="Argument">Independent coordinate of the comparison.</param>
/// <param name="Original">Input before smoothing.</param>
/// <param name="Candidate">Smoothed result when available.</param>
public readonly record struct ScalarComparisonSample(double Argument, ScalarJet Original, ScalarJet Candidate)
{
    /// <summary>Difference between candidate and original values.</summary>
    public double Difference => Candidate.Value - Original.Value;
}
/// <summary>Original and candidate points and available curvature at a common parameter.</summary>
/// <param name="Parameter">Independent spline parameter, distinct from station.</param>
/// <param name="Original">Input before smoothing.</param>
/// <param name="Candidate">Smoothed result when available.</param>
/// <param name="OriginalCurvature">Original curvature in inverse length units when defined.</param>
/// <param name="CandidateCurvature">Smoothed curvature in inverse length units when defined.</param>
public readonly record struct CurveComparisonSample(double Parameter, Vector3d Original, Vector3d Candidate,
    double? OriginalCurvature, double? CandidateCurvature)
{
    /// <summary>Change in point position in the curve units.</summary>
    public double Displacement => (Candidate - Original).Length;
}
/// <summary>Roughness and deviations are quadrature/sample estimates, not continuum bounds.</summary>
public readonly record struct SmoothingMetrics(double OriginalRoughness, double CandidateRoughness,
    double MaximumSampleDeviation, int FrozenControlCount, int QuadratureSampleCount);
/// <summary>Scalar smoothing outcome with sampled comparison evidence.</summary>
/// <param name="Original">Input before smoothing.</param>
/// <param name="Candidate">Smoothed result when available.</param>
/// <param name="Diagnostics">Numerical evidence for the returned result and any unresolved checks.</param>
/// <param name="Metrics">Residual and roughness measures for the candidate.</param>
/// <param name="Comparison">Sampled comparison with the original. Values between samples are not certified.</param>
public sealed record ScalarSmoothingResult(ScalarSpline Original, ScalarSpline? Candidate, FitDiagnostics Diagnostics,
    SmoothingMetrics Metrics, IReadOnlyList<ScalarComparisonSample> Comparison);
/// <summary>Spatial smoothing outcome with sampled comparison evidence.</summary>
/// <param name="Original">Input before smoothing.</param>
/// <param name="Candidate">Smoothed result when available.</param>
/// <param name="Diagnostics">Numerical evidence for the returned result and any unresolved checks.</param>
/// <param name="Metrics">Residual and roughness measures for the candidate.</param>
/// <param name="Comparison">Sampled comparison with the original. Values between samples are not certified.</param>
public sealed record CurveSmoothingResult(SplineCurve3d Original, SplineCurve3d? Candidate, FitDiagnostics Diagnostics,
    SmoothingMetrics Metrics, IReadOnlyList<CurveComparisonSample> Comparison);

/// <summary>Non-destructive constrained quadratic fairing. Feature constraints are exact value/derivative equations.
/// Curvature is reported for comparison; nonlinear curvature and physical-force optimization are not performed.</summary>
public static class SplineSmoothing
{
    /// <summary>Applies the specified penalties and constraints to a scalar spline.</summary>
    public static ScalarSmoothingResult SmoothScalar(ScalarSpline original, SmoothingSettings? settings = null,
        IEnumerable<int>? lockedControlPoints = null, IEnumerable<ScalarFitConstraint>? constraints = null)
    {
        ArgumentNullException.ThrowIfNull(original);
        settings ??= new();
        SplineDefinition definition = original.Definition;
        (double a, double b) = Region(definition, settings);
        int[] frozen = Frozen(definition, a, b, lockedControlPoints);
        var conditions = (constraints ?? Array.Empty<ScalarFitConstraint>()).ToList();
        if (settings.LockBoundaries)
        {
            foreach ((double point, EvaluationSide side) in new[] { (a, EvaluationSide.Right), (b, EvaluationSide.Left) })
            {
                ScalarJet value = original.Evaluate(point, side);
                for (int order = 0; order <= settings.BoundaryDerivativeOrder; order++)
                { conditions.Add(new(point, order, value.Derivative(order), side)); }
            }
        }
        List<LinearEquation> equations = ConstrainedSplineFitter.Equations(definition, conditions);
        var locked = frozen.ToDictionary(i => i, i => original.Coefficients[i]);
        List<FairingRow> rows = Rows(definition, settings, a, b, null);
        ScalarFitResult fitted = Fair(definition, original.Coefficients.ToArray(), rows, settings, equations, locked);
        ScalarSpline? candidate = settings.Strength == 0 && fitted.Curve is not null ? original : fitted.Curve;
        double[] parameters = ComparisonParameters(definition, rows, a, b);
        ScalarComparisonSample[] comparison = candidate is null ? Array.Empty<ScalarComparisonSample>() : parameters.Select(x =>
            new ScalarComparisonSample(x, original.Evaluate(x, EvaluationSide.Right), candidate.Evaluate(x, EvaluationSide.Right))).ToArray();
        SmoothingMetrics metrics = Metrics(rows, original.Coefficients.ToArray(), candidate?.Coefficients.ToArray(), frozen.Length,
            comparison.Select(c => System.Math.Abs(c.Difference)).DefaultIfEmpty(0).Max());
        return new(original, candidate, fitted.Diagnostics, metrics, Array.AsReadOnly(comparison));
    }

    /// <summary>Applies the specified penalties and constraints to a spatial spline.</summary>
    public static CurveSmoothingResult SmoothCurve(SplineCurve3d original, SmoothingSettings? settings = null,
        IEnumerable<int>? lockedControlPoints = null, IEnumerable<CurveFitConstraint>? constraints = null)
    {
        ArgumentNullException.ThrowIfNull(original);
        settings ??= new();
        SplineDefinition definition = original.Definition;
        (double a, double b) = Region(definition, settings);
        int[] frozen = Frozen(definition, a, b, lockedControlPoints);
        var conditions = (constraints ?? Array.Empty<CurveFitConstraint>()).ToList();
        if (settings.LockBoundaries)
        {
            foreach ((double point, EvaluationSide side) in new[] { (a, EvaluationSide.Right), (b, EvaluationSide.Left) })
            {
                CurveJet3d value = original.Evaluate(point, side);
                for (int order = 0; order <= settings.BoundaryDerivativeOrder; order++)
                { conditions.Add(new(point, order, value.Derivative(order), side)); }
            }
        }
        var arcLength = new ArcLengthMap(original);
        List<FairingRow> rows = Rows(definition, settings, a, b, arcLength);
        var fits = new List<ScalarFitResult>();
        for (int axis = 0; axis < 3; axis++)
        {
            double[] coefficients = original.ControlPoints.Select(p => ConstrainedSplineFitter.Component(p, axis)).ToArray();
            var equations = ConstrainedSplineFitter.Equations(definition, conditions.Select(c =>
                new ScalarFitConstraint(c.Parameter, c.DerivativeOrder, ConstrainedSplineFitter.Component(c.Value, axis), c.Side)));
            fits.Add(Fair(definition, coefficients, rows, settings, equations, frozen.ToDictionary(i => i, i => coefficients[i])));
        }
        ScalarFitResult? failure = fits.FirstOrDefault(f => f.Curve is null);
        if (failure is not null)
        { return new(original, null, failure.Diagnostics, new(0, 0, 0, frozen.Length, rows.Count), Array.Empty<CurveComparisonSample>()); }
        Vector3d[] points = Enumerable.Range(0, definition.ControlPointCount).Select(i => new Vector3d(
            fits[0].Curve!.Coefficients[i], fits[1].Curve!.Coefficients[i], fits[2].Curve!.Coefficients[i])).ToArray();
        SplineCurve3d candidate = settings.Strength == 0 ? original : new(definition, points);
        CurveComparisonSample[] comparison = ComparisonParameters(definition, rows, a, b).Select(x =>
            new CurveComparisonSample(x, original.Evaluate(x).Position, candidate.Evaluate(x).Position, Curvature(original, x), Curvature(candidate, x))).ToArray();
        double before = 0;
        double after = 0;
        for (int axis = 0; axis < 3; axis++)
        {
            SmoothingMetrics metric = Metrics(rows, original.ControlPoints.Select(p => ConstrainedSplineFitter.Component(p, axis)).ToArray(),
                candidate.ControlPoints.Select(p => ConstrainedSplineFitter.Component(p, axis)).ToArray(), frozen.Length, 0);
            before += metric.OriginalRoughness;
            after += metric.CandidateRoughness;
        }
        return new(original, candidate, ConstrainedSplineFitter.Combine(fits.Select(f => f.Diagnostics)),
            new(before, after, comparison.Select(c => c.Displacement).DefaultIfEmpty(0).Max(), frozen.Length, rows.Count), Array.AsReadOnly(comparison));
    }

    private static ScalarFitResult Fair(SplineDefinition definition, double[] coefficients, List<FairingRow> rows,
        SmoothingSettings settings, List<LinearEquation> equations, Dictionary<int, double> locked)
    {
        if (settings.Strength == 0)
        {
            double maximum = equations.Select(e => System.Math.Abs(ConstrainedLeastSquares.Dot(e.Row, coefficients) - e.Target)
                / System.Math.Max(1, System.Math.Abs(e.Target))).DefaultIfEmpty(0).Max();
            return maximum > settings.ConstraintTolerance
                ? new(null, new(FitStatus.Infeasible, "Strength zero preserves the original, which conflicts with the requested constraints.", 0, 0, 0, maximum))
                : new(new(definition, coefficients), new(FitStatus.Success, "Strength zero preserves the original exactly.", 0, 0, 0, maximum));
        }
        (double[,] matrix, double[] rhs) = SplineSystems.FairingData(coefficients, rows, settings.Strength);
        ScalarFitResult result = ConstrainedSplineFitter.SolveScalar(definition, matrix, rhs, equations, locked, settings.ConstraintTolerance);
        return locked.Count == coefficients.Length && result.Curve is not null
            ? result with { Diagnostics = result.Diagnostics with { Message = "All coefficients are frozen; the original coefficients are retained." } }
            : result;
    }

    private static List<FairingRow> Rows(SplineDefinition definition, SmoothingSettings settings, double a, double b, ArcLengthMap? arcLength)
    {
        double[] spans = definition.Breakpoints.Where(x => x > a && x < b).Prepend(a).Append(b).ToArray();
        int order = settings.RoughnessOrder ?? (arcLength is null ? 2 : 3);
        double normalization = arcLength is null ? b - a : arcLength.StationAt(b) - arcLength.StationAt(a);
        return SplineSystems.FairingRows(spans, order, normalization, settings.QuadratureSubdivisions,
            settings.ValueScale, settings.RoughnessWeight,
            (parameter, derivative) => ConstrainedSplineFitter.Row(definition, parameter, derivative, EvaluationSide.Right),
            arcLength is null ? null : SpeedDerivatives);

        (double Speed, double First, double Second) SpeedDerivatives(double parameter)
        {
            CurveJet3d jet = arcLength!.Curve.Evaluate(parameter, EvaluationSide.Right);
            double speed = jet.FirstDerivative.Length;
            if (!(speed > 0)) { throw new InvalidOperationException("Arc-length fairing requires a regular original curve."); }
            Vector3d tangent = jet.FirstDerivative / speed;
            double first = Vector3d.Dot(tangent, jet.SecondDerivative);
            double second = Vector3d.Dot((jet.SecondDerivative - tangent * first) / speed, jet.SecondDerivative)
                + Vector3d.Dot(tangent, jet.ThirdDerivative);
            return (speed, first, second);
        }
    }

    private static SmoothingMetrics Metrics(List<FairingRow> rows, double[] original, double[]? candidate, int frozen, double deviation)
    {
        (double before, double after) = SplineSystems.Roughness(rows, original, candidate);
        return new(before, after, deviation, frozen, rows.Count);
    }

    private static (double A, double B) Region(SplineDefinition definition, SmoothingSettings settings)
    {
        double a = settings.RegionMinimum ?? definition.Minimum;
        double b = settings.RegionMaximum ?? definition.Maximum;
        Check.Argument(a, definition.Minimum, definition.Maximum, EvaluationSide.Automatic);
        Check.Argument(b, definition.Minimum, definition.Maximum, EvaluationSide.Automatic);
        return (a, b);
    }

    private static int[] Frozen(SplineDefinition definition, double a, double b, IEnumerable<int>? locked)
    {
        int[] supplied = locked?.ToArray() ?? Array.Empty<int>();
        if (supplied.Any(i => i < 0 || i >= definition.ControlPointCount)) { throw new ArgumentOutOfRangeException(nameof(locked)); }
        return Enumerable.Range(0, definition.ControlPointCount)
            .Where(i => (a > definition.Minimum && definition.Knots[i] < a)
                || (b < definition.Maximum && definition.Knots[i + definition.Degree + 1] > b))
            .Concat(supplied).Distinct().Order().ToArray();
    }

    private static double[] ComparisonParameters(SplineDefinition definition, List<FairingRow> rows, double a, double b) =>
        rows.Select(r => r.Parameter).Concat(definition.Breakpoints).Append(a).Append(b).Append(definition.Minimum).Append(definition.Maximum).Distinct().Order().ToArray();

    private static double? Curvature(SplineCurve3d curve, double parameter)
    {
        try { return CurveGeometry.Evaluate(curve, parameter, EvaluationSide.Right).Curvature; }
        catch (InvalidOperationException) { return null; }
    }

}
