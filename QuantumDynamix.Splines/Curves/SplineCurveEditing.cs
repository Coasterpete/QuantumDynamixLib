using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines.Curves;

/// <summary>Immutable FP64 edits for scalar and spatial polynomial and positive-weight rational splines.</summary>
/// <remarks>Parameters use the input domain. Exact operations preserve the mathematical definition up to FP64 rounding.</remarks>
public static partial class SplineCurveEditing
{
    /// <summary>Inserts copies of an interior knot without changing the spatial curve's shape or parameterization.</summary>
    public static SplineCurve3d InsertKnot(SplineCurve3d curve, double parameter, int count = 1) =>
        InsertCopies(Source(curve), parameter, count).Spatial();

    /// <summary>Inserts copies of an interior knot without changing the scalar curve's shape or parameterization.</summary>
    public static ScalarSpline InsertKnot(ScalarSpline curve, double parameter, int count = 1) =>
        InsertCopies(Source(curve), parameter, count).Scalar();

    /// <summary>Inserts the supplied interior knots, including repetitions, preserving the parameterized geometry.</summary>
    public static SplineCurve3d RefineKnots(SplineCurve3d curve, IEnumerable<double> knots) =>
        Refine(Source(curve), knots).Spatial();

    /// <summary>Inserts the supplied interior knots, including repetitions, preserving the parameterized scalar function.</summary>
    public static ScalarSpline RefineKnots(ScalarSpline curve, IEnumerable<double> knots) =>
        Refine(Source(curve), knots).Scalar();

    /// <summary>Extracts one clamped rational or polynomial Bézier curve per nonempty span, in parameter order.</summary>
    public static IReadOnlyList<SplineCurve3d> ExtractBezierSpans(SplineCurve3d curve) =>
        Array.AsReadOnly(Extract(Source(curve)).Select(segment => segment.Spatial()).ToArray());

    /// <summary>Extracts one clamped scalar Bézier curve per nonempty span, in parameter order.</summary>
    public static IReadOnlyList<ScalarSpline> ExtractBezierSpans(ScalarSpline curve) =>
        Array.AsReadOnly(Extract(Source(curve)).Select(segment => segment.Scalar()).ToArray());

    /// <summary>Returns two clamped open curves; each retains its own sided limit at the split.</summary>
    public static (SplineCurve3d Left, SplineCurve3d Right) Split(SplineCurve3d curve, double parameter)
    {
        CurveSource source = Source(curve);
        CheckInterior(source.Definition, parameter);
        return (Restrict(source, source.Definition.Minimum, parameter).Spatial(),
            Restrict(source, parameter, source.Definition.Maximum).Spatial());
    }

    /// <summary>Returns two clamped open scalar curves with their original parameter intervals.</summary>
    public static (ScalarSpline Left, ScalarSpline Right) Split(ScalarSpline curve, double parameter)
    {
        CurveSource source = Source(curve);
        CheckInterior(source.Definition, parameter);
        return (Restrict(source, source.Definition.Minimum, parameter).Scalar(),
            Restrict(source, parameter, source.Definition.Maximum).Scalar());
    }

    /// <summary>Returns a clamped open spatial curve over a nonempty subinterval, with inward endpoint limits.</summary>
    public static SplineCurve3d Trim(SplineCurve3d curve, double minimum, double maximum) =>
        Restrict(Source(curve), minimum, maximum).Spatial();

    /// <summary>Returns a clamped open scalar curve over a nonempty subinterval, with inward endpoint limits.</summary>
    public static ScalarSpline Trim(ScalarSpline curve, double minimum, double maximum) =>
        Restrict(Source(curve), minimum, maximum).Scalar();

    /// <summary>Maps the active domain and exterior knots by the same increasing affine parameter map.</summary>
    public static SplineCurve3d RemapDomain(SplineCurve3d curve, double minimum, double maximum) =>
        Remap(Source(curve), minimum, maximum, false).Spatial();

    /// <summary>Maps the active scalar domain and exterior knots by the same increasing affine parameter map.</summary>
    public static ScalarSpline RemapDomain(ScalarSpline curve, double minimum, double maximum) =>
        Remap(Source(curve), minimum, maximum, false).Scalar();

    /// <summary>Reverses traversal within the original domain. Left and right limits exchange roles.</summary>
    public static SplineCurve3d Reverse(SplineCurve3d curve)
    {
        CurveSource source = Source(curve);
        return Remap(source, source.Definition.Minimum, source.Definition.Maximum, true).Spatial();
    }

    /// <summary>Reverses a scalar spline's parameter direction within the original domain.</summary>
    public static ScalarSpline Reverse(ScalarSpline curve)
    {
        CurveSource source = Source(curve);
        return Remap(source, source.Definition.Minimum, source.Definition.Maximum, true).Scalar();
    }

    /// <summary>Raises the degree of an open spatial curve while retaining its shape and knot continuity.</summary>
    public static SplineCurve3d ElevateDegree(SplineCurve3d curve, int degreeIncrease = 1) =>
        Elevate(Source(curve), degreeIncrease).Spatial();

    /// <summary>Raises the degree of an open scalar spline while retaining its function and knot continuity.</summary>
    public static ScalarSpline ElevateDegree(ScalarSpline curve, int degreeIncrease = 1) =>
        Elevate(Source(curve), degreeIncrease).Scalar();

    /// <summary>Returns a spatial curve with one replacement control. Periodic edits must preserve the seam.</summary>
    public static SplineCurve3d WithControlPoint(SplineCurve3d curve, int index, Vector3d point) =>
        ReplacePoint(Source(curve), index, point).Spatial();

    /// <summary>Returns a scalar curve with one replacement coefficient. Periodic edits must preserve the seam.</summary>
    public static ScalarSpline WithCoefficient(ScalarSpline curve, int index, double coefficient) =>
        ReplacePoint(Source(curve), index, new(coefficient, 0, 0)).Scalar();

    /// <summary>Returns a spatial curve with one replacement positive finite weight.</summary>
    public static SplineCurve3d WithWeight(SplineCurve3d curve, int index, double weight) =>
        ReplaceWeight(Source(curve), index, weight).Spatial();

    /// <summary>Returns a scalar curve with one replacement positive finite weight.</summary>
    public static ScalarSpline WithWeight(ScalarSpline curve, int index, double weight) =>
        ReplaceWeight(Source(curve), index, weight).Scalar();

    private static CurveSource InsertCopies(CurveSource curve, double parameter, int count)
    {
        if (count < 1 || count > curve.Definition.Degree + 1)
        { throw new ArgumentOutOfRangeException(nameof(count)); }
        return Refine(curve, Enumerable.Repeat(parameter, count));
    }

    private static CurveSource Refine(CurveSource curve, IEnumerable<double> parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        double[] requested = parameters.Order().ToArray();
        if (requested.Length == 0) { return curve; }
        SplineDefinition definition = curve.Definition;
        foreach (var group in requested.GroupBy(parameter => parameter))
        {
            CheckInterior(definition, group.Key);
            int existing = definition.Knots.Count(k => k == group.Key);
            if (group.Count() > definition.Degree + 1 - existing)
            { throw new ArgumentException("Knot multiplicity would exceed degree plus one.", nameof(parameters)); }
        }
        Vector3d origin = curve.EditOrigin();
        SplineNet<HomogeneousPoint> net = curve.Net(origin);
        foreach (double knot in requested) { net = SplineEditing.Insert(net, knot, HomogeneousPoint.Blend); }
        return CurveSource.FromNet(net, definition.IsPeriodic, origin);
    }

    private static CurveSource Restrict(CurveSource curve, double minimum, double maximum)
    {
        CheckRange(curve.Definition, minimum, maximum);
        Vector3d origin = curve.EditOrigin();
        return CurveSource.FromNet(SplineEditing.Restrict(curve.Net(origin), minimum, maximum, HomogeneousPoint.Blend),
            origin: origin);
    }

    private static IEnumerable<CurveSource> Extract(CurveSource curve)
    {
        Vector3d origin = curve.EditOrigin();
        foreach (BezierSpan<HomogeneousPoint> span in SplineEditing.Extract(curve.Net(origin), HomogeneousPoint.Blend))
        {
            yield return CurveSource.FromNet(AsBezier(span.Minimum, span.Maximum, span.Controls), origin: origin);
        }
    }

    internal static SplineNet<T> AsBezier<T>(double minimum, double maximum, T[] controls) =>
        new(controls.Length - 1, Enumerable.Repeat(minimum, controls.Length)
            .Concat(Enumerable.Repeat(maximum, controls.Length)).ToArray(), controls);

    private static CurveSource Remap(CurveSource curve, double minimum, double maximum, bool reverse)
    {
        if (!double.IsFinite(minimum) || !double.IsFinite(maximum - minimum) || !(minimum < maximum))
        { throw new ArgumentOutOfRangeException(nameof(maximum), "The new parameter domain must have positive finite width."); }
        SplineDefinition definition = curve.Definition;
        double oldMinimum = definition.Minimum;
        double oldMaximum = definition.Maximum;
        if (!reverse && minimum == oldMinimum && maximum == oldMaximum) { return curve; }
        IEnumerable<double> ordered = reverse ? definition.Knots.Reverse() : definition.Knots;
        double[] source = ordered.ToArray();
        var knots = new double[source.Length];
        for (int i = 0; i < knots.Length; i++)
        {
            double k = source[i];
            double first = reverse ? oldMaximum : oldMinimum;
            double last = reverse ? oldMinimum : oldMaximum;
            double offset = reverse ? oldMaximum - k : k - oldMinimum;
            knots[i] = k == first ? minimum : k == last ? maximum : reverse
                ? minimum + offset
                : System.Math.FusedMultiplyAdd(offset / (oldMaximum - oldMinimum), maximum - minimum, minimum);
            if (!double.IsFinite(knots[i]) || (i > 0 && source[i] != source[i - 1] && knots[i] <= knots[i - 1]))
            { throw new ArithmeticException("A distinct parameter knot could not be represented after remapping."); }
        }
        return new(new(definition.Degree, knots, reverse ? definition.Weights.Reverse() : definition.Weights,
            definition.IsPeriodic), reverse ? curve.Points.Reverse().ToArray() : curve.Points);
    }

    private static CurveSource Elevate(CurveSource curve, int increase)
    {
        if (increase < 1) { throw new ArgumentOutOfRangeException(nameof(increase)); }
        CheckOpen(curve.Definition);
        int degree = checked(curve.Definition.Degree + increase);
        Vector3d origin = curve.EditOrigin();
        SplineNet<HomogeneousPoint> original = curve.Net(origin);
        BezierSpan<HomogeneousPoint>[] spans = SplineEditing.Extract(original, HomogeneousPoint.Blend);
        var knots = new List<double>();
        var controls = new List<HomogeneousPoint>();
        foreach (var span in spans)
        {
            knots.AddRange(Enumerable.Repeat(span.Minimum, degree + 1));
            controls.AddRange(SplineEditing.ElevateBezier(span.Controls, degree, HomogeneousPoint.Blend));
        }
        knots.AddRange(Enumerable.Repeat(original.Maximum, degree + 1));
        SplineNet<HomogeneousPoint> elevated = new(degree, knots.ToArray(), controls.ToArray());
        foreach (var group in original.Knots.Where(k => k > original.Minimum && k < original.Maximum).GroupBy(k => k))
        {
            for (int copies = degree + 1; copies > group.Count() + increase; copies--)
            {
                var reduced = SplineEditing.Remove(elevated, group.Key, HomogeneousPoint.Solve);
                var reconstructed = SplineEditing.Insert(reduced, group.Key, HomogeneousPoint.Blend);
                HomogeneousPoint.CheckReconstruction(elevated.Controls, reconstructed.Controls, degree);
                elevated = reduced;
            }
        }
        return CurveSource.FromNet(elevated, origin: origin);
    }

    private static CurveSource ReplacePoint(CurveSource curve, int index, Vector3d value)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual((uint)index, (uint)curve.Points.Length);
        curve.Points[index] = value;
        return curve;
    }

    private static CurveSource ReplaceWeight(CurveSource curve, int index, double weight)
    {
        double[] weights = curve.Definition.Weights.ToArray();
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual((uint)index, (uint)weights.Length);
        weights[index] = weight;
        return new(new(curve.Definition.Degree, curve.Definition.Knots, weights, curve.Definition.IsPeriodic), curve.Points);
    }

    internal static void CheckInterior(SplineDefinition definition, double parameter)
    {
        if (!(parameter > definition.Minimum && parameter < definition.Maximum))
        { throw new ArgumentOutOfRangeException(nameof(parameter), "The parameter must lie strictly inside the spline domain."); }
    }

    internal static void CheckRange(SplineDefinition definition, double minimum, double maximum)
    {
        if (!(minimum >= definition.Minimum && maximum <= definition.Maximum && minimum < maximum))
        { throw new ArgumentOutOfRangeException(nameof(minimum), "The interval must be nonempty and lie inside the spline domain."); }
    }

    private static void CheckOpen(SplineDefinition definition)
    {
        if (definition.IsPeriodic)
        { throw new NotSupportedException("This operation requires an open curve under the current periodic seam contract."); }
    }

    private static CurveSource Source(SplineCurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return new(curve.Definition, curve.ControlPoints.ToArray());
    }

    private static CurveSource Source(ScalarSpline curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return new(curve.Definition, curve.Coefficients.Select(c => new Vector3d(c, 0, 0)).ToArray());
    }
}
