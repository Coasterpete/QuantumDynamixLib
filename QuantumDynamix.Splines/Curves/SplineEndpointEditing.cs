using System;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines.Curves;

/// <summary>An endpoint of a curve, following increasing parameter.</summary>
public enum CurveEndpoint
{
    /// <summary>The minimum parameter.</summary>
    Start,
    /// <summary>The maximum parameter.</summary>
    End
}

/// <summary>Target position and optional parameter derivatives. Include the first derivative to set the second.</summary>
/// <param name="Position">The target in metres.</param>
/// <param name="FirstDerivative">Target velocity in metres per parameter unit.</param>
/// <param name="SecondDerivative">Target acceleration in metres per parameter unit squared.</param>
public readonly record struct CurveEndpointTarget(Vector3d Position, Vector3d? FirstDerivative = null, Vector3d? SecondDerivative = null)
{
    /// <summary>Builds a G2 target using a directed tangent, a perpendicular curvature vector and explicit parameter motion.</summary>
    /// <remarks>Curvature is in inverse metres. Parameter speed is positive, in metres per parameter unit.
    /// Speed rate is in metres per parameter unit squared.</remarks>
    public static CurveEndpointTarget FromGeometry(Vector3d position, Vector3d tangent, Vector3d curvatureVector,
        double parameterSpeed, double parameterSpeedRate = 0)
    {
        if (!(parameterSpeed > 0) || !double.IsFinite(parameterSpeed) || !double.IsFinite(parameterSpeedRate))
        { throw new ArgumentOutOfRangeException(nameof(parameterSpeed)); }
        Vector3d direction = tangent.Normalized();
        double magnitude = curvatureVector.Length;
        if (magnitude > 0 && System.Math.Abs(Vector3d.Dot(direction, curvatureVector.Normalized())) > 1.4210854715202004e-14)
        { throw new ArgumentException("Curvature must be perpendicular to the directed tangent.", nameof(curvatureVector)); }
        return new(position, direction * parameterSpeed,
            (curvatureVector * parameterSpeed) * parameterSpeed + direction * parameterSpeedRate);
    }
}

/// <summary>A strict join and its measured compatibility at the seam.</summary>
/// <param name="Curve">The joined spline with the original two parameter intervals.</param>
/// <param name="Continuity">Residuals between the original inward endpoint jets.</param>
public readonly record struct SplineJoinResult(SplineCurve3d Curve, CurveContinuitySample Continuity);

public static partial class SplineCurveEditing
{
    /// <summary>Changes up to three controls at a clamped endpoint to match a position and optional derivatives.</summary>
    /// <remarks>Weights and knots are retained. The chosen constraints can move the opposite endpoint on a short curve.</remarks>
    public static SplineCurve3d MatchEndpoint(SplineCurve3d curve, CurveEndpoint endpoint, CurveEndpointTarget target)
    {
        CurveSource source = Source(curve);
        CheckOpen(source.Definition);
        bool first = IsStart(endpoint);
        CheckClamped(source.Definition, first);
        if (target.SecondDerivative.HasValue && !target.FirstDerivative.HasValue)
        { throw new ArgumentException("Supply a first derivative when matching a second derivative.", nameof(target)); }
        int order = target.SecondDerivative.HasValue ? 2 : target.FirstDerivative.HasValue ? 1 : 0;
        if (order > source.Definition.Degree)
        { throw new ArgumentException("The curve degree cannot support the requested independent endpoint constraints.", nameof(target)); }

        double parameter = first ? curve.Minimum : curve.Maximum;
        EvaluationSide side = first ? EvaluationSide.Right : EvaluationSide.Left;
        SplineBasisSample basis = source.Definition.EvaluateBasis(parameter, order, side);
        Vector3d[] points = source.Points;
        Vector3d[] targets = [Vector3d.Zero, target.FirstDerivative.GetValueOrDefault(), target.SecondDerivative.GetValueOrDefault()];
        for (int d = 0; d <= order; d++)
        {
            int pivot = first ? d : basis.Count - 1 - d;
            Vector3d rhs = targets[d];
            for (int j = 0; j < basis.Count; j++)
            {
                if (j != pivot && basis[d, j] != 0)
                { rhs -= (points[basis.FirstControlPoint + j] - target.Position) * basis[d, j]; }
            }
            double diagonal = basis[d, pivot];
            if (diagonal == 0) { throw new ArithmeticException("The endpoint basis equation has a zero pivot."); }
            points[basis.FirstControlPoint + pivot] = target.Position + rhs / diagonal;
        }

        // Verify the actual stored binary64 controls using origin-relative derivative sums.
        for (int d = 0; d <= order; d++)
        {
            Vector3d actual = default;
            double termMagnitude = 0;
            for (int j = 0; j < basis.Count; j++)
            {
                if (basis[d, j] == 0) { continue; }
                Vector3d term = (points[basis.FirstControlPoint + j] - target.Position) * basis[d, j];
                actual += term;
                termMagnitude = System.Math.Max(termMagnitude, term.Length);
            }
            double scale = System.Math.Max(termMagnitude, targets[d].Length);
            if ((actual - targets[d]).Length > (64 * 2.2204460492503131e-16 * basis.Count) * scale)
            { throw new ArithmeticException("The requested endpoint jet is below the resolution of the stored controls."); }
        }
        return source.Spatial();
    }

    /// <summary>Joins adjacent clamped open splines of equal degree at a common endpoint.</summary>
    /// <remarks>The shared endpoint must coincide exactly in the stored positions. Matching and remapping are explicit edits.</remarks>
    public static SplineJoinResult Join(SplineCurve3d incoming, SplineCurve3d outgoing, CurveContinuityTolerance tolerance)
    {
        ArgumentNullException.ThrowIfNull(incoming);
        ArgumentNullException.ThrowIfNull(outgoing);
        var curve = JoinGeometry(incoming, outgoing);
        return new(curve, CurveContinuity.MeasureJoin(incoming, outgoing, tolerance));
    }

    /// <summary>Continues the terminal homogeneous Bézier polynomial over an extended open-curve domain.</summary>
    /// <remarks>The continued span must retain finite positive Bernstein weights. The new seam has explicit sided jets.</remarks>
    public static SplineCurve3d Extend(SplineCurve3d curve, CurveEndpoint endpoint, double newParameter)
    {
        CurveSource original = Source(curve);
        CheckOpen(original.Definition);
        bool first = IsStart(endpoint);
        if (!double.IsFinite(newParameter) || (first ? newParameter >= curve.Minimum : newParameter <= curve.Maximum))
        { throw new ArgumentOutOfRangeException(nameof(newParameter)); }
        SplineCurve3d clamped = IsClamped(original.Definition, true) && IsClamped(original.Definition, false)
            ? curve : Restrict(original, curve.Minimum, curve.Maximum).Spatial();
        CurveSource clampedSource = Source(clamped);
        Vector3d origin = clampedSource.EditOrigin();
        var pieces = SplineEditing.Extract(clampedSource.Net(origin), HomogeneousPoint.Blend);
        var span = first ? pieces[0] : pieces[^1];
        double width = span.Maximum - span.Minimum;
        double seam = first ? 0 : 1;
        double exterior = (newParameter - span.Minimum) / width;
        if (!double.IsFinite(exterior) || exterior == seam)
        { throw new ArithmeticException("The extended Bézier interval cannot be represented in the terminal parameter scale."); }

        int degree = original.Definition.Degree;
        double a = first ? exterior : seam;
        double b = first ? seam : exterior;
        var extended = new HomogeneousPoint[degree + 1];
        var work = new HomogeneousPoint[degree + 1];
        for (int i = 0; i <= degree; i++)
        {
            span.Controls.CopyTo(work, 0);
            for (int level = 0; level < degree; level++)
            {
                double value = level < degree - i ? a : b;
                var blend = new KnotBlend(value, 0, 1);
                for (int j = 0; j < degree - level; j++) { work[j] = HomogeneousPoint.Blend(work[j], work[j + 1], blend); }
            }
            extended[i] = work[0];
        }
        double minimum = first ? newParameter : curve.Maximum;
        double maximum = first ? curve.Minimum : newParameter;
        CurveSource continuation = CurveSource.FromNet(AsBezier(minimum, maximum, extended), origin: origin);
        continuation.Points[first ? ^1 : 0] = clamped.ControlPoints[first ? 0 : ^1];
        return first ? JoinGeometry(continuation.Spatial(), clamped) : JoinGeometry(clamped, continuation.Spatial());
    }

    private static SplineCurve3d JoinGeometry(SplineCurve3d incoming, SplineCurve3d outgoing)
    {
        SplineDefinition a = incoming.Definition;
        SplineDefinition b = outgoing.Definition;
        CheckOpen(a);
        CheckOpen(b);
        CheckClamped(a, true);
        CheckClamped(a, false);
        CheckClamped(b, true);
        CheckClamped(b, false);
        if (a.Degree != b.Degree || a.Maximum != b.Minimum || incoming.ControlPoints[^1] != outgoing.ControlPoints[0])
        { throw new ArgumentException("A strict join requires matching degrees, adjacent domains, and a common endpoint.", nameof(outgoing)); }

        double[] weights = a.Weights.Select(w => w / a.Weights[^1]).Concat(b.Weights.Skip(1).Select(w => w / b.Weights[0])).ToArray();
        if (weights.Any(w => !(w > 0) || !double.IsFinite(w)))
        { throw new ArithmeticException("The joined homogeneous weight scales are not representable."); }
        return new(new(a.Degree, a.Knots.Take(a.Knots.Count - 1).Concat(b.Knots.Skip(b.Degree + 1)), weights),
            incoming.ControlPoints.Concat(outgoing.ControlPoints.Skip(1)));
    }

    private static bool IsStart(CurveEndpoint endpoint) => endpoint switch
    {
        CurveEndpoint.Start => true,
        CurveEndpoint.End => false,
        _ => throw new ArgumentOutOfRangeException(nameof(endpoint))
    };

    private static bool IsClamped(SplineDefinition definition, bool first) => first
        ? definition.Knots[0] == definition.Minimum : definition.Knots[^1] == definition.Maximum;

    private static void CheckClamped(SplineDefinition definition, bool first)
    {
        if (!IsClamped(definition, first)) { throw new ArgumentException("The requested endpoint must be clamped."); }
    }
}
