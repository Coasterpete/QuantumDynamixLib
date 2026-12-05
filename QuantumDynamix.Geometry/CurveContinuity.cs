using System;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Geometry;

/// <summary>Independent absolute tolerances for measuring a curve join.</summary>
/// <param name="PositionMetres">Position gap in metres.</param>
/// <param name="FirstDerivative">First derivative mismatch in metres per common parameter unit.</param>
/// <param name="SecondDerivative">Second derivative mismatch in metres per common parameter unit squared.</param>
/// <param name="ThirdDerivative">Third derivative mismatch in metres per common parameter unit cubed.</param>
/// <param name="TangentRadians">Directed tangent angle in radians.</param>
/// <param name="CurvaturePerMetre">Curvature-vector mismatch in inverse metres.</param>
/// <param name="MinimumParameterSpeed">Minimum speed in metres per common parameter unit.</param>
public readonly record struct CurveContinuityTolerance(double PositionMetres, double FirstDerivative, double SecondDerivative,
    double ThirdDerivative, double TangentRadians, double CurvaturePerMetre, double MinimumParameterSpeed = 0);

/// <summary>Sided join residuals. Unavailable geometric measurements are null.</summary>
/// <param name="PositionGapMetres">Endpoint separation in metres.</param>
/// <param name="FirstDerivativeError">First parameter-derivative difference magnitude.</param>
/// <param name="SecondDerivativeError">Second parameter-derivative difference magnitude.</param>
/// <param name="ThirdDerivativeError">Third parameter-derivative difference magnitude.</param>
/// <param name="TangentAngleRadians">Directed angle in [0, pi], absent at a stationary tangent.</param>
/// <param name="CurvatureVectorDifference">Incoming minus outgoing curvature vector in inverse metres.</param>
/// <param name="ParametricOrder">Highest matched C order. Minus one denotes a position mismatch.</param>
/// <param name="G0">Whether positions match.</param>
/// <param name="G1">Whether position and directed tangent match, or null if unresolved.</param>
/// <param name="G2">Whether position, tangent and curvature vector match, or null if unresolved.</param>
public readonly record struct CurveContinuitySample(double PositionGapMetres, double? FirstDerivativeError,
    double? SecondDerivativeError, double? ThirdDerivativeError, double? TangentAngleRadians,
    Vector3d? CurvatureVectorDifference, int ParametricOrder, bool G0, bool? G1, bool? G2);

/// <summary>Measures and aligns directed curves using explicitly sided derivatives and supplied frames.</summary>
public static class CurveContinuity
{
    /// <summary>Measures the join from the end of the incoming curve to the start of the outgoing curve.</summary>
    /// <remarks>Scales are positive derivatives of each native parameter with respect to the common join parameter.
    /// Reverse a curve explicitly to compare the opposite traversal.</remarks>
    public static CurveContinuitySample MeasureJoin(SplineCurve3d incoming, SplineCurve3d outgoing,
        CurveContinuityTolerance tolerance, double incomingParameterScale = 1, double outgoingParameterScale = 1)
    {
        ArgumentNullException.ThrowIfNull(incoming);
        ArgumentNullException.ThrowIfNull(outgoing);
        return Measure(incoming.Evaluate(incoming.Maximum, EvaluationSide.Left),
            outgoing.Evaluate(outgoing.Minimum, EvaluationSide.Right), tolerance, incomingParameterScale, outgoingParameterScale);
    }

    /// <summary>Compares two supplied jets, for example the sided limits at an interior knot or periodic seam.</summary>
    public static CurveContinuitySample Measure(CurveJet3d incoming, CurveJet3d outgoing,
        CurveContinuityTolerance tolerance, double incomingParameterScale = 1, double outgoingParameterScale = 1)
    {
        Nonnegative(tolerance.PositionMetres);
        Nonnegative(tolerance.FirstDerivative);
        Nonnegative(tolerance.SecondDerivative);
        Nonnegative(tolerance.ThirdDerivative);
        Nonnegative(tolerance.TangentRadians);
        Nonnegative(tolerance.CurvaturePerMetre);
        Nonnegative(tolerance.MinimumParameterSpeed);
        if (!(incomingParameterScale > 0) || !double.IsFinite(incomingParameterScale))
        { throw new ArgumentOutOfRangeException(nameof(incomingParameterScale)); }
        if (!(outgoingParameterScale > 0) || !double.IsFinite(outgoingParameterScale))
        { throw new ArgumentOutOfRangeException(nameof(outgoingParameterScale)); }

        double gap = (incoming.Position - outgoing.Position).Length;
        double? first = Difference(1);
        double? second = Difference(2);
        double? third = Difference(3);
        bool g0 = gap <= tolerance.PositionMetres;
        int order = !g0 ? -1 : first is null || first > tolerance.FirstDerivative ? 0
            : second is null || second > tolerance.SecondDerivative ? 1
            : third is null || third > tolerance.ThirdDerivative ? 2 : 3;
        double? angle = null;
        Vector3d? curvature = null;
        if (first.HasValue)
        {
            Vector3d a = incoming.FirstDerivative;
            Vector3d b = outgoing.FirstDerivative;
            if (a.Length * incomingParameterScale > tolerance.MinimumParameterSpeed
                && b.Length * outgoingParameterScale > tolerance.MinimumParameterSpeed)
            {
                Vector3d unitA = a.Normalized();
                Vector3d unitB = b.Normalized();
                angle = System.Math.Atan2(Vector3d.Cross(unitA, unitB).Length, Vector3d.Dot(unitA, unitB));
                if (second.HasValue)
                {
                    curvature = CurveGeometry.Evaluate(new(incoming.Position, a, incoming.SecondDerivative, default, 2)).CurvatureVector
                        - CurveGeometry.Evaluate(new(outgoing.Position, b, outgoing.SecondDerivative, default, 2)).CurvatureVector;
                }
            }
        }
        bool? g1 = !g0 ? false : angle.HasValue ? angle.Value <= tolerance.TangentRadians : null;
        bool? g2 = g1 == false ? false : curvature.HasValue && g1 == true
            ? curvature.Value.Length <= tolerance.CurvaturePerMetre : null;
        return new(gap, first, second, third, angle, curvature, order, g0, g1, g2);

        double? Difference(int derivativeOrder)
        {
            if (incoming.DerivativeOrder < derivativeOrder || outgoing.DerivativeOrder < derivativeOrder) { return null; }
            Vector3d a = incoming.Derivative(derivativeOrder);
            Vector3d b = outgoing.Derivative(derivativeOrder);
            for (int i = 0; i < derivativeOrder; i++) { a *= incomingParameterScale; b *= outgoingParameterScale; }
            return (a - b).Length;
        }

        static void Nonnegative(double value)
        {
            if (!double.IsFinite(value) || value < 0) { throw new ArgumentOutOfRangeException(nameof(tolerance)); }
        }
    }

    /// <summary>Aligns a curve by mapping the supplied source pose onto the supplied target pose.</summary>
    /// <remarks>Poses establish roll explicitly. The SDK does not infer frame orientation from a centerline.</remarks>
    public static SplineCurve3d Align(SplineCurve3d curve, RigidPose3d source, RigidPose3d target)
    {
        source.Validate(nameof(source));
        target.Validate(nameof(target));
        Matrix3x3d linear = target.Orientation.ToRotationMatrix() * source.Orientation.ToRotationMatrix().Transposed();
        return new AffineTransform3d(linear, target.Position - linear * source.Position).TransformCurve(curve);
    }
}
