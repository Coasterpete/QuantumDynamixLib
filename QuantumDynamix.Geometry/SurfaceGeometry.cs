using System;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Geometry;

/// <summary>Conditions for reporting a surface normal and curvature.</summary>
/// <param name="MinimumUSpeed">Minimum U partial magnitude, in metres per U unit.</param>
/// <param name="MinimumVSpeed">Minimum V partial magnitude, in metres per V unit.</param>
/// <param name="MinimumSine">Minimum sine of the angle between partials, in the range [0, 1).</param>
public readonly record struct SurfaceGeometryTolerance(double MinimumUSpeed, double MinimumVSpeed, double MinimumSine);

/// <summary>Availability of the differential geometry associated with a surface jet.</summary>
public enum SurfaceGeometryStatus
{
    /// <summary>First and second differential geometry are available.</summary>
    Regular,
    /// <summary>A first partial is unavailable at the selected side.</summary>
    FirstPartialsUnavailable,
    /// <summary>The partials fail the speed or angular threshold.</summary>
    SingularTangentFrame,
    /// <summary>A second partial is unavailable at the selected side.</summary>
    SecondPartialsUnavailable,
    /// <summary>A metric, second form, or curvature value could not be represented.</summary>
    NumericalFailure
}

/// <summary>Symmetric coefficients of a bilinear form on the U and V parameter directions.</summary>
/// <param name="UU">The U, U coefficient.</param>
/// <param name="UV">The shared mixed coefficient.</param>
/// <param name="VV">The V, V coefficient.</param>
public readonly record struct SurfaceForm2d(double UU, double UV, double VV);

/// <summary>Signed curvature for the orientation given by the U partial crossed with the V partial.</summary>
/// <param name="MinimumPrincipal">The smaller principal curvature, in inverse metres.</param>
/// <param name="MaximumPrincipal">The larger principal curvature, in inverse metres.</param>
/// <param name="Gaussian">The product of principal curvatures, in inverse square metres.</param>
/// <param name="Mean">The mean principal curvature, in inverse metres.</param>
public readonly record struct SurfaceCurvatures(double MinimumPrincipal, double MaximumPrincipal, double Gaussian, double Mean);

/// <summary>Differential geometry computed from a surface jet, retaining the jet on degeneracy.</summary>
/// <param name="Jet">The original position and partial derivatives.</param>
/// <param name="Status">The reason for any unavailable differential geometry.</param>
/// <param name="TangentU">The unit U tangent, when available.</param>
/// <param name="TangentV">The orthogonal unit tangent oriented toward increasing V, when available.</param>
/// <param name="Normal">The oriented unit normal, when available.</param>
/// <param name="FirstForm">The first fundamental form in the original parameter coordinates.</param>
/// <param name="SecondForm">The second fundamental form in the original parameter coordinates.</param>
/// <param name="Curvatures">The signed curvatures, when available.</param>
public readonly record struct SurfaceGeometrySample(SurfaceJet3d Jet, SurfaceGeometryStatus Status,
    Vector3d? TangentU = null, Vector3d? TangentV = null, Vector3d? Normal = null,
    SurfaceForm2d? FirstForm = null, SurfaceForm2d? SecondForm = null, SurfaceCurvatures? Curvatures = null);

/// <summary>Computes normal frames, fundamental forms and curvatures for a tensor-product surface jet.</summary>
public static class SurfaceGeometry
{
    /// <summary>Analyzes a jet using the caller's speed and angular thresholds.</summary>
    public static SurfaceGeometrySample Evaluate(SurfaceJet3d jet, SurfaceGeometryTolerance tolerance)
    {
        if (!double.IsFinite(tolerance.MinimumUSpeed) || tolerance.MinimumUSpeed < 0
            || !double.IsFinite(tolerance.MinimumVSpeed) || tolerance.MinimumVSpeed < 0
            || !(tolerance.MinimumSine >= 0 && tolerance.MinimumSine < 1))
        { throw new ArgumentOutOfRangeException(nameof(tolerance)); }

        if (!jet.HasDerivative(1, 0) || !jet.HasDerivative(0, 1))
        { return new(jet, SurfaceGeometryStatus.FirstPartialsUnavailable); }

        SurfaceGeometrySample sample = new(jet, SurfaceGeometryStatus.NumericalFailure);
        try
        {
            Vector3d u = jet.Derivative(1, 0);
            Vector3d v = jet.Derivative(0, 1);
            double uLength = u.Length;
            double vLength = v.Length;
            if (!(uLength > tolerance.MinimumUSpeed) || !(vLength > tolerance.MinimumVSpeed))
            { return new(jet, SurfaceGeometryStatus.SingularTangentFrame); }
            Vector3d tangentU = u.Normalized();
            Vector3d unitV = v.Normalized();
            Vector3d cross = Vector3d.Cross(tangentU, unitV);
            double sine = cross.Length;
            if (!(sine > tolerance.MinimumSine)) { return new(jet, SurfaceGeometryStatus.SingularTangentFrame); }
            Vector3d normal = cross.Normalized();
            Vector3d tangentV = Vector3d.Cross(normal, tangentU).Normalized();
            sample = sample with { TangentU = tangentU, TangentV = tangentV, Normal = normal };
            double cosine = Vector3d.Dot(tangentU, unitV);
            double r12 = vLength * cosine;
            double r22 = vLength * sine;
            double metricU = uLength * uLength;
            double metricV = vLength * vLength;
            if (metricU == 0 || metricV == 0) { return sample; }
            sample = sample with { FirstForm = FiniteForm(metricU, uLength * r12, metricV) };
            if (!jet.HasDerivative(2, 0) || !jet.HasDerivative(1, 1) || !jet.HasDerivative(0, 2))
            { return sample with { Status = SurfaceGeometryStatus.SecondPartialsUnavailable }; }

            double e = Vector3d.Dot(normal, jet.Derivative(2, 0));
            double f = Vector3d.Dot(normal, jet.Derivative(1, 1));
            double g = Vector3d.Dot(normal, jet.Derivative(0, 2));
            sample = sample with { SecondForm = FiniteForm(e, f, g) };

            // The surface Jacobian factors as [tangentU tangentV] R. In that orthonormal
            // basis the shape operator is the symmetric matrix R^-T II R^-1.
            if (r22 == 0) { return sample; }
            double diagonalU = e / uLength / uLength;
            double mixed = System.Math.FusedMultiplyAdd(-r12, diagonalU, f / uLength) / r22;
            double diagonalV = (System.Math.FusedMultiplyAdd(-r12, f / uLength, g) / r22 - r12 * mixed) / r22;
            SurfaceCurvatures curvature = Eigenvalues(diagonalU, mixed, diagonalV);
            return sample with { Status = SurfaceGeometryStatus.Regular, Curvatures = curvature };
        }
        catch (ArithmeticException) { return sample; }
        catch (ArgumentOutOfRangeException) { return sample; }
    }

    private static SurfaceForm2d FiniteForm(double uu, double uv, double vv)
    {
        if (!double.IsFinite(uu) || !double.IsFinite(uv) || !double.IsFinite(vv))
        { throw new ArithmeticException("A fundamental form exceeds finite range."); }
        return new(uu, uv, vv);
    }

    private static SurfaceCurvatures Eigenvalues(double a, double b, double d)
    {
        double scale = System.Math.Max(System.Math.Abs(a), System.Math.Max(System.Math.Abs(b), System.Math.Abs(d)));
        if (!double.IsFinite(scale)) { throw new ArithmeticException("The shape operator exceeds finite range."); }
        if (scale == 0) { return default; }
        double normalizedA = a / scale;
        double normalizedB = b / scale;
        double normalizedD = d / scale;
        double mean = (normalizedA + normalizedD) * 0.5;
        double radius = double.Hypot((normalizedA - normalizedD) * 0.5, normalizedB);
        double large = (mean + System.Math.CopySign(radius, mean)) * scale;
        if (!double.IsFinite(large)) { throw new ArithmeticException("A principal curvature exceeds finite range."); }
        // det / large, dividing the larger coefficient first to retain the smaller physical scale.
        double largerDiagonal = System.Math.Abs(a) >= System.Math.Abs(d) ? a : d;
        double smallerDiagonal = System.Math.Abs(a) >= System.Math.Abs(d) ? d : a;
        double small = System.Math.FusedMultiplyAdd(largerDiagonal / large, smallerDiagonal, -(b / large * b));
        double k1 = System.Math.Min(large, small);
        double k2 = System.Math.Max(large, small);
        double gaussian = k1 * k2;
        if (!double.IsFinite(gaussian) || !double.IsFinite(k1) || !double.IsFinite(k2))
        { throw new ArithmeticException("Curvature exceeds finite range."); }
        return new(k1, k2, gaussian, mean * scale);
    }
}
