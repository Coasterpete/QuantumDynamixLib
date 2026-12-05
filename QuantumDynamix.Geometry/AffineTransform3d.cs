using System;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Geometry;

/// <summary>An affine map of FP64 column vectors, with a translation in metres.</summary>
/// <param name="Linear">The linear part of the map, including reflection or scale.</param>
/// <param name="Translation">The displacement applied to points, in metres.</param>
public readonly record struct AffineTransform3d(Matrix3x3d Linear, Vector3d Translation)
{
    /// <summary>Gets the identity transformation.</summary>
    public static AffineTransform3d Identity => new(Matrix3x3d.Identity, Vector3d.Zero);

    /// <summary>Builds a translation by the given displacement in metres.</summary>
    public static AffineTransform3d Translate(Vector3d displacement) => new(Matrix3x3d.Identity, displacement);

    /// <summary>Builds a right-handed rotation from a quaternion, optionally about a pivot in metres.</summary>
    public static AffineTransform3d Rotate(Quaterniond rotation, Vector3d pivot = default) =>
        AboutPivot(rotation.ToRotationMatrix(), pivot);

    /// <summary>Scales all directions by the same factor about the supplied pivot.</summary>
    public static AffineTransform3d Scale(double factor, Vector3d pivot = default) => Scale(new Vector3d(factor, factor, factor), pivot);

    /// <summary>Scales each coordinate by the corresponding factor about the supplied pivot.</summary>
    public static AffineTransform3d Scale(Vector3d factors, Vector3d pivot = default) =>
        AboutPivot(Matrix3x3d.Diagonal(factors.X, factors.Y, factors.Z), pivot);

    /// <summary>Reflects in the plane through the supplied point with the supplied nonzero normal.</summary>
    public static AffineTransform3d Mirror(Vector3d normal, Vector3d planePoint = default)
    {
        Vector3d n = normal.Normalized();
        return AboutPivot(new(
            1 - 2 * n.X * n.X, -2 * n.X * n.Y, -2 * n.X * n.Z,
            -2 * n.Y * n.X, 1 - 2 * n.Y * n.Y, -2 * n.Y * n.Z,
            -2 * n.Z * n.X, -2 * n.Z * n.Y, 1 - 2 * n.Z * n.Z), planePoint);
    }

    /// <summary>Creates an affine map whose supplied pivot in metres is a fixed point.</summary>
    public static AffineTransform3d AboutPivot(Matrix3x3d linear, Vector3d pivot) => new(linear, pivot - linear * pivot);

    /// <summary>Maps a point in metres through the linear transform and translation.</summary>
    public Vector3d TransformPoint(Vector3d point) => Linear * point + Translation;

    /// <summary>Maps a direction through the linear part. Translation is omitted.</summary>
    public Vector3d TransformDirection(Vector3d direction) => Linear * direction;

    /// <summary>Maps every control point of a curve, retaining its parameter domain, knots and weights.</summary>
    public SplineCurve3d TransformCurve(SplineCurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var controls = new Vector3d[curve.ControlPoints.Count];
        for (int i = 0; i < controls.Length; i++) { controls[i] = TransformPoint(curve.ControlPoints[i]); }
        return new(curve.Definition, controls);
    }
}
