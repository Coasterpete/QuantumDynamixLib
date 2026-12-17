using System;
using System.Runtime.Intrinsics;

namespace QuantumDynamix.Math;

/// <summary>A finite quaternion in scalar-first (W,X,Y,Z) order using Hamilton multiplication.</summary>
/// <remarks>General algebra permits non-unit values. Rotation operations normalize a nonzero quaternion.</remarks>
public readonly record struct Quaterniond
{
    /// <summary>Scalar part of the quaternion.</summary>
    public double W { get; }
    /// <summary>First Cartesian component.</summary>
    public double X { get; }
    /// <summary>Second Cartesian component.</summary>
    public double Y { get; }
    /// <summary>Third Cartesian component.</summary>
    public double Z { get; }

    /// <summary>Stores scalar and vector components in W, X, Y, Z order.</summary>
    public Quaterniond(double w, double x, double y, double z)
    {
        if (!double.IsFinite(w) || !double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z))
        {
            throw new ArgumentOutOfRangeException(nameof(w), "Quaternion components must all be finite.");
        }

        W = w;
        X = x;
        Y = y;
        Z = z;
    }

    /// <summary>Unit quaternion representing zero rotation.</summary>
    public static Quaterniond Identity => new(1, 0, 0, 0);

    /// <summary>Reverses the vector part. For unit quaternions this reverses the rotation.</summary>
    public Quaterniond Conjugated() => new(W, -X, -Y, -Z);

    /// <summary>Scales to unit norm. A zero input has no unit direction.</summary>
    public Quaterniond Normalized()
    {
        double scale = System.Math.Max(System.Math.Max(System.Math.Abs(W), System.Math.Abs(X)),
            System.Math.Max(System.Math.Abs(Y), System.Math.Abs(Z)));
        if (scale == 0)
        {
            throw new InvalidOperationException("The zero quaternion does not represent an orientation.");
        }

        // Independent lanes only. Preserve scalar reduction order and both
        // divisions (including subnormal scales) without reciprocal estimates.
        if (Vector256.IsHardwareAccelerated)
        {
            var v = Vector256.Create(W, X, Y, Z) / scale;
            var squares = v * v;
            var unit = v / System.Math.Sqrt(squares[0] + squares[1] + squares[2] + squares[3]);
            return new(unit[0], unit[1], unit[2], unit[3]);
        }

        Quaterniond scaled = this / scale;
        double norm = System.Math.Sqrt(scaled.W * scaled.W + scaled.X * scaled.X
            + scaled.Y * scaled.Y + scaled.Z * scaled.Z);
        return scaled / norm;
    }

    /// <summary>Creates an active right-handed rotation; angle is in radians.</summary>
    public static Quaterniond FromAxisAngle(Vector3d axis, double angle)
    {
        if (!double.IsFinite(angle))
        {
            throw new ArgumentOutOfRangeException(nameof(angle));
        }

        Vector3d unitAxis = axis.Normalized();
        double halfAngle = angle / 2;
        double sine = System.Math.Sin(halfAngle);
        return new Quaterniond(System.Math.Cos(halfAngle),
            unitAxis.X * sine, unitAxis.Y * sine, unitAxis.Z * sine).Normalized();
    }

    /// <summary>Applies the quaternion rotation to a direction.</summary>
    public Vector3d Rotate(Vector3d vector) => ToRotationMatrix() * vector;

    /// <summary>Returns the equivalent rotation acting on column vectors.</summary>
    public Matrix3x3d ToRotationMatrix()
    {
        Quaterniond q = Normalized();
        return new(
            1 - 2 * (q.Y * q.Y + q.Z * q.Z), 2 * (q.X * q.Y - q.W * q.Z), 2 * (q.X * q.Z + q.W * q.Y),
            2 * (q.X * q.Y + q.W * q.Z), 1 - 2 * (q.X * q.X + q.Z * q.Z), 2 * (q.Y * q.Z - q.W * q.X),
            2 * (q.X * q.Z - q.W * q.Y), 2 * (q.Y * q.Z + q.W * q.X), 1 - 2 * (q.X * q.X + q.Y * q.Y));
    }

    /// <summary>Forms the Hamilton product in operand order.</summary>
    public static Quaterniond operator *(Quaterniond left, Quaterniond right) => new(
        left.W * right.W - left.X * right.X - left.Y * right.Y - left.Z * right.Z,
        left.W * right.X + left.X * right.W + left.Y * right.Z - left.Z * right.Y,
        left.W * right.Y - left.X * right.Z + left.Y * right.W + left.Z * right.X,
        left.W * right.Z + left.X * right.Y - left.Y * right.X + left.Z * right.W);

    /// <summary>Adds corresponding components.</summary>
    public static Quaterniond operator +(Quaterniond left, Quaterniond right) => new(
        left.W + right.W, left.X + right.X, left.Y + right.Y, left.Z + right.Z);

    /// <summary>Scales each component by the supplied factor.</summary>
    public static Quaterniond operator *(Quaterniond value, double scalar)
    {
        if (!double.IsFinite(scalar))
        {
            throw new ArgumentOutOfRangeException(nameof(scalar));
        }

        return new(value.W * scalar, value.X * scalar, value.Y * scalar, value.Z * scalar);
    }

    /// <summary>Scales each component by the supplied factor.</summary>
    public static Quaterniond operator *(double scalar, Quaterniond value) => value * scalar;

    /// <summary>Divides each component by the scalar.</summary>
    public static Quaterniond operator /(Quaterniond value, double scalar)
    {
        if (!double.IsFinite(scalar))
        {
            throw new ArgumentOutOfRangeException(nameof(scalar));
        }

        if (scalar == 0)
        {
            throw new DivideByZeroException();
        }

        return new(value.W / scalar, value.X / scalar, value.Y / scalar, value.Z / scalar);
    }
}
