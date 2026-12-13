using System;

namespace QuantumDynamix.Math;

/// <summary>A finite, double-precision vector in a right-handed coordinate system.</summary>
public readonly record struct Vector3d
{
    /// <summary>First Cartesian component.</summary>
    public double X { get; }
    /// <summary>Second Cartesian component.</summary>
    public double Y { get; }
    /// <summary>Third Cartesian component.</summary>
    public double Z { get; }

    /// <summary>Constructs a Cartesian vector from finite binary64 components.</summary>
    public Vector3d(double x, double y, double z)
    {
        if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z))
        {
            throw new ArgumentOutOfRangeException(nameof(x), "Vector components must all be finite.");
        }

        X = x;
        Y = y;
        Z = z;
    }

    /// <summary>The vector with all components zero.</summary>
    public static Vector3d Zero => default;
    /// <summary>Unit vector along positive X.</summary>
    public static Vector3d UnitX => new(1, 0, 0);
    /// <summary>Unit vector along positive Y.</summary>
    public static Vector3d UnitY => new(0, 1, 0);
    /// <summary>Unit vector along positive Z.</summary>
    public static Vector3d UnitZ => new(0, 0, 1);

    /// <summary>Euclidean norm in the component units.</summary>
    public double Length
    {
        get
        {
            double scale = MaxAbsComponent;
            if (scale == 0)
            {
                return 0;
            }

            Vector3d scaled = this / scale;
            double length = scale * System.Math.Sqrt(Dot(scaled, scaled));
            if (!double.IsFinite(length))
            {
                throw new ArithmeticException("Vector length exceeds the finite double range.");
            }

            return length;
        }
    }

    /// <summary>Normalizes using scaling to avoid squaring extremely large or small components.</summary>
    public Vector3d Normalized()
    {
        double scale = MaxAbsComponent;
        if (scale == 0)
        {
            throw new InvalidOperationException("The zero vector has no direction.");
        }

        Vector3d scaled = this / scale;
        return scaled / System.Math.Sqrt(Dot(scaled, scaled));
    }

    /// <summary>Returns the scalar product in the product of the input units.</summary>
    public static double Dot(Vector3d left, Vector3d right)
    {
        double result = left.X * right.X + left.Y * right.Y + left.Z * right.Z;
        if (!double.IsFinite(result))
        {
            throw new ArithmeticException("Dot product exceeds the finite double range.");
        }

        return result;
    }

    /// <summary>Returns the right-handed vector product.</summary>
    public static Vector3d Cross(Vector3d left, Vector3d right) => new(
        left.Y * right.Z - left.Z * right.Y,
        left.Z * right.X - left.X * right.Z,
        left.X * right.Y - left.Y * right.X);

    /// <summary>Adds corresponding components.</summary>
    public static Vector3d operator +(Vector3d left, Vector3d right) =>
        new(left.X + right.X, left.Y + right.Y, left.Z + right.Z);

    /// <summary>Subtracts corresponding components.</summary>
    public static Vector3d operator -(Vector3d left, Vector3d right) =>
        new(left.X - right.X, left.Y - right.Y, left.Z - right.Z);

    /// <summary>Negates every component.</summary>
    public static Vector3d operator -(Vector3d value) => new(-value.X, -value.Y, -value.Z);

    /// <summary>Scales each component by the supplied factor.</summary>
    public static Vector3d operator *(Vector3d value, double scalar)
    {
        RequireFiniteScalar(scalar);
        return new(value.X * scalar, value.Y * scalar, value.Z * scalar);
    }

    /// <summary>Scales each component by the supplied factor.</summary>
    public static Vector3d operator *(double scalar, Vector3d value) => value * scalar;

    /// <summary>Divides each component by the scalar.</summary>
    public static Vector3d operator /(Vector3d value, double scalar)
    {
        RequireFiniteScalar(scalar);
        if (scalar == 0)
        {
            throw new DivideByZeroException();
        }

        return new(value.X / scalar, value.Y / scalar, value.Z / scalar);
    }

    internal double MaxAbsComponent => System.Math.Max(System.Math.Abs(X),
        System.Math.Max(System.Math.Abs(Y), System.Math.Abs(Z)));

    private static void RequireFiniteScalar(double scalar)
    {
        if (!double.IsFinite(scalar))
        {
            throw new ArgumentOutOfRangeException(nameof(scalar), "Scalar must be finite.");
        }
    }
}
