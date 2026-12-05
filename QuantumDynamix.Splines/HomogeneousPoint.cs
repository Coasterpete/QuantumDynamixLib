using System;
using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines;

internal readonly record struct HomogeneousPoint(double X, double Y, double Z, double W)
{
    private const double UnitRoundoff = 1.1102230246251565e-16;

    internal static HomogeneousPoint FromPoint(Vector3d point, double weight)
    {
        if (!(weight > 0) || !double.IsFinite(weight))
        { throw new ArithmeticException("The homogeneous weight is outside the finite positive range."); }
        HomogeneousPoint result = new(point.X * weight, point.Y * weight, point.Z * weight, weight);
        CheckComponent(point.X, result.X);
        CheckComponent(point.Y, result.Y);
        CheckComponent(point.Z, result.Z);
        return result;

        void CheckComponent(double value, double weighted)
        {
            double recovered = weighted / weight;
            if (!double.IsFinite(recovered) || System.Math.Abs(value - recovered) > 8 * UnitRoundoff * System.Math.Abs(value))
            { throw new ArithmeticException("The weighted coordinate loses representable precision."); }
        }
    }

    internal Vector3d ToPoint()
    {
        if (!(W > 0) || !double.IsFinite(W) || !double.IsFinite(X / W) || !double.IsFinite(Y / W) || !double.IsFinite(Z / W))
        { throw new ArithmeticException("The edited homogeneous control is not representable with a finite positive weight."); }
        return new(X / W, Y / W, Z / W);
    }

    internal static HomogeneousPoint Blend(HomogeneousPoint left, HomogeneousPoint right, KnotBlend blend)
    {
        if (blend.Parameter == blend.Start) { return left; }
        if (blend.Parameter == blend.End) { return right; }
        double alpha = blend.Fraction;
        double complement = blend.Complement;
        if (!double.IsFinite(alpha) || !double.IsFinite(complement) || alpha == 0 || complement == 0)
        { throw new ArithmeticException("The homogeneous blend fraction exceeds binary64 resolution."); }
        return new(Mix(left.X, right.X), Mix(left.Y, right.Y), Mix(left.Z, right.Z), Mix(left.W, right.W));

        double Mix(double a, double b) => alpha <= complement
            ? From(a, b, alpha, complement)
            : From(b, a, complement, alpha);

        static double From(double origin, double other, double fraction, double remainder)
        {
            double delta = other - origin;
            return double.IsFinite(delta) ? System.Math.FusedMultiplyAdd(fraction, delta, origin)
                : remainder * origin + fraction * other;
        }
    }

    internal static HomogeneousPoint Solve(HomogeneousPoint target, HomogeneousPoint known, double factor, double pivot)
    {
        if (!(pivot > 0)) { throw new ArithmeticException("The knot-removal equation has a zero pivot."); }
        return new(Recover(target.X, known.X), Recover(target.Y, known.Y), Recover(target.Z, known.Z),
            Recover(target.W, known.W));

        double Recover(double value, double other) => System.Math.FusedMultiplyAdd(-factor, other, value) / pivot;
    }

    public static HomogeneousPoint operator +(HomogeneousPoint a, HomogeneousPoint b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);

    public static HomogeneousPoint operator *(HomogeneousPoint value, double scale) =>
        new(value.X * scale, value.Y * scale, value.Z * scale, value.W * scale);

    internal static void CheckReconstruction(HomogeneousPoint[] expected, HomogeneousPoint[] actual, int degree)
    {
        double x = expected.Max(h => System.Math.Abs(h.X));
        double y = expected.Max(h => System.Math.Abs(h.Y));
        double z = expected.Max(h => System.Math.Abs(h.Z));
        double tolerance = 32 * UnitRoundoff * (degree + 1);
        for (int i = 0; i < expected.Length; i++)
        {
            HomogeneousPoint a = expected[i];
            HomogeneousPoint b = actual[i];
            if (Different(a.X, b.X, x) || Different(a.Y, b.Y, y) || Different(a.Z, b.Z, z)
                || Different(a.W, b.W, System.Math.Abs(a.W)))
            { throw new ArithmeticException("The homogeneous degree-elevation reassembly failed its reinsertion check."); }
        }

        bool Different(double a, double b, double scale) => !double.IsFinite(b)
            || (a != b && (scale == 0 || System.Math.Abs(a - b) / scale > tolerance));
    }
}
