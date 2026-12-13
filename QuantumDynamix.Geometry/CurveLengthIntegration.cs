using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Geometry;

// Each call lies in one sided knot span. Never sample across a jump.
internal static class CurveLengthIntegration
{
    internal static QuadratureResult Integrate(SplineCurve3d curve, double a, double b,
        Func<double, double> speed, QuadratureLimits limits, List<QuadratureLeaf>? leaves = null,
        Action? charge = null, CancellationToken token = default)
    {
        token.ThrowIfCancellationRequested();
        var d = curve.Definition;
        int first = d.FirstActive(a, EvaluationSide.Right);
        var points = curve.ControlPoints;
        double min = d.Weights[first], max = min;
        double polygon = 0;
        for (int i = first + 1; i <= first + d.Degree; i++)
        {
            min = System.Math.Min(min, d.Weights[i]);
            max = System.Math.Max(max, d.Weights[i]);
            polygon += (points[i] - points[i - 1]).Length;
        }
        if (polygon == 0) { return new(0, 0, 0, 1); }
        if (!double.IsFinite(polygon)) { throw new ArithmeticException("Control polygon length overflowed."); }
        if (d.Degree == 1)
        {
            double lo = d.Knots[first + 1], hi = d.Knots[first + 2];
            if (a == lo && b == hi) { return new(polygon, 0, 0, 1); }
            double left = d.Weights[first] / max, right = d.Weights[first + 1] / max;
            // Difference of two projective coordinates, factored to avoid subtracting near ones.
            double Denominator(double u) => (hi - u) / (hi - lo) * left + (u - lo) / (hi - lo) * right;
            double width = (b - a) / (hi - lo);
            double fraction = left >= right
                ? (width / Denominator(a) * left) * (right / Denominator(b))
                : (width / Denominator(b) * right) * (left / Denominator(a));
            double value = polygon * fraction;
            if (!(value > 0) || !double.IsFinite(value)) { throw new ArithmeticException("Unrepresentable linear station increment."); }
            CheckLength(value, 0, polygon, limits);
            return new(value, 0, 0, 1);
        }

        // A positive Bernstein denominator stays within its control range.
        // Limit variation to one binary exponent per panel, independently of the embedded error.
        // Test the authored span. A very short prefix of a resolved span still
        // has a usable speed, even when restricting its positions would round
        // every control to the same point.
        if (max / min > 2 || !ResolvesPanel(d.Knots[first + d.Degree], d.Knots[first + d.Degree + 1]))
        {
            var conditioned = Conditioned(curve, first, a, b, limits, leaves, charge, token);
            CheckLength(conditioned.Value, Inscribed(curve, first, a, b), polygon, limits);
            return conditioned;
        }
        var result = AdaptiveGaussKronrod.Integrate(speed, a, b, limits, leaves);
        CheckLength(result.Value, Inscribed(curve, first, a, b), polygon, limits);
        return result;
    }

    private static bool ResolvesPanel(double a, double b)
    {
        Span<double> nodes = stackalloc double[GaussKronrod.PanelSize];
        GaussKronrod.PanelNodes(a, b, nodes);
        return nodes[1] > a && nodes[2] < b;
    }

    private static double Inscribed(SplineCurve3d curve, int first, double a, double b)
    {
        int n = curve.Definition.Degree + 1;
        Span<double> row = n <= 128 ? stackalloc double[n] : new double[n];
        Vector3d previous = default;
        double length = 0;
        for (int k = 0; k <= 2; k++)
        {
            double u = k == 0 ? a : k == 1 ? a + (b - a) / 2 : b;
            int start = curve.Definition.EvaluateBasisInto(u, 0, u == b ? EvaluationSide.Left : EvaluationSide.Right, row);
            Vector3d point = default;
            for (int j = 0; j < n; j++)
            {
                point += (curve.ControlPoints[start + j] - curve.ControlPoints[first]) * row[j];
            }
            if (k != 0) { length += (point - previous).Length; }
            previous = point;
        }
        return length;
    }

    private static void CheckLength(double value, double lower, double upper, QuadratureLimits limits)
    {
        // The independent polygon check subtracts positions rounded at the local
        // control scale, even for a partial interval only a few ulps wide.
        double budget = limits.AbsoluteTolerance + limits.RelativeTolerance * value + 50 * 2.2204460492503131e-16 * upper;
        if (!double.IsFinite(lower) || !double.IsFinite(upper) || !double.IsFinite(value))
        { throw new ArithmeticException("Nonfinite length or polygon bound."); }
        if ((upper > 0 && value <= 0) || value + budget < lower || value - budget > upper)
        { throw new NumericalConvergenceException("Length is inconsistent with the inscribed or control polygon.", 0,
            System.Math.Max(lower - value, value - upper)); }
    }

    private static QuadratureResult Conditioned(SplineCurve3d curve, int first, double a, double b,
        QuadratureLimits limits, List<QuadratureLeaf>? leaves, Action? charge, CancellationToken token)
    {
        var d = curve.Definition;
        int p = d.Degree;
        var knots = new double[2 * p + 2];
        for (int j = 0; j < knots.Length; j++) { knots[j] = d.Knots[first + j]; }
        var net = new HomogeneousPoint[p + 1];
        int exponent = int.MinValue;
        for (int j = 0; j <= p; j++) { exponent = System.Math.Max(exponent, System.Math.ILogB(d.Weights[first + j])); }
        for (int j = 0; j <= p; j++)
        {
            double weight = System.Math.ScaleB(d.Weights[first + j], -exponent);
            net[j] = HomogeneousPoint.FromPoint(curve.ControlPoints[first + j] - curve.ControlPoints[first], weight);
        }
        var restricted = SplineEditing.Restrict(new SplineNet<HomogeneousPoint>(p, knots, net), a, b, Blend);
        var pending = new Stack<BezierSpan<HomogeneousPoint>>();
        pending.Push(new(a, b, restricted.Controls));
        var panels = new List<BezierSpan<HomogeneousPoint>>();
        while (pending.TryPop(out var span))
        {
            token.ThrowIfCancellationRequested();
            var controls = span.Controls;
            double min = controls[0].W, max = min;
            foreach (var point in controls)
            {
                min = System.Math.Min(min, point.W);
                max = System.Math.Max(max, point.W);
            }
            if (!(min > 0) || !double.IsFinite(max)) { throw new ArithmeticException("Lost positive homogeneous weights."); }
            if (max / min <= 2) { panels.Add(span); continue; }
            // Every final panel needs at least one embedded rule. Bound preprocessing too.
            if (panels.Count + pending.Count + 2 > limits.MaximumEvaluations / GaussKronrod.PanelSize)
            { throw new NumericalConvergenceException("Insufficient evaluations to resolve rational weight variation.", 0, double.PositiveInfinity); }
            var left = new HomogeneousPoint[p + 1];
            var right = new HomogeneousPoint[p + 1];
            left[0] = controls[0];
            right[p] = controls[p];
            for (int r = 1; r <= p; r++)
            {
                for (int j = 0; j <= p - r; j++)
                {
                    controls[j] = Blend(controls[j], controls[j + 1], new(0.5, 0, 1));
                }
                left[r] = controls[0];
                right[p - r] = controls[p - r];
            }
            // Global parameters can round together. Only optional inversion seeds use them.
            double middle = span.Minimum + (span.Maximum - span.Minimum) / 2;
            pending.Push(new(middle, span.Maximum, right));
            pending.Push(new(span.Minimum, middle, left));
        }

        double total = 0, error = 0;
        int used = 0, intervals = 0;
        var points = new Vector3d[p + 1];
        var weights = new double[p + 1];
        foreach (var panel in panels)
        {
            token.ThrowIfCancellationRequested();
            for (int j = 0; j <= p; j++)
            {
                points[j] = panel.Controls[j].ToPoint();
                weights[j] = panel.Controls[j].W;
            }
            var local = SplineCurve3d.Clamped(points, p, weights);
            double Speed(double u)
            {
                charge?.Invoke();
                return local.Evaluate(u, EvaluationSide.Right, 1).FirstDerivative.Length;
            }
            var share = limits with { AbsoluteTolerance = limits.AbsoluteTolerance / panels.Count,
                MaximumEvaluations = limits.MaximumEvaluations - used };
            if (share.MaximumEvaluations < GaussKronrod.PanelSize || !(share.AbsoluteTolerance > 0))
            { throw new NumericalConvergenceException("Rational span exhausted its quadrature budget.", used, error); }
            var part = AdaptiveGaussKronrod.Integrate(Speed, 0, 1, share);
            double polygon = 0;
            for (int j = 1; j <= p; j++) { polygon += (points[j] - points[j - 1]).Length; }
            CheckLength(part.Value, Inscribed(local, 0, 0, 1), polygon, share);
            leaves?.Add(new(panel.Minimum, panel.Maximum, part.Value));
            total += part.Value;
            error += part.EstimatedAbsoluteError;
            used += part.Evaluations;
            intervals += part.Subintervals;
        }
        if (!double.IsFinite(total) || !double.IsFinite(error)) { throw new ArithmeticException("Nonfinite rational integral."); }
        return new(total, error, used, intervals);
    }

    private static HomogeneousPoint Blend(HomogeneousPoint left, HomogeneousPoint right, KnotBlend blend)
    {
        if (blend.Parameter == blend.Start) { return left; }
        if (blend.Parameter == blend.End) { return right; }
        if (!(blend.Complement > 0 && blend.Fraction > 0))
        { throw new ArithmeticException("Unresolvable rational knot fraction."); }
        return left * blend.Complement + right * blend.Fraction;
    }
}
