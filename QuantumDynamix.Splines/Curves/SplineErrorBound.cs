using System;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines.Curves;

internal sealed class SplineErrorBound(EditWork work)
{
    private double upperBound;
    private double? observed;
    private double? witness;
    private EvaluationSide witnessSide;
    private double? intervalUpperBound;

    internal void Verify(CurveSource original, CurveSource candidate)
    {
        double[] breaks = original.Definition.Breakpoints.Concat(candidate.Definition.Breakpoints).Distinct().Order().ToArray();
        var origin = original.Points[0];
        var source = SplineEditing.Extract(Enclose(original), BoxPoint.Blend, breaks, work.Charge);
        var edited = SplineEditing.Extract(Enclose(candidate), BoxPoint.Blend, breaks, work.Charge);
        int p = original.Definition.Degree;
        int q = candidate.Definition.Degree;
        work.Charge((p + q + 1L) * (p + q + 2L) / 2 + (p + 1L) * (q + 1));
        Interval[] first = BinomialRow(p);
        Interval[] second = BinomialRow(q);
        Interval[] combined = BinomialRow(p + q);
        var coefficients = new Interval[p + 1, q + 1];
        for (int i = 0; i <= p; i++)
        {
            for (int j = 0; j <= q; j++)
            {
                Interval factor = (first[i] * second[j]).DividePositive(combined[i + j]);
                if (!factor.IsFinite)
                { throw new ArithmeticException("Bernstein product coefficients exceed the enclosure range."); }
                coefficients[i, j] = factor.Unit();
            }
        }
        for (int i = 0; i < source.Length; i++)
        {
            double minimum = source[i].Minimum;
            double maximum = source[i].Maximum;
            work.Interval = (minimum, maximum);
            intervalUpperBound = null;
            Observe(source[i].Controls[0], edited[i].Controls[0], minimum, EvaluationSide.Right);
            Observe(source[i].Controls[^1], edited[i].Controls[^1], maximum, EvaluationSide.Left);
            Visit(source[i].Controls, edited[i].Controls, coefficients, minimum, maximum, 0, 1, 0);
        }

        SplineNet<BoxPoint> Enclose(CurveSource curve)
        {
            work.Charge(curve.Points.Length);
            var controls = new BoxPoint[curve.Points.Length];
            double weightScale = curve.Definition.Weights.Max();
            for (int i = 0; i < controls.Length; i++)
            {
                double rawWeight = curve.Definition.Weights[i];
                Interval w = rawWeight == weightScale ? Interval.One
                    : Interval.Point(rawWeight).DividePositive(Interval.Point(weightScale));
                var point = curve.Points[i];
                controls[i] = new((Interval.Point(point.X) - Interval.Point(origin.X)) * w,
                    (Interval.Point(point.Y) - Interval.Point(origin.Y)) * w,
                    (Interval.Point(point.Z) - Interval.Point(origin.Z)) * w, w);
            }
            return new(curve.Definition.Degree, curve.Definition.Knots.ToArray(), controls);
        }
    }

    internal SplineEditDiagnostics Diagnostics(SplineEditStatus status, string message) =>
        new(status, status == SplineEditStatus.Accepted ? upperBound : null, observed, witness,
            status is SplineEditStatus.Accepted or SplineEditStatus.ToleranceExceeded ? null : work.Interval,
            work.Used, message, witnessSide,
            status is SplineEditStatus.Accepted or SplineEditStatus.ToleranceExceeded ? null : intervalUpperBound);

    private void Visit(BoxPoint[] a, BoxPoint[] b, Interval[,] coefficients,
        double minimum, double maximum, double from, double to, int depth)
    {
        // Dyadic coordinates are exact. Map the diagnostic interval outward to the original parameter span.
        Interval domain = Interval.Point(maximum) - Interval.Point(minimum);
        work.Interval = (System.Math.Max(minimum, (Interval.Point(minimum) + Interval.Point(from) * domain).Low),
            System.Math.Min(maximum, (Interval.Point(minimum) + Interval.Point(to) * domain).High));
        intervalUpperBound = null;
        work.Charge((long)a.Length * b.Length + a.Length + b.Length);
        double bound = Bound(a, b, coefficients);
        intervalUpperBound = double.IsFinite(bound) ? bound : null;
        if (bound <= work.Settings.AbsoluteTolerance)
        {
            upperBound = System.Math.Max(upperBound, bound);
            if (depth == 0)
            {
                work.Charge(SubdivisionCost(a, b));
                var (_, left) = Bisect(a);
                var (_, right) = Bisect(b);
                Observe(left[0], right[0], Parameter((from + to) * 0.5), EvaluationSide.Automatic);
            }
            return;
        }
        if (depth == work.Settings.MaximumSubdivisionDepth)
        { throw new EditVerificationException(SplineEditStatus.ToleranceUnresolved, "The bound remains above tolerance at maximum depth."); }

        work.Charge(SubdivisionCost(a, b));
        var (aLeft, aRight) = Bisect(a);
        var (bLeft, bRight) = Bisect(b);
        double middle = (from + to) * 0.5;
        Observe(aLeft[^1], bLeft[^1], Parameter(middle), EvaluationSide.Automatic);
        Visit(aLeft, bLeft, coefficients, minimum, maximum, from, middle, depth + 1);
        Visit(aRight, bRight, coefficients, minimum, maximum, middle, to, depth + 1);

        double Parameter(double normalized) => System.Math.FusedMultiplyAdd(normalized, maximum - minimum, minimum);
    }

    private static long SubdivisionCost(BoxPoint[] a, BoxPoint[] b) =>
        ((long)a.Length * (a.Length + 1) + (long)b.Length * (b.Length + 1)) / 2;

    private static double Bound(BoxPoint[] a, BoxPoint[] b, Interval[,] coefficients)
    {
        // A/W - B/V = (A V - B W) / (W V). The product's coefficients are Bernstein convolutions.
        double lowerW = a.Min(point => point.W.Low);
        double lowerV = b.Min(point => point.W.Low);
        Interval denominator = Interval.Point(lowerW) * Interval.Point(lowerV);
        if (!(lowerW > 0) || !(lowerV > 0) || !(denominator.Low > 0) || !denominator.IsFinite)
        { throw new ArithmeticException("The weight product could not be bounded away from zero."); }

        var numerator = new BoxVector[a.Length + b.Length - 1];
        for (int i = 0; i < a.Length; i++)
        {
            for (int j = 0; j < b.Length; j++)
            {
                numerator[i + j] += (a[i].Position * b[j].W - b[j].Position * a[i].W) * coefficients[i, j];
            }
        }
        double maximum = 0;
        foreach (BoxVector point in numerator)
        {
            double high = point.Length().High;
            if (!double.IsFinite(high)) { throw new ArithmeticException("The Bernstein error numerator exceeds finite range."); }
            maximum = System.Math.Max(maximum, high);
        }
        return Interval.Point(maximum).DividePositive(Interval.Point(denominator.Low)).High;
    }

    private void Observe(BoxPoint a, BoxPoint b, double parameter, EvaluationSide side)
    {
        BoxVector residual = a.Position.Divide(a.W) - b.Position.Divide(b.W);
        Interval distance = residual.Length();
        if (!distance.IsFinite) { throw new ArithmeticException("The witnessed deviation exceeds finite range."); }
        double sample = distance.Low + (distance.High - distance.Low) * 0.5;
        if (!observed.HasValue || sample > observed)
        {
            observed = sample;
            witness = parameter;
            witnessSide = side;
        }
        if (distance.Low > work.Settings.AbsoluteTolerance)
        { throw new EditVerificationException(SplineEditStatus.ToleranceExceeded, "A sided pointwise deviation exceeds tolerance."); }
    }

    private static Interval[] BinomialRow(int degree)
    {
        var row = new Interval[degree + 1];
        row[0] = Interval.One;
        for (int n = 1; n <= degree; n++)
        {
            row[n] = Interval.One;
            for (int i = n - 1; i >= 1; i--) { row[i] += row[i - 1]; }
        }
        if (row.Any(item => !item.IsFinite)) { throw new ArithmeticException("Bernstein degrees exceed the enclosure range."); }
        return row;
    }

    private static (BoxPoint[] Left, BoxPoint[] Right) Bisect(BoxPoint[] source)
    {
        var workCopy = (BoxPoint[])source.Clone();
        var left = new BoxPoint[source.Length];
        var right = new BoxPoint[source.Length];
        left[0] = source[0];
        right[^1] = source[^1];
        for (int step = 1; step < source.Length; step++)
        {
            for (int i = 0; i < source.Length - step; i++)
            { workCopy[i] = BoxPoint.Mix(workCopy[i], workCopy[i + 1], Interval.Half); }
            left[step] = workCopy[0];
            right[^(step + 1)] = workCopy[source.Length - step - 1];
        }
        return (left, right);
    }

    private readonly record struct BoxPoint(Interval X, Interval Y, Interval Z, Interval W)
    {
        internal BoxVector Position => new(X, Y, Z);

        internal static BoxPoint Blend(BoxPoint a, BoxPoint b, KnotBlend edit) => Mix(a, b, edit.Enclosure);

        internal static BoxPoint Mix(BoxPoint a, BoxPoint b, Interval fraction)
        {
            if (fraction == Interval.Point(0)) { return a; }
            if (fraction == Interval.One) { return b; }
            Interval complement = (Interval.One - fraction).Unit();
            BoxVector point = a.Position * complement + b.Position * fraction;
            return new(point.X, point.Y, point.Z, a.W * complement + b.W * fraction);
        }
    }

    private readonly record struct BoxVector(Interval X, Interval Y, Interval Z)
    {
        public static BoxVector operator +(BoxVector a, BoxVector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static BoxVector operator -(BoxVector a, BoxVector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static BoxVector operator *(BoxVector a, Interval scale) => new(a.X * scale, a.Y * scale, a.Z * scale);
        internal BoxVector Divide(Interval value) => new(X.DividePositive(value), Y.DividePositive(value), Z.DividePositive(value));

        internal Interval Length()
        {
            double scale = System.Math.Max(X.AbsoluteMaximum, System.Math.Max(Y.AbsoluteMaximum, Z.AbsoluteMaximum));
            if (scale == 0) { return Interval.Point(0); }
            if (!double.IsFinite(scale)) { throw new ArithmeticException("An interval component exceeds finite range."); }
            Interval s = Interval.Point(scale);
            Interval normSquared = SquareMagnitude(X, s) + SquareMagnitude(Y, s) + SquareMagnitude(Z, s);
            return new Interval(System.Math.Max(0, normSquared.Low), normSquared.High).SquareRoot() * s;
        }

        private static Interval SquareMagnitude(Interval value, Interval scale)
        {
            double minimum = value.Low > 0 ? value.Low : value.High < 0 ? -value.High : 0;
            Interval normalized = new Interval(minimum, value.AbsoluteMaximum).DividePositive(scale);
            normalized = new(System.Math.Max(0, normalized.Low), normalized.High);
            return normalized * normalized;
        }
    }
}
