namespace QuantumDynamix.Mathematics;

internal readonly record struct Interval(double Low, double High)
{
    internal static Interval Half => Point(0.5);
    internal static Interval One => Point(1);
    internal static Interval Two => Point(2);
    internal static Interval Point(double value) => new(value, value);
    internal Interval Unit() => new(System.Math.Clamp(Low, 0, 1), System.Math.Clamp(High, 0, 1));
    internal double AbsoluteMaximum => System.Math.Max(System.Math.Abs(Low), System.Math.Abs(High));
    internal bool IsFinite => double.IsFinite(Low) && double.IsFinite(High) && Low <= High;

    internal Interval DividePositive(Interval denominator)
    {
        if (!(denominator.Low > 0) || !denominator.IsFinite)
        { throw new ArithmeticException("The denominator could not be bounded away from zero."); }
        if (this == Point(0) || denominator == One) { return this; }
        return this / denominator;
    }

    internal Interval SquareRoot()
    {
        if (Low < 0 || !IsFinite) { throw new ArithmeticException("Unresolved square root."); }
        return new(Low == 0 ? 0 : System.Math.BitDecrement(System.Math.Sqrt(Low)),
            High == 0 ? 0 : System.Math.BitIncrement(System.Math.Sqrt(High)));
    }

    internal static (Interval Sin, Interval Cos) SinCosTurns(Interval turns)
    {
        if (!turns.IsFinite || turns.AbsoluteMaximum > 4)
        { throw new ArithmeticException("Angle is outside the bounded turn range."); }

        (Interval firstSin, Interval firstCos) = At(turns.Low);
        (Interval lastSin, Interval lastCos) = At(turns.High);
        double minSin = System.Math.Min(firstSin.Low, lastSin.Low);
        double maxSin = System.Math.Max(firstSin.High, lastSin.High);
        double minCos = System.Math.Min(firstCos.Low, lastCos.Low);
        double maxCos = System.Math.Max(firstCos.High, lastCos.High);
        for (int quarter = (int)System.Math.Ceiling(4 * turns.Low); quarter <= 4 * turns.High; quarter++)
        {
            switch (quarter & 3)
            {
                case 0: maxCos = 1; break;
                case 1: maxSin = 1; break;
                case 2: minCos = -1; break;
                case 3: minSin = -1; break;
            }
        }
        return (new(System.Math.Max(-1, minSin), System.Math.Min(1, maxSin)),
            new(System.Math.Max(-1, minCos), System.Math.Min(1, maxCos)));

        static (Interval, Interval) At(double t)
        {
            int quarter = (int)System.Math.Round(4 * t);
            Interval sin = Point(0);
            Interval cos = One;
            if (t != quarter * 0.25)
            {
                // Octant reduction is exact for nonzero nearest quarters by Sterbenz's lemma.
                double delta = t - quarter * 0.25;
                Interval angle = Point(System.Math.Abs(delta)) *
                    new Interval(2 * System.Math.PI, System.Math.BitIncrement(2 * System.Math.PI));
                sin = SineFirstOctant(angle);
                if (delta < 0) { sin = Negate(sin); }
                // In the first octant cosine is positive. Use cos² = 1 - sin².
                Interval magnitude = delta >= 0 ? sin : Negate(sin);
                cos = (One - magnitude * magnitude).SquareRoot();
            }
            return (quarter & 3) switch
            {
                0 => (sin, cos),
                1 => (cos, Negate(sin)),
                2 => (Negate(sin), Negate(cos)),
                _ => (Negate(cos), sin)
            };
        }

        static Interval Negate(Interval x) => new(-x.High, -x.Low);
    }

    public static Interval operator +(Interval a, Interval b)
    {
        if (a == Point(0)) { return b; }
        if (b == Point(0)) { return a; }
        return Outward(a.Low + b.Low, a.High + b.High);
    }

    public static Interval operator -(Interval a, Interval b) => a + new Interval(-b.High, -b.Low);

    public static Interval operator *(Interval a, Interval b)
    {
        if (a == Point(0) || b == Point(0)) { return Point(0); }
        if (a == One) { return b; }
        if (b == One) { return a; }
        return Hull(a.Low * b.Low, a.Low * b.High, a.High * b.Low, a.High * b.High);
    }

    public static Interval operator /(Interval numerator, Interval positiveDenominator) =>
        Hull(numerator.Low / positiveDenominator.Low, numerator.Low / positiveDenominator.High,
            numerator.High / positiveDenominator.Low, numerator.High / positiveDenominator.High);

    // Input is within [0, pi/4]. Consecutive Taylor sums enclose the alternating series.
    internal static Interval SineFirstOctant(Interval angle)
    {
        Interval squared = angle * angle;
        Interval term = angle;
        Interval sum = angle;
        // On [0, pi/4], consecutive partial sums enclose sine by the alternating-series remainder.
        for (int index = 1; index <= 8; index++)
        {
            term = term * squared / Interval.Point(2 * index * (2 * index + 1));
            sum = index % 2 == 0 ? sum + term : sum - term;
        }
        Interval nextTerm = term * squared / Interval.Point(18 * 19);
        return new Interval(System.Math.Max(0, (sum - nextTerm).Low), sum.High);
    }

    private static Interval Hull(double a, double b, double c, double d) =>
        Outward(System.Math.Min(System.Math.Min(a, b), System.Math.Min(c, d)), System.Math.Max(System.Math.Max(a, b), System.Math.Max(c, d)));

    private static Interval Outward(double lower, double upper) => new(System.Math.BitDecrement(lower), System.Math.BitIncrement(upper));
}
