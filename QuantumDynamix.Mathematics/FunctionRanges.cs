namespace QuantumDynamix.Mathematics;

internal static class FunctionRanges
{
    internal static Interval? TryGet(IKernelFunction function, Interval x)
    {
        if (!x.IsFinite || x.Low < function.Minimum || x.High > function.Maximum) { return null; }
        Interval? result = function switch
        {
            KernelConstant constant => Interval.Point(constant.Value),
            KernelStep step => x.High < step.At ? Interval.Point(step.Before)
                : x.Low > step.At ? Interval.Point(step.After) : Hull(Interval.Point(step.Before), Interval.Point(step.After)),
            KernelEasing easing => Easing(easing, x),
            KernelEnvelope envelope => Envelope(envelope, x),
            KernelSegment segment => Segment(segment, x),
            KernelPolynomial polynomial => Polynomial(polynomial, x - Interval.Point(polynomial.Minimum)),
            KernelHermite hermite => Hermite(hermite, x),
            KernelAffineFunction affine => Affine(affine, x),
            KernelTimeline timeline => Timeline(timeline, x),
            KernelComposition composition => Composition(composition, x),
            _ => null
        };
        return result is { IsFinite: true } ? result : null;
    }

    private static Interval? Easing(KernelEasing easing, Interval x) => easing.Kind switch
    {
        KernelEasingKind.Linear or KernelEasingKind.Quadratic or KernelEasingKind.Cubic
            or KernelEasingKind.Quartic or KernelEasingKind.Quintic or KernelEasingKind.Sine
            or KernelEasingKind.Cosine or KernelEasingKind.Plateau =>
            new(LegacyFunctionRanges.EasingAt(easing, x.Low).Low, LegacyFunctionRanges.EasingAt(easing, x.High).High),
        KernelEasingKind.Custom => null,
        _ => Extended(easing.Extended!, x)
    };

    private static Interval Envelope(KernelEnvelope envelope, Interval x)
    {
        Interval left = LegacyFunctionRanges.EnvelopeAt(envelope, x.Low);
        Interval right = LegacyFunctionRanges.EnvelopeAt(envelope, x.High);
        double upper = x.Low <= envelope.FallStart && x.High >= envelope.RiseEnd ? 1 : Math.Max(left.High, right.High);
        return new(Math.Min(left.Low, right.Low), upper);
    }

    private static Interval? Segment(KernelSegment segment, Interval x)
    {
        if (segment.Scale == 0) { return Interval.Point(segment.Offset); }
        Interval width = Interval.Point(segment.Maximum) - Interval.Point(segment.Minimum);
        Interval argument = LegacyFunctionRanges.Normalize(x, segment.Minimum, width);
        // Evaluation restores rounded breakpoint coordinates to the original source coordinate.
        foreach (double point in segment.Breakpoints)
        {
            if (point >= x.Low && point <= x.High && segment.TryRestoreBreakpoint(point, out double source))
            { argument = Hull(argument, Interval.Point(source)); }
        }
        return Output(TryGet(segment.Function, argument), segment.Scale, segment.Offset);
    }

    private static Interval? Affine(KernelAffineFunction affine, Interval x)
    {
        if (affine.Scale == 0) { return Interval.Point(affine.Offset); }
        IKernelFunction source = affine.Source;
        Interval width = Interval.Point(affine.Maximum) - Interval.Point(affine.Minimum);
        Interval fraction = LegacyFunctionRanges.Normalize(x, affine.Minimum, width);
        Interval sourceWidth = Interval.Point(source.Maximum) - Interval.Point(source.Minimum);
        Interval argument = affine.Reversed ? Interval.Point(source.Maximum) - fraction * sourceWidth
            : Interval.Point(source.Minimum) + fraction * sourceWidth;
        foreach (double point in affine.Breakpoints)
        {
            if (point >= x.Low && point <= x.High) { argument = Hull(argument, Interval.Point(affine.Map(point))); }
        }
        return Output(TryGet(source, Intersect(argument, new(source.Minimum, source.Maximum))), affine.Scale, affine.Offset);
    }

    private static Interval? Output(Interval? input, double scale, double offset) => input is Interval range
        ? Interval.Point(offset) + Interval.Point(scale) * range : null;

    private static Interval? Timeline(KernelTimeline timeline, Interval x)
    {
        Interval? range = null;
        foreach (IKernelFunction segment in timeline.Segments)
        {
            Interval part = Intersect(x, new(segment.Minimum, segment.Maximum));
            if (part.Low > part.High) { continue; }
            if (TryGet(segment, part) is not Interval bound) { return null; }
            range = range is Interval previous ? Hull(previous, bound) : bound;
        }
        if (range is not Interval result) { return null; }
        if (x.Low == timeline.Minimum || x.High == timeline.Maximum)
        {
            if (timeline.Boundary == KernelBoundary.Zero) { return Hull(result, Interval.Point(0)); }
            if (timeline.Boundary == KernelBoundary.Repeat)
            {
                Interval? first = TryGet(timeline.Segments[0], Interval.Point(timeline.Minimum));
                Interval? last = TryGet(timeline.Segments[^1], Interval.Point(timeline.Maximum));
                return first is Interval a && last is Interval b ? Hull(Hull(result, a), b) : null;
            }
        }
        return result;
    }

    private static Interval? Composition(KernelComposition function, Interval x)
    {
        if (TryGet(function.Inner, x) is not Interval inner) { return null; }
        foreach (var contact in function.Contacts)
        {
            if (contact.Coordinate >= x.Low && contact.Coordinate <= x.High)
            { inner = Hull(inner, Interval.Point(contact.OuterBreakpoint)); }
        }
        return TryGet(function.Outer, inner);
    }

    private static Interval Polynomial(KernelPolynomial polynomial, Interval x)
    {
        ReadOnlySpan<double> coefficients = polynomial.Coefficients;
        Interval value = Interval.Point(coefficients[^1]);
        for (int i = coefficients.Length - 2; i >= 0; i--) { value = Interval.Point(coefficients[i]) + x * value; }
        return value;
    }

    private static Interval Hermite(KernelHermite function, Interval x)
    {
        Interval width = Interval.Point(function.Maximum) - Interval.Point(function.Minimum);
        Interval result = new(double.PositiveInfinity, double.NegativeInfinity);
        if (x.Low <= function.Middle)
        {
            Interval left = new(x.Low, Math.Min(x.High, function.Middle));
            result = Polynomial(function.FromStart, LegacyFunctionRanges.Normalize(left, function.Minimum, width));
        }
        if (x.High >= function.Middle)
        {
            Interval reflected = new(-x.High, -Math.Max(x.Low, function.Middle));
            Interval right = Polynomial(function.FromEnd, LegacyFunctionRanges.Normalize(reflected, -function.Maximum, width));
            result = Hull(result, right);
        }
        return result;
    }

    private static Interval Extended(ExtendedEasing easing, Interval x)
    {
        switch (easing.Kind)
        {
            case KernelEasingKind.SmoothShoulder:
                return LegacyFunctionRanges.Shoulder(x);
            case KernelEasingKind.CubicSmoothstep:
            case KernelEasingKind.QuinticSmootherstep:
                return new(SmoothAt(x.Low, easing.Kind).Low, SmoothAt(x.High, easing.Kind).High);
        }
        if (easing.Direction == KernelEasingDirection.In) { return Branch(easing, x, false); }
        if (easing.Direction == KernelEasingDirection.Out) { return Branch(easing, x, true); }
        if (x.High <= 0.5) { return Interval.Half * Branch(easing, (Interval.Two * x).Unit(), false); }
        if (x.Low >= 0.5) { return Interval.Half + Interval.Half * Branch(easing, (Interval.Two * (x - Interval.Half)).Unit(), true); }
        return Hull(Extended(easing, new(x.Low, 0.5)), Extended(easing, new(0.5, x.High)));
    }

    private static Interval SmoothAt(double x, KernelEasingKind kind)
    {
        if (x is 0 or 1) { return Interval.Point(x); }
        if (x > 0.5) { return Interval.One - SmoothAt(1 - x, kind); }
        Interval u = Interval.Point(x);
        Interval squared = u * u;
        return kind == KernelEasingKind.CubicSmoothstep ? squared * (Interval.Point(3) - Interval.Two * u)
            : u * squared * (Interval.Point(10) + u * (Interval.Point(-15) + Interval.Point(6) * u));
    }

    private static Interval Branch(ExtendedEasing easing, Interval x, bool outward)
    {
        Interval u = outward ? (Interval.One - x).Unit() : x;
        Interval q = outward ? x : (Interval.One - x).Unit();
        switch (easing.Kind)
        {
            case KernelEasingKind.Circular:
                Interval radial = (q * (Interval.One + u)).Unit().SquareRoot();
                return outward ? radial : Square(u) / (Interval.One + radial);
            case KernelEasingKind.Back:
                Interval back = Interval.Point(easing.Parameter);
                if (easing.Direction == KernelEasingDirection.InOut) { back *= Interval.Point(1.525); }
                return outward ? x * (Interval.One + u + (Interval.One + back) * Square(u))
                    : Square(u) * (u - back * q);
            case KernelEasingKind.Exponential:
                if (easing.Parameter == 0) { return x; }
                if (easing.Parameter < 1e-12) { return new(0, 1); } // Monotone even if a narrow denominator cannot be resolved.
                Interval rate = Interval.Point(easing.Parameter);
                Interval baseRange = ExpMinusOne(rate * u) / ExpMinusOne(rate);
                return outward ? Interval.One - baseRange : baseRange;
            case KernelEasingKind.Elastic:
                Interval damping = Interval.Point(easing.Parameter);
                Interval period = Interval.Point(easing.Period);
                Interval finalDecay = Decay(damping);
                Interval finalCosine = Trig(Interval.One / period).Cos;
                Interval divisor = Interval.One - finalDecay * finalCosine;
                if (divisor.Low <= 0)
                {
                    // 1 - exp(-d) is a positive lower bound independent of phase.
                    divisor = new((Interval.One - finalDecay).Low, divisor.High);
                }
                if (outward)
                {
                    Interval sine = Trig((Interval.Half * x) / period).Sin;
                    Interval decay = Decay(damping * x);
                    return ((Interval.One - decay) + Interval.Two * decay * Square(sine)) / divisor;
                }
                Interval incoming = (Decay(damping * q) * Trig(q / period).Cos - finalDecay * finalCosine) / divisor;
                if (x.Low <= 0.125)
                {
                    Interval small = new(x.Low, Math.Min(0.125, x.High));
                    Interval deltaSine = Trig((Interval.Half * small) / period).Sin;
                    Interval sumSine = Trig((Interval.One - Interval.Half * small) / period).Sin;
                    Interval difference = Interval.Two * sumSine * deltaSine
                        + (Interval.One - Decay(damping * small)) * finalCosine;
                    incoming = Hull(incoming, Decay(damping * (Interval.One - small)) * difference / divisor);
                }
                return incoming;
            case KernelEasingKind.Bounce:
                return outward ? Bounce(x) : Interval.One - Bounce(q);
            default:
                throw new ArgumentOutOfRangeException(nameof(easing));
        }
    }

    private static Interval Bounce(Interval x)
    {
        double[] joins = [0, 4.0 / 11, 8.0 / 11, 10.0 / 11, 1];
        double[] centres = [0, 6.0 / 11, 9.0 / 11, 21.0 / 22];
        double[] floors = [0, 0.75, 0.9375, 0.984375];
        Interval result = new(double.PositiveInfinity, double.NegativeInfinity);
        for (int i = 0; i < centres.Length; i++)
        {
            Interval panel = Intersect(x, new(Math.BitDecrement(joins[i]), Math.BitIncrement(joins[i + 1])));
            if (panel.Low > panel.High) { continue; }
            Interval centre = new(Math.BitDecrement(centres[i]), Math.BitIncrement(centres[i]));
            Interval range = Interval.Point(floors[i]) + Interval.Point(121.0 / 16) * Square(panel - centre);
            if (panel.Low <= joins[i + 1] && panel.High >= joins[i + 1]) { range = Hull(range, Interval.One); }
            result = Hull(result, range);
        }
        return result;
    }

    private static Interval Decay(Interval x) => Interval.One / (Interval.One + ExpMinusOne(x));

    private static (Interval Sin, Interval Cos) Trig(Interval turns)
    {
        if (turns.High - turns.Low >= 1) { return (new(-1, 1), new(-1, 1)); }
        Interval reduced = turns - Interval.Point(Math.Floor(turns.Low));
        return Interval.SinCosTurns(reduced);
    }

    // Bound exp(x)-1 by reducing to x/128 and bounding the positive Taylor remainder.
    private static Interval ExpMinusOne(Interval x) => new(At(Math.Max(0, x.Low)).Low, At(x.High).High);

    private static Interval At(double x)
    {
        if (x == 0) { return Interval.Point(0); }
        Interval y = Interval.Point(x) / Interval.Point(128);
        Interval term = y;
        Interval sum = term;
        for (int n = 2; n <= 17; n++) { term = term * y / Interval.Point(n); sum += term; }
        Interval remainder = term * y / Interval.Point(18);
        sum = new(sum.Low, (sum + Interval.Two * remainder).High);
        for (int i = 0; i < 7; i++) { sum = Interval.Two * sum + Square(sum); }
        return sum;
    }

    internal static Interval Hull(Interval a, Interval b) => new(Math.Min(a.Low, b.Low), Math.Max(a.High, b.High));
    private static Interval Intersect(Interval a, Interval b) => new(Math.Max(a.Low, b.Low), Math.Min(a.High, b.High));
    private static Interval Square(Interval a)
    {
        if (a.Low >= 0) { return a * a; }
        if (a.High <= 0) { return a * a; }
        return new(0, Math.BitIncrement(Math.Max(a.Low * a.Low, a.High * a.High)));
    }
}
