namespace QuantumDynamix.Mathematics;

internal static class LegacyFunctionRanges
{
    internal static Interval EasingAt(KernelEasing easing, double x)
    {
        if (x is 0 or 1) { return Interval.Point(x); }
        Interval argument = Interval.Point(x);
        return easing.Direction switch
        {
            KernelEasingDirection.In => Base(easing, argument),
            KernelEasingDirection.Out => (Interval.One - Base(easing, Interval.One - argument)).Unit(),
            _ when x <= 0.5 => (Interval.Half * Base(easing, Interval.Two * argument)).Unit(),
            _ => (Interval.One - Interval.Half * Base(easing, Interval.Two * (Interval.One - argument))).Unit()
        };
    }

    private static Interval Base(KernelEasing easing, Interval argument)
    {
        argument = argument.Unit();
        if (easing.Kind == KernelEasingKind.Plateau)
        {
            var (start, end, hold) = easing.PlateauParameters;
            return new(PlateauAt(argument.Low, start, end, hold).Low, PlateauAt(argument.High, start, end, hold).High);
        }
        if (easing.Kind is KernelEasingKind.Sine or KernelEasingKind.Cosine)
        {
            Interval angle = new Interval(System.Math.PI, System.Math.BitIncrement(System.Math.PI)) * Interval.Point(0.25) * argument;
            Interval sine = Interval.SineFirstOctant(angle);
            return (Interval.Two * sine * sine).Unit();
        }

        int power = easing.Kind switch
        {
            KernelEasingKind.Quadratic => 2,
            KernelEasingKind.Cubic => 3,
            KernelEasingKind.Quartic => 4,
            KernelEasingKind.Quintic => 5,
            KernelEasingKind.Linear => 1,
            _ => throw new ArgumentOutOfRangeException(nameof(easing))
        };
        Interval result = argument;
        for (int i = 1; i < power; i++) { result = result * argument; }
        return result.Unit();
    }

    private static Interval PlateauAt(double x, double start, double end, double value)
    {
        Interval hold = Interval.Point(value);
        if (x < start) { return (hold * Shoulder(Interval.Point(x) / Interval.Point(start))).Unit(); }
        if (x <= end) { return hold; }
        Interval position = Normalize(Interval.Point(x), end, Interval.One - Interval.Point(end));
        return (hold + (Interval.One - hold) * Shoulder(position)).Unit();
    }

    internal static Interval EnvelopeAt(KernelEnvelope envelope, double x)
    {
        if (x < envelope.RiseEnd) { return Shoulder(Interval.Point(x) / Interval.Point(envelope.RiseEnd)); }
        if (x <= envelope.FallStart) { return Interval.One; }
        return Shoulder(Normalize(Interval.Point(-x), -1, Interval.One - Interval.Point(envelope.FallStart)));
    }

    internal static Interval Normalize(Interval x, double origin, Interval width) => width.Low > 0
        ? ((x - Interval.Point(origin)) / width).Unit() : new(0, 1);

    internal static Interval Shoulder(Interval x)
    {
        x = x.Unit();
        return new(ShoulderAt(x.Low).Low, ShoulderAt(x.High).High);
    }

    private static Interval ShoulderAt(double x)
    {
        if (x is 0 or 1) { return Interval.Point(x); }
        if (x > 0.5)
        {
            // For x > 0.5, 1 - x is exactly representable by Sterbenz's lemma.
            return (Interval.One - ShoulderAt(1 - x)).Unit();
        }
        Interval u = Interval.Point(x);
        Interval square = u * u;
        Interval polynomial = Interval.Point(35) + u * (Interval.Point(-84) + u * (Interval.Point(70) - Interval.Point(20) * u));
        return (square * square * polynomial).Unit();
    }

}
