namespace QuantumDynamix.Mathematics;

internal sealed class KernelConstant : IKernelFunction
{
    public double Minimum { get; }
    public double Maximum { get; }
    public IReadOnlyList<double> Breakpoints => Array.Empty<double>();
    internal double Value { get; }

    internal KernelConstant(double minimum, double maximum, double value)
    {
        ScalarCheck.Interval(minimum, maximum);
        ScalarCheck.Finite(value, nameof(value));
        Minimum = minimum;
        Maximum = maximum;
        Value = value;
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        return new(Value);
    }
}

internal sealed class KernelStep : IKernelFunction
{
    public double Minimum { get; }
    public double Maximum { get; }
    public IReadOnlyList<double> Breakpoints { get; }
    internal double At { get; }
    internal double Before { get; }
    internal double After { get; }

    internal KernelStep(double minimum, double maximum, double at, double before, double after)
    {
        ScalarCheck.Interval(minimum, maximum);
        if (!(at > minimum && at < maximum)) { throw new ArgumentOutOfRangeException(nameof(at)); }
        ScalarCheck.Finite(before, nameof(before));
        ScalarCheck.Finite(after, nameof(after));
        Minimum = minimum;
        Maximum = maximum;
        At = at;
        Before = before;
        After = after;
        Breakpoints = before == after ? Array.Empty<double>() : Array.AsReadOnly(new[] { at });
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        if (argument < At || argument == At && side == KernelSide.Left) { return new(Before); }
        return new(After, derivativeOrder: argument == At && side == KernelSide.Automatic && Before != After ? 0 : 3);
    }
}

internal sealed class KernelPolynomial : IKernelFunction
{
    private readonly double[] coefficients;
    public double Minimum { get; }
    public double Maximum { get; }
    public IReadOnlyList<double> Breakpoints => Array.Empty<double>();
    internal ReadOnlySpan<double> Coefficients => coefficients;

    internal KernelPolynomial(double minimum, double maximum, IEnumerable<double> coefficients)
    {
        ScalarCheck.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(coefficients);
        this.coefficients = coefficients.ToArray();
        if (this.coefficients.Length == 0 || this.coefficients.Any(value => !double.IsFinite(value)))
        { throw new ArgumentException("Supply at least one finite polynomial coefficient.", nameof(coefficients)); }
        Minimum = minimum;
        Maximum = maximum;
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        return At(argument - Minimum);
    }

    internal KernelJet At(double x)
    {
        if (x == 0)
        {
            return KernelJet.Available(coefficients[0], Coefficient(1), 2 * Coefficient(2), 6 * Coefficient(3));
        }
        double value = coefficients[^1];
        double first = 0, second = 0, third = 0;
        // Differentiated Horner recurrence, with the highest derivative updated first.
        for (int i = coefficients.Length - 2; i >= 0; i--)
        {
            third = Math.FusedMultiplyAdd(third, x, 3 * second);
            second = Math.FusedMultiplyAdd(second, x, 2 * first);
            first = Math.FusedMultiplyAdd(first, x, value);
            value = Math.FusedMultiplyAdd(value, x, coefficients[i]);
        }
        return KernelJet.Available(value, first, second, third);
    }

    private double Coefficient(int index) => index < coefficients.Length ? coefficients[index] : 0;
}

internal sealed class KernelHermite : IKernelFunction
{
    private readonly KernelJet start;
    private readonly KernelJet end;
    private readonly double width;
    private readonly double inverseWidth;
    internal double Middle { get; }
    internal KernelPolynomial FromStart { get; }
    internal KernelPolynomial FromEnd { get; }
    public double Minimum { get; }
    public double Maximum { get; }
    public IReadOnlyList<double> Breakpoints => Array.Empty<double>();

    internal KernelHermite(double minimum, double maximum, KernelJet start, KernelJet end, bool quintic)
    {
        ScalarCheck.Interval(minimum, maximum);
        Minimum = minimum;
        Maximum = maximum;
        width = maximum - minimum;
        inverseWidth = 1 / width;
        Middle = minimum + width / 2;
        this.start = start;
        this.end = end;
        if (!double.IsFinite(inverseWidth) || !(Middle > minimum && Middle < maximum))
        { throw new ArgumentException("The interval cannot resolve normalized Hermite evaluation."); }
        FromStart = Create(start, end, width, quintic);
        FromEnd = Create(end, start, -width, quintic);
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        bool forward = argument <= Middle;
        KernelJet jet = forward
            ? FromStart.At((argument - Minimum) / width).TransformAvailable(0, 1, inverseWidth)
            : FromEnd.At((Maximum - argument) / width).TransformAvailable(0, 1, -inverseWidth);
        if (argument != Minimum && argument != Maximum) { return jet; }
        KernelJet endpoint = forward ? start : end;
        return KernelJet.Available(endpoint.Value, endpoint.FirstDerivative,
            endpoint.DerivativeOrder >= 2 ? endpoint.SecondDerivative : jet.RawSecond, jet.RawThird,
            Math.Max(endpoint.DerivativeOrder, jet.DerivativeOrder));
    }

    private static KernelPolynomial Create(KernelJet a, KernelJet b, double width, bool quintic)
    {
        double initial = a.FirstDerivative * width;
        double terminal = b.FirstDerivative * width;
        double delta = b.Value - a.Value;
        if (!quintic)
        { return new(0, 1, [a.Value, initial, 3 * delta - 2 * initial - terminal, -2 * delta + initial + terminal]); }
        double acceleration = a.SecondDerivative * width * width;
        double finalAcceleration = b.SecondDerivative * width * width;
        double halfAcceleration = acceleration / 2;
        double positionResidual = delta - initial - halfAcceleration;
        double slopeResidual = terminal - initial - acceleration;
        double curvatureResidual = finalAcceleration - acceleration;
        return new(0, 1, [a.Value, initial, halfAcceleration,
            10 * positionResidual - 4 * slopeResidual + curvatureResidual / 2,
            -15 * positionResidual + 7 * slopeResidual - curvatureResidual,
            6 * positionResidual - 3 * slopeResidual + curvatureResidual / 2]);
    }
}

internal sealed class KernelAffineFunction : IKernelFunction
{
    private readonly Dictionary<double, double> sources;
    private readonly double targetWidth;
    private readonly double sourceWidth;
    public double Minimum { get; }
    public double Maximum { get; }
    public IReadOnlyList<double> Breakpoints { get; }
    internal IKernelFunction Source { get; }
    internal double Scale { get; }
    internal double Offset { get; }
    internal double ArgumentScale { get; }
    internal bool Reversed => ArgumentScale < 0;

    internal KernelAffineFunction(IKernelFunction source, double minimum, double maximum, double scale, double offset, bool reverse)
    {
        ArgumentNullException.ThrowIfNull(source);
        ScalarCheck.Interval(source.Minimum, source.Maximum);
        ScalarCheck.Interval(minimum, maximum);
        ScalarCheck.Finite(scale, nameof(scale));
        ScalarCheck.Finite(offset, nameof(offset));
        Minimum = minimum;
        Maximum = maximum;
        Scale = scale;
        Offset = offset;
        Source = source;
        targetWidth = maximum - minimum;
        sourceWidth = source.Maximum - source.Minimum;
        ArgumentScale = (reverse ? -sourceWidth : sourceWidth) / targetWidth;
        if (scale != 0 && (!double.IsFinite(ArgumentScale) || ArgumentScale == 0))
        { throw new ArgumentException("The affine argument scale is outside finite FP64 range."); }
        sources = [];
        if (scale != 0)
        {
            foreach (double point in source.Breakpoints)
            {
                double mapped = Unmap(point);
                if (!(mapped > minimum && mapped < maximum) || !sources.TryAdd(mapped, point))
                { throw new ArgumentException("The target interval cannot represent every breakpoint distinctly."); }
            }
        }
        Breakpoints = Array.AsReadOnly(sources.Keys.Order().ToArray());
    }

    internal double Unmap(double argument)
    {
        if (argument == Source.Minimum) { return Reversed ? Maximum : Minimum; }
        if (argument == Source.Maximum) { return Reversed ? Minimum : Maximum; }
        double distance = Reversed ? Source.Maximum - argument : argument - Source.Minimum;
        return Math.FusedMultiplyAdd(distance / sourceWidth, targetWidth, Minimum);
    }

    internal double Map(double argument)
    {
        if (argument == Minimum) { return Reversed ? Source.Maximum : Source.Minimum; }
        if (argument == Maximum) { return Reversed ? Source.Minimum : Source.Maximum; }
        if (sources.TryGetValue(argument, out double source)) { return source; }
        double fraction = (argument - Minimum) / targetWidth;
        return Reversed ? Math.FusedMultiplyAdd(-fraction, sourceWidth, Source.Maximum)
            : Math.FusedMultiplyAdd(fraction, sourceWidth, Source.Minimum);
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        return Scale == 0 ? new(Offset) : Source.Evaluate(Map(argument), Reversed ? ScalarCheck.Reverse(side) : side)
            .TransformAvailable(Offset, Scale, ArgumentScale);
    }
}
