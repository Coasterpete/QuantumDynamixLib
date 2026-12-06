namespace QuantumDynamix.Mathematics;

/// <summary>Automatic reports only derivatives defined across a join; sided requests return limits.</summary>
internal enum KernelSide { Automatic, Left, Right }

/// <summary>A value and up to three analytic derivatives with respect to the function's argument.</summary>
internal readonly record struct KernelJet
{
    private readonly double first;
    private readonly double second;
    private readonly double third;
    public double Value { get; }
    public int DerivativeOrder { get; }
    public double FirstDerivative => Derivative(1);
    public double SecondDerivative => Derivative(2);
    public double ThirdDerivative => Derivative(3);

    public KernelJet(double value, double first = 0, double second = 0, double third = 0, int derivativeOrder = 3)
    {
        ScalarCheck.Finite(value, nameof(value));
        ScalarCheck.Finite(first, nameof(first));
        ScalarCheck.Finite(second, nameof(second));
        ScalarCheck.Finite(third, nameof(third));
        if (derivativeOrder is < 0 or > 3) { throw new ArgumentOutOfRangeException(nameof(derivativeOrder)); }
        Value = value;
        this.first = first;
        this.second = second;
        this.third = third;
        DerivativeOrder = derivativeOrder;
    }

    public double Derivative(int order)
    {
        if (order < 0 || order > 3) { throw new ArgumentOutOfRangeException(nameof(order)); }
        if (order > DerivativeOrder) { throw new InvalidOperationException($"Derivative order {order} is unavailable; available order is {DerivativeOrder}."); }
        return order switch { 0 => Value, 1 => first, 2 => second, _ => third };
    }

    internal KernelJet Transform(double offset, double amplitude, double argumentScale) => new(
        offset + amplitude * Value, amplitude * argumentScale * first,
        amplitude * argumentScale * argumentScale * second,
        amplitude * argumentScale * argumentScale * argumentScale * third, DerivativeOrder);

    internal double RawFirst => first;
    internal double RawSecond => second;
    internal double RawThird => third;

    internal KernelJet WithValue(double value) => new(value, first, second, third, DerivativeOrder);

    internal KernelJet LimitOrder(int order) => new(Value, first, second, third, System.Math.Min(order, DerivativeOrder));

    internal static KernelJet Available(double value, double d1, double d2, double d3, int maximumOrder = 3)
    {
        if (!double.IsFinite(value)) { throw new ArithmeticException("The function value exceeds finite FP64 range."); }
        if (maximumOrder == 0 || !double.IsFinite(d1)) { return new(value, derivativeOrder: 0); }
        if (maximumOrder == 1 || !double.IsFinite(d2)) { return new(value, d1, derivativeOrder: 1); }
        if (maximumOrder == 2 || !double.IsFinite(d3)) { return new(value, d1, d2, derivativeOrder: 2); }
        return new(value, d1, d2, d3);
    }

    internal KernelJet TransformAvailable(double offset, double amplitude, double argumentScale)
    {
        if (amplitude == 0) { return new(offset); }
        return Available(Math.FusedMultiplyAdd(amplitude, Value, offset),
            Scale(first, 1), Scale(second, 2), Scale(third, 3), DerivativeOrder);

        double Scale(double derivative, int order)
        {
            if (derivative == 0) { return 0; }
            int amplitudeExponent = Math.ILogB(amplitude);
            int argumentExponent = Math.ILogB(argumentScale);
            int derivativeExponent = Math.ILogB(derivative);
            double factor = Math.ScaleB(argumentScale, -argumentExponent);
            double product = Math.ScaleB(amplitude, -amplitudeExponent) * Math.ScaleB(derivative, -derivativeExponent);
            for (int i = 0; i < order; i++) { product *= factor; }
            return Math.ScaleB(product, amplitudeExponent + derivativeExponent + order * argumentExponent);
        }
    }
}

/// <summary>A pure scalar function. Breakpoints identify possible changes in derivative continuity.</summary>
internal interface IKernelFunction
{
    double Minimum { get; }
    double Maximum { get; }
    IReadOnlyList<double> Breakpoints { get; }
    KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic);
}

/// <summary>Caller-defined mathematics; derivatives and sided limits are supplied by the caller.</summary>
internal sealed class KernelCustomFunction : IKernelFunction
{
    private readonly Func<double, KernelSide, KernelJet> evaluate;
    public double Minimum { get; }
    public double Maximum { get; }
    public IReadOnlyList<double> Breakpoints { get; }

    public KernelCustomFunction(double minimum, double maximum, Func<double, KernelSide, KernelJet> evaluate,
        IEnumerable<double>? breakpoints = null)
    {
        ScalarCheck.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(evaluate);
        Minimum = minimum;
        Maximum = maximum;
        this.evaluate = evaluate;
        double[] points = (breakpoints ?? Array.Empty<double>()).ToArray();
        if (points.Any(x => !double.IsFinite(x) || x <= minimum || x >= maximum)
            || !points.SequenceEqual(points.Distinct().Order()))
        {
            throw new ArgumentException("Breakpoints must be distinct, ordered, and strictly inside the domain.", nameof(breakpoints));
        }
        Breakpoints = Array.AsReadOnly(points);
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        return evaluate(argument, side);
    }
}

internal static class BreakpointMapping
{
    internal static Dictionary<double, double> UniqueSources(IEnumerable<(double Mapped, double Source)> points)
    {
        // When rounding merges breakpoints, the mapped coordinate cannot identify a unique source.
        return points.GroupBy(point => point.Mapped)
            .Where(group => group.Count() == 1)
            .ToDictionary(group => group.Key, group => group.First().Source);
    }
}

internal static class ScalarCheck
{
    internal static KernelSide Reverse(KernelSide side) => side switch
    {
        KernelSide.Left => KernelSide.Right,
        KernelSide.Right => KernelSide.Left,
        _ => KernelSide.Automatic
    };

    internal static void Finite(double value, string name)
    {
        if (!double.IsFinite(value)) { throw new ArgumentOutOfRangeException(name, "Value must be finite."); }
    }

    internal static void Interval(double minimum, double maximum)
    {
        Finite(minimum, nameof(minimum));
        Finite(maximum, nameof(maximum));
        if (!(maximum > minimum) || !double.IsFinite(maximum - minimum))
        {
            throw new ArgumentException("Resolve a finite, strictly positive interval.");
        }
    }

    internal static void Argument(double value, double minimum, double maximum, KernelSide side)
    {
        if (side is not (KernelSide.Automatic or KernelSide.Left or KernelSide.Right))
        { throw new ArgumentOutOfRangeException(nameof(side)); }
        if (!double.IsFinite(value) || value < minimum || value > maximum)
        {
            throw new ArgumentOutOfRangeException(nameof(value), "Argument lies outside the finite function domain.");
        }
    }

    internal static bool Near(double a, double b, double tolerance) =>
        System.Math.Abs(a - b) <= tolerance * System.Math.Max(1, System.Math.Max(System.Math.Abs(a), System.Math.Abs(b)));

    internal static int Continuity(KernelJet left, KernelJet right, ReadOnlySpan<double> absoluteTolerances)
    {
        int available = System.Math.Min(absoluteTolerances.Length - 1, System.Math.Min(left.DerivativeOrder, right.DerivativeOrder));
        for (int order = 0; order <= available; order++)
        {
            if (System.Math.Abs(left.Derivative(order) - right.Derivative(order)) > absoluteTolerances[order]) { return order - 1; }
        }
        return available;
    }

    internal static int Continuity(KernelJet left, KernelJet right, double tolerance = 1e-10)
    {
        int available = System.Math.Min(left.DerivativeOrder, right.DerivativeOrder);
        for (int i = 0; i <= available; i++)
        {
            if (!Near(left.Derivative(i), right.Derivative(i), tolerance)) { return i - 1; }
        }
        return available;
    }
}
