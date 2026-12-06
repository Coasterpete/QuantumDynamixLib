namespace QuantumDynamix.Mathematics;

internal enum KernelEasingKind
{
    Linear, Quadratic, Cubic, Quartic, Quintic, Sine, Cosine, Plateau, Custom,
    Exponential, Circular, Back, Elastic, Bounce, CubicSmoothstep, QuinticSmootherstep, SmoothShoulder
}
internal enum KernelEasingDirection { In, Out, InOut }

/// <summary>Normalized transitions. Sine and Cosine remain distinct presets with shared mathematics.</summary>
internal sealed class KernelEasing : IKernelFunction
{
    private readonly Func<double, KernelSide, KernelJet>? custom;
    private readonly Dictionary<double, double>? breakpointSources;
    private readonly double holdStart;
    private readonly double holdEnd;
    private readonly double holdValue;
    internal ExtendedEasing? Extended { get; }
    public KernelEasingKind Kind { get; }
    public KernelEasingDirection Direction { get; }
    public double Minimum => 0;
    public double Maximum => 1;
    public IReadOnlyList<double> Breakpoints { get; }
    internal (double Start, double End, double Value) PlateauParameters => (holdStart, holdEnd, holdValue);

    public KernelEasing(KernelEasingKind kind = KernelEasingKind.Linear, KernelEasingDirection direction = KernelEasingDirection.In,
        double holdStart = 0.25, double holdEnd = 0.75, double holdValue = 0.5)
        : this(kind, direction, holdStart, holdEnd, holdValue, null, Array.Empty<double>()) { }

    internal KernelEasing(ExtendedEasing extended)
    {
        Extended = extended;
        Kind = extended.Kind;
        Direction = extended.Direction;
        Breakpoints = extended.Breakpoints;
    }

    private KernelEasing(KernelEasingKind kind, KernelEasingDirection direction, double a, double b, double h,
        Func<double, KernelSide, KernelJet>? custom, IEnumerable<double> customBreakpoints)
    {
        if (!Enum.IsDefined(kind) || !Enum.IsDefined(direction)) { throw new ArgumentOutOfRangeException(nameof(kind)); }
        if (kind == KernelEasingKind.Custom && custom is null) { throw new ArgumentException("Use the Custom factory to supply a function.", nameof(kind)); }
        if (!(a > 0 && a < b && b < 1 && h > 0 && h < 1)) { throw new ArgumentException("Plateau requires 0 < start < end < 1 and 0 < value < 1."); }
        Kind = kind;
        Direction = direction;
        holdStart = a;
        holdEnd = b;
        holdValue = h;
        this.custom = custom;
        if (kind >= KernelEasingKind.Exponential)
        {
            Extended = new(kind, direction);
            Breakpoints = Extended.Breakpoints;
            return;
        }
        double[] points = kind == KernelEasingKind.Plateau ? new[] { a, b } : customBreakpoints.ToArray();
        if (direction == KernelEasingDirection.In || points.Length == 0)
        {
            Breakpoints = Array.AsReadOnly(direction == KernelEasingDirection.InOut ? new[] { 0.5 } : points);
            return;
        }

        var mapped = direction == KernelEasingDirection.Out
            ? points.Select(x => (Mapped: 1 - x, Source: x))
            : points.Select(x => (Mapped: x / 2, Source: x))
                .Concat(points.Select(x => (Mapped: 1 - x / 2, Source: x)))
                .Append((Mapped: 0.5, Source: 1.0));
        var ordered = mapped.OrderBy(point => point.Mapped).ToArray();
        breakpointSources = BreakpointMapping.UniqueSources(ordered);
        IEnumerable<double> coordinates = ordered.Select(point => point.Mapped);
        Breakpoints = Array.AsReadOnly((direction == KernelEasingDirection.InOut ? coordinates.Distinct() : coordinates).ToArray());
    }

    public static KernelEasing Custom(Func<double, KernelSide, KernelJet> function,
        KernelEasingDirection direction = KernelEasingDirection.In, IEnumerable<double>? breakpoints = null)
    {
        var checkedFunction = new KernelCustomFunction(0, 1, function, breakpoints);
        if (!ScalarCheck.Near(checkedFunction.Evaluate(0).Value, 0, 1e-12) || !ScalarCheck.Near(checkedFunction.Evaluate(1).Value, 1, 1e-12))
        { throw new ArgumentException("A custom transition must start at zero and end at one.", nameof(function)); }
        return new(KernelEasingKind.Custom, direction, 0.25, 0.75, 0.5, checkedFunction.Evaluate, checkedFunction.Breakpoints);
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, 0, 1, side);
        if (Extended is not null) { return Extended.Evaluate(argument, side); }
        if (Direction == KernelEasingDirection.In) { return Base(argument, side); }
        if (Direction == KernelEasingDirection.Out)
        {
            double reflected = RestoreBreakpoint(argument, 1 - argument);
            return Base(reflected, Reverse(side)).Transform(1, -1, -1);
        }
        if (argument == 0.5 && side == KernelSide.Automatic)
        {
            KernelJet left = Base(1, KernelSide.Left).Transform(0, 0.5, 2);
            KernelJet right = Base(1, KernelSide.Left).Transform(1, -0.5, -2);
            return right.LimitOrder(System.Math.Max(0, ScalarCheck.Continuity(left, right)));
        }
        bool leftHalf = argument < 0.5 || (argument == 0.5 && side == KernelSide.Left);
        double x = RestoreBreakpoint(argument, leftHalf ? 2 * argument : 2 - 2 * argument);
        return leftHalf ? Base(x, side).Transform(0, 0.5, 2) : Base(x, Reverse(side)).Transform(1, -0.5, -2);
    }

    private double RestoreBreakpoint(double argument, double fallback) => argument > 0 && argument < 1
        ? breakpointSources?.GetValueOrDefault(argument, fallback) ?? fallback : fallback;

    private KernelJet Base(double x, KernelSide side)
    {
        if (Kind == KernelEasingKind.Custom) { return custom!(x, side); }
        if (Kind == KernelEasingKind.Plateau)
        {
            if (x < holdStart) { return SmoothShoulder(x / holdStart).Transform(0, holdValue, 1 / holdStart); }
            if (x <= holdEnd) { return new(holdValue); }
            return SmoothShoulder((x - holdEnd) / (1 - holdEnd)).Transform(holdValue, 1 - holdValue, 1 / (1 - holdEnd));
        }
        if (Kind is KernelEasingKind.Sine or KernelEasingKind.Cosine)
        {
            double k = System.Math.PI / 2;
            double sine = x == 1 ? 1 : System.Math.Sin(k * x);
            double cosine = x == 1 ? 0 : System.Math.Cos(k * x);
            // 2*sin(theta/2)^2 avoids cancellation near zero.
            double value = x == 1 ? 1 : 2 * System.Math.Pow(System.Math.Sin(k * x / 2), 2);
            return new(value, k * sine, k * k * cosine, -k * k * k * sine);
        }
        int n = Kind switch { KernelEasingKind.Quadratic => 2, KernelEasingKind.Cubic => 3, KernelEasingKind.Quartic => 4, KernelEasingKind.Quintic => 5, _ => 1 };
        return new(System.Math.Pow(x, n), n * System.Math.Pow(x, n - 1),
            n < 2 ? 0 : n * (n - 1) * System.Math.Pow(x, n - 2),
            n < 3 ? 0 : n * (n - 1) * (n - 2) * System.Math.Pow(x, n - 3));
    }

    internal static KernelJet SmoothShoulder(double x)
    {
        if (x > 0.5) { return SmoothShoulder(1 - x).Transform(1, -1, -1); }
        // Q'=140*x^3*(1-x)^3. First three derivatives vanish at either endpoint.
        double value = x * x * x * x * (35 + x * (-84 + x * (70 - 20 * x)));
        double first = 140 * x * x * x * System.Math.Pow(1 - x, 3);
        double second = 420 * x * x * (1 - x) * (1 - x) * (1 - 2 * x);
        double third = 840 * x * (1 - x) * (1 - 5 * x + 5 * x * x);
        return new(value, first, second, third);
    }

    private static KernelSide Reverse(KernelSide side) => side switch
    { KernelSide.Left => KernelSide.Right, KernelSide.Right => KernelSide.Left, _ => KernelSide.Automatic };
}

/// <summary>Normalized rise-hold-fall envelope: zero at both ends, one on the hold interval.</summary>
internal sealed class KernelEnvelope : IKernelFunction
{
    public double RiseEnd { get; }
    public double FallStart { get; }
    public double Minimum => 0;
    public double Maximum => 1;
    public IReadOnlyList<double> Breakpoints { get; }
    public KernelEnvelope(double riseEnd = 0.25, double fallStart = 0.75)
    {
        if (!(riseEnd > 0 && riseEnd <= fallStart && fallStart < 1)) { throw new ArgumentException("Require 0 < rise end <= fall start < 1."); }
        RiseEnd = riseEnd;
        FallStart = fallStart;
        Breakpoints = Array.AsReadOnly(new[] { riseEnd, fallStart }.Distinct().ToArray());
    }
    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, 0, 1, side);
        if (argument < RiseEnd) { return KernelEasing.SmoothShoulder(argument / RiseEnd).Transform(0, 1, 1 / RiseEnd); }
        if (argument <= FallStart) { return new(1); }
        return KernelEasing.SmoothShoulder((1 - argument) / (1 - FallStart)).Transform(0, 1, -1 / (1 - FallStart));
    }
}
