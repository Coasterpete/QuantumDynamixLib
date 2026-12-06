namespace QuantumDynamix.Mathematics;

/// <summary>Stable identifiers for normalized transitions.</summary>
public enum MathEasingKind
{
    /// <summary>First-power transition.</summary>
    Linear = 0,
    /// <summary>Second-power transition.</summary>
    Quadratic = 1,
    /// <summary>Third-power transition.</summary>
    Cubic = 2,
    /// <summary>Fourth-power transition.</summary>
    Quartic = 3,
    /// <summary>Fifth-power transition.</summary>
    Quintic = 4,
    /// <summary>The legacy sinusoidal transition.</summary>
    Sine = 5,
    /// <summary>The distinct legacy cosine preset with the same curve as Sine.</summary>
    Cosine = 6,
    /// <summary>Seventh-order rise and fall shoulders separated by an intermediate hold.</summary>
    Plateau = 7,
    /// <summary>A transition created from a caller evaluator.</summary>
    Custom = 8,
    /// <summary>Continuously normalized exponential transition.</summary>
    Exponential = 9,
    /// <summary>Quarter-circle transition with a singular endpoint derivative.</summary>
    Circular = 10,
    /// <summary>Cubic transition with adjustable overshoot.</summary>
    Back = 11,
    /// <summary>Continuously normalized damped cosine transition.</summary>
    Elastic = 12,
    /// <summary>Piecewise-quadratic transition with slope jumps.</summary>
    Bounce = 13,
    /// <summary>Symmetric third-order transition with zero endpoint slope.</summary>
    CubicSmoothstep = 14,
    /// <summary>Symmetric fifth-order transition with zero endpoint slope and curvature.</summary>
    QuinticSmootherstep = 15,
    /// <summary>Symmetric seventh-order transition with three zero endpoint derivatives.</summary>
    SmoothShoulder = 16
}

/// <summary>Reflection and midpoint selection for directional transitions.</summary>
public enum MathEasingDirection
{
    /// <summary>The base incoming transition.</summary>
    In,
    /// <summary>Reverse the argument and complement the incoming value.</summary>
    Out,
    /// <summary>Join half-amplitude incoming and outgoing branches.</summary>
    InOut
}

/// <summary>Selects the point value or a limit approached from one side.</summary>
public enum MathEvaluationSide
{
    /// <summary>Evaluate the point value with derivatives available across the point.</summary>
    Automatic,
    /// <summary>Approach from lower arguments.</summary>
    Left,
    /// <summary>Approach from higher arguments.</summary>
    Right
}

/// <summary>Describes the authored purpose or explicitly permitted discontinuity of a function.</summary>
public enum MathFunctionCategory
{
    /// <summary>A general scalar function.</summary>
    Scalar,
    /// <summary>A function with normalized endpoints zero and one. Interior overshoot is allowed.</summary>
    Transition,
    /// <summary>A rise-hold-fall function with zero endpoints.</summary>
    Envelope,
    /// <summary>A function with a jump or explicitly permitted discontinuities.</summary>
    Discontinuous
}

/// <summary>How an inner function approaches a named outer breakpoint on one side.</summary>
public enum FunctionApproach
{
    /// <summary>The side has a different limit or lies outside the domain.</summary>
    Unspecified,
    /// <summary>The inner function approaches from lower values.</summary>
    Below,
    /// <summary>The inner function remains equal to the breakpoint on an interval on this side.</summary>
    On,
    /// <summary>The inner function approaches from higher values.</summary>
    Above
}

/// <summary>A caller certificate for a crossing, touch, or constant interval at an outer breakpoint.</summary>
/// <param name="Coordinate">The inner argument at the contact.</param>
/// <param name="OuterBreakpoint">The outer argument being approached.</param>
/// <param name="Left">The approach for inner arguments below the contact.</param>
/// <param name="Right">The approach for inner arguments above the contact.</param>
public readonly record struct CompositionContact(double Coordinate, double OuterBreakpoint, FunctionApproach Left, FunctionApproach Right);

/// <summary>A finite FP64 value and its available analytic derivatives with respect to the argument.</summary>
public readonly record struct MathJet
{
    internal KernelJet Kernel { get; }
    internal MathJet(KernelJet kernel) => Kernel = kernel;

    /// <summary>Creates a finite value with zero to three supplied successive derivatives.</summary>
    public MathJet(double value, double first = 0, double second = 0, double third = 0, int derivativeOrder = 3)
        : this(new KernelJet(value, first, second, third, derivativeOrder)) { }

    /// <summary>The function value or selected sided value.</summary>
    public double Value => Kernel.Value;
    /// <summary>The highest available successive derivative order. Zero indicates value only.</summary>
    public int DerivativeOrder => Kernel.DerivativeOrder;
    /// <summary>The first derivative, when available.</summary>
    public double FirstDerivative => Kernel.FirstDerivative;
    /// <summary>The second derivative, when available.</summary>
    public double SecondDerivative => Kernel.SecondDerivative;
    /// <summary>The third derivative, when available.</summary>
    public double ThirdDerivative => Kernel.ThirdDerivative;
    /// <summary>Returns the value at order zero or the specified available derivative. An unavailable order throws.</summary>
    public double Derivative(int order) => Kernel.Derivative(order);
}

/// <summary>An immutable scalar function facade for applications referencing only the mathematics assembly.</summary>
public sealed class MathFunction
{
    /// <summary>The default exponential rate and elastic damping in inverse normalized units.</summary>
    public const double DefaultExponentialRate = 6.931471805599453;
    /// <summary>The default Back overshoot coefficient.</summary>
    public const double DefaultBackOvershoot = 1.70158;
    /// <summary>The default elastic period in normalized branch coordinates.</summary>
    public const double DefaultElasticPeriod = 0.3;

    internal IKernelFunction Kernel { get; }
    /// <summary>The authored category of the function.</summary>
    public MathFunctionCategory Category { get; }
    /// <summary>The inclusive lower argument bound.</summary>
    public double Minimum => Kernel.Minimum;
    /// <summary>The inclusive upper argument bound.</summary>
    public double Maximum => Kernel.Maximum;
    /// <summary>Ordered interior coordinates at which the function's expression or differentiability may change.</summary>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    internal MathFunction(IKernelFunction kernel, MathFunctionCategory category = MathFunctionCategory.Scalar)
    { Kernel = kernel; Category = category; }

    /// <summary>Evaluates the function on its finite closed domain.</summary>
    public MathJet Evaluate(double argument, MathEvaluationSide side = MathEvaluationSide.Automatic) =>
        new(Kernel.Evaluate(argument, (KernelSide)side));

    /// <summary>Creates a normalized preset with its standard parameters, or an explicitly parameterized plateau.</summary>
    public static MathFunction Transition(MathEasingKind kind = MathEasingKind.Linear, MathEasingDirection direction = MathEasingDirection.In,
        double holdStart = 0.25, double holdEnd = 0.75, double holdValue = 0.5) =>
        new(new KernelEasing((KernelEasingKind)kind, (KernelEasingDirection)direction, holdStart, holdEnd, holdValue), MathFunctionCategory.Transition);

    /// <summary>Creates a continuously normalized exponential. Rate ranges from zero (linear) through 64.</summary>
    public static MathFunction Exponential(double rate = DefaultExponentialRate, MathEasingDirection direction = MathEasingDirection.In) =>
        Tuned(KernelEasingKind.Exponential, direction, rate);

    /// <summary>Creates a cubic Back transition. The overshoot coefficient ranges from zero through 64.</summary>
    public static MathFunction Back(double overshoot = DefaultBackOvershoot, MathEasingDirection direction = MathEasingDirection.In) =>
        Tuned(KernelEasingKind.Back, direction, overshoot);

    /// <summary>Creates a normalized damped cosine. Damping and period each range from 1/64 through 64 in normalized branch units.</summary>
    public static MathFunction Elastic(double damping = DefaultExponentialRate, double period = DefaultElasticPeriod,
        MathEasingDirection direction = MathEasingDirection.Out) => Tuned(KernelEasingKind.Elastic, direction, damping, period);

    private static MathFunction Tuned(KernelEasingKind kind, MathEasingDirection direction, double parameter,
        double period = DefaultElasticPeriod) =>
        new(new KernelEasing(new ExtendedEasing(kind, (KernelEasingDirection)direction, parameter, period)), MathFunctionCategory.Transition);

    /// <summary>Creates a normalized rise-hold-fall envelope using seventh-order shoulders.</summary>
    public static MathFunction RiseHoldFall(double riseEnd = 0.25, double fallStart = 0.75) =>
        new(new KernelEnvelope(riseEnd, fallStart), MathFunctionCategory.Envelope);

    /// <summary>Creates a constant on a finite closed domain.</summary>
    public static MathFunction Constant(double minimum, double maximum, double value) => new(new KernelConstant(minimum, maximum, value));

    /// <summary>Creates an interior step with a right-continuous point value and explicit sided limits.</summary>
    public static MathFunction Step(double minimum, double maximum, double at, double before, double after) =>
        new(new KernelStep(minimum, maximum, at, before, after), before == after ? MathFunctionCategory.Scalar : MathFunctionCategory.Discontinuous);

    /// <summary>Creates a polynomial with coefficients in ascending powers of argument minus minimum.</summary>
    public static MathFunction Polynomial(double minimum, double maximum, IEnumerable<double> coefficients) =>
        new(new KernelPolynomial(minimum, maximum, coefficients));

    /// <summary>Interpolates endpoint values and first derivatives per argument unit with a cubic.</summary>
    public static MathFunction CubicHermite(double minimum, double maximum, double startValue, double endValue, double startSlope, double endSlope) =>
        new(new KernelHermite(minimum, maximum, new(startValue, startSlope, derivativeOrder: 1), new(endValue, endSlope, derivativeOrder: 1), false));

    /// <summary>Interpolates endpoint values and the first two derivatives per argument unit with a quintic.</summary>
    public static MathFunction QuinticHermite(double minimum, double maximum, double startValue, double endValue, double startSlope, double endSlope,
        double startSecondDerivative, double endSecondDerivative) =>
        new(new KernelHermite(minimum, maximum, new(startValue, startSlope, startSecondDerivative, derivativeOrder: 2),
            new(endValue, endSlope, endSecondDerivative, derivativeOrder: 2), true));

    /// <summary>Creates a general scalar function from a pure caller evaluator with optional interior breakpoints.</summary>
    /// <remarks>The evaluator supplies the derivative availability and sided limits.</remarks>
    public static MathFunction Custom(double minimum, double maximum, Func<double, MathEvaluationSide, MathJet> evaluate,
        IEnumerable<double>? breakpoints = null)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        return new(new KernelCustomFunction(minimum, maximum, (x, side) => evaluate(x, (MathEvaluationSide)side).Kernel, breakpoints));
    }

    /// <summary>Creates a caller-supplied normalized transition with the selected direction.</summary>
    public static MathFunction CustomTransition(Func<double, MathEvaluationSide, MathJet> evaluate,
        MathEasingDirection direction = MathEasingDirection.In, IEnumerable<double>? breakpoints = null)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        return new(KernelEasing.Custom((x, side) => evaluate(x, (MathEvaluationSide)side).Kernel,
            (KernelEasingDirection)direction, breakpoints), MathFunctionCategory.Transition);
    }

    /// <summary>Maps the new interval to the source interval, optionally in reverse, with an affine output transformation.</summary>
    public MathFunction Remap(double minimum, double maximum, double scale = 1, double offset = 0, bool reverse = false) =>
        new(new KernelAffineFunction(Kernel, minimum, maximum, scale, offset, reverse),
            scale != 0 && Category == MathFunctionCategory.Discontinuous ? Category : MathFunctionCategory.Scalar);

    /// <summary>Joins exactly contiguous closed pieces using the right piece's point value at shared boundaries.</summary>
    public static MathFunction Piecewise(IEnumerable<MathFunction> pieces, bool allowDiscontinuities = false)
    {
        ArgumentNullException.ThrowIfNull(pieces);
        return new(new KernelTimeline(pieces.Select(piece => (piece ?? throw new ArgumentException("A piece is null.", nameof(pieces))).Kernel),
            KernelBoundary.Reject, allowDiscontinuities, continuityTolerance: 0, compareInternalBreakpoints: false, preservePointValues: true),
            allowDiscontinuities ? MathFunctionCategory.Discontinuous : MathFunctionCategory.Scalar);
    }

    /// <summary>Composes outer(inner(x)) without clamping the inner result to the outer domain.</summary>
    /// <remarks>For an opaque inner function, supply a complete certificate of approaches to the outer breakpoints.</remarks>
    public static MathFunction Compose(MathFunction outer, MathFunction inner, IEnumerable<CompositionContact>? contacts = null)
    {
        ArgumentNullException.ThrowIfNull(outer);
        ArgumentNullException.ThrowIfNull(inner);
        return new(new KernelComposition(outer.Kernel, inner.Kernel, contacts),
            outer.Category == MathFunctionCategory.Discontinuous || inner.Category == MathFunctionCategory.Discontinuous
                ? MathFunctionCategory.Discontinuous : MathFunctionCategory.Scalar);
    }

    /// <summary>Compares analytic sided limits at each interior breakpoint using explicit absolute tolerances.</summary>
    public IReadOnlyList<MathContinuity> DiagnoseContinuity(IReadOnlyList<double>? tolerances = null) =>
        FunctionAnalysis.Continuity(Kernel, tolerances);

    /// <summary>Returns an outward enclosure of function values on a finite subinterval, if supported.</summary>
    public MathRange? Enclose(double minimum, double maximum) => FunctionAnalysis.Enclose(Kernel, minimum, maximum);

    /// <summary>Checks output limits using enclosures and actual values. An inconclusive check reports Unresolved.</summary>
    public MathRangeDiagnostic DiagnoseRange(double lower, double upper) => FunctionAnalysis.Diagnose(Kernel, lower, upper);
}
