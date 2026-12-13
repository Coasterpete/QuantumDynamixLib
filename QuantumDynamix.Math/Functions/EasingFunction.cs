using System;
using System.Collections.Generic;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Functions;

/// <summary>Stable identifiers for normalized transition shapes.</summary>
public enum EasingKind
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
    /// <summary>The distinct legacy cosine preset with the same mathematics as Sine.</summary>
    Cosine = 6,
    /// <summary>Seventh-order shoulders separated by an intermediate hold.</summary>
    Plateau = 7,
    /// <summary>A caller-supplied normalized transition.</summary>
    Custom = 8,
    /// <summary>Continuously normalized exponential.</summary>
    Exponential = 9,
    /// <summary>Quarter-circle transition with a singular derivative.</summary>
    Circular = 10,
    /// <summary>Cubic transition with adjustable overshoot.</summary>
    Back = 11,
    /// <summary>Continuously normalized damped cosine.</summary>
    Elastic = 12,
    /// <summary>Piecewise-quadratic transition with slope jumps.</summary>
    Bounce = 13,
    /// <summary>Symmetric cubic with zero endpoint slope.</summary>
    CubicSmoothstep = 14,
    /// <summary>Symmetric quintic with zero endpoint slope and curvature.</summary>
    QuinticSmootherstep = 15,
    /// <summary>Symmetric seventh-order transition with three zero endpoint derivatives.</summary>
    SmoothShoulder = 16
}
/// <summary>Placement of the transition acceleration along the normalized interval.</summary>
public enum EasingDirection
{
    /// <summary>Applies the forward easing branch.</summary>
    In,
    /// <summary>Applies the mirrored easing branch.</summary>
    Out,
    /// <summary>Applies paired entering and leaving branches.</summary>
    InOut
}

/// <summary>Normalized transitions. Sine and Cosine remain distinct presets with shared mathematics.</summary>
public sealed class EasingFunction : IScalarFunction
{
    internal KernelEasing Kernel { get; }
    /// <summary>Selected definition variant.</summary>
    public EasingKind Kind => (EasingKind)Kernel.Kind;
    /// <summary>Orientation of the easing transition.</summary>
    public EasingDirection Direction => (EasingDirection)Kernel.Direction;
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Kernel.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Kernel.Maximum;
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;
    internal (double Start, double End, double Value) PlateauParameters => Kernel.PlateauParameters;

    /// <summary>Selects a normalized transition and direction with optional plateau coordinates.</summary>
    public EasingFunction(EasingKind kind = EasingKind.Linear, EasingDirection direction = EasingDirection.In,
        double holdStart = 0.25, double holdEnd = 0.75, double holdValue = 0.5)
        : this(new KernelEasing((KernelEasingKind)kind, (KernelEasingDirection)direction, holdStart, holdEnd, holdValue)) { }

    private EasingFunction(KernelEasing kernel) => Kernel = kernel;

    /// <summary>Creates a continuously normalized exponential with rate in [0,64]. Zero is linear.</summary>
    public static EasingFunction Exponential(double rate = MathFunction.DefaultExponentialRate, EasingDirection direction = EasingDirection.In) =>
        new((KernelEasing)MathFunction.Exponential(rate, (MathEasingDirection)direction).Kernel);

    /// <summary>Creates a Back transition with overshoot coefficient in [0,64].</summary>
    public static EasingFunction Back(double overshoot = MathFunction.DefaultBackOvershoot, EasingDirection direction = EasingDirection.In) =>
        new((KernelEasing)MathFunction.Back(overshoot, (MathEasingDirection)direction).Kernel);

    /// <summary>Creates a normalized damped cosine with damping and period in [1/64,64] in normalized branch units.</summary>
    public static EasingFunction Elastic(double damping = MathFunction.DefaultExponentialRate, double period = MathFunction.DefaultElasticPeriod,
        EasingDirection direction = EasingDirection.Out) =>
        new((KernelEasing)MathFunction.Elastic(damping, period, (MathEasingDirection)direction).Kernel);

    /// <summary>Wraps caller-supplied normalized values and sided derivatives.</summary>
    public static EasingFunction Custom(Func<double, EvaluationSide, ScalarJet> function,
        EasingDirection direction = EasingDirection.In, IEnumerable<double>? breakpoints = null)
    {
        ArgumentNullException.ThrowIfNull(function, "evaluate");
        return new(KernelEasing.Custom((point, side) => function(point, (EvaluationSide)side).ToKernel(),
            (KernelEasingDirection)direction, breakpoints));
    }

    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));

    internal static ScalarJet SmoothShoulder(double x) => ScalarJet.FromKernel(KernelEasing.SmoothShoulder(x));
}

/// <summary>Normalized rise-hold-fall envelope: zero at both ends, one on the hold interval.</summary>
public sealed class RiseHoldFallEnvelope : IScalarFunction
{
    internal KernelEnvelope Kernel { get; }
    /// <summary>Normalized coordinate where the rising segment ends.</summary>
    public double RiseEnd => Kernel.RiseEnd;
    /// <summary>Normalized coordinate where the falling segment starts.</summary>
    public double FallStart => Kernel.FallStart;
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Kernel.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Kernel.Maximum;
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    /// <summary>Joins rising and falling transitions across a constant plateau.</summary>
    public RiseHoldFallEnvelope(double riseEnd = 0.25, double fallStart = 0.75) => Kernel = new(riseEnd, fallStart);

    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));
}
