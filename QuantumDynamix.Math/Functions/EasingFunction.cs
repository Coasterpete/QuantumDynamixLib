using System;
using System.Collections.Generic;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Functions;

public enum EasingKind { Linear, Quadratic, Cubic, Quartic, Quintic, Sine, Cosine, Plateau, Custom }
public enum EasingDirection { In, Out, InOut }

/// <summary>Normalized transitions. Sine and Cosine remain distinct presets with shared mathematics.</summary>
public sealed class EasingFunction : IScalarFunction
{
    internal KernelEasing Kernel { get; }
    public EasingKind Kind => (EasingKind)Kernel.Kind;
    public EasingDirection Direction => (EasingDirection)Kernel.Direction;
    public double Minimum => Kernel.Minimum;
    public double Maximum => Kernel.Maximum;
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;
    internal (double Start, double End, double Value) PlateauParameters => Kernel.PlateauParameters;

    public EasingFunction(EasingKind kind = EasingKind.Linear, EasingDirection direction = EasingDirection.In,
        double holdStart = 0.25, double holdEnd = 0.75, double holdValue = 0.5)
        : this(new KernelEasing((KernelEasingKind)kind, (KernelEasingDirection)direction, holdStart, holdEnd, holdValue)) { }

    private EasingFunction(KernelEasing kernel) => Kernel = kernel;

    public static EasingFunction Custom(Func<double, EvaluationSide, ScalarJet> function,
        EasingDirection direction = EasingDirection.In, IEnumerable<double>? breakpoints = null)
    {
        ArgumentNullException.ThrowIfNull(function, "evaluate");
        return new(KernelEasing.Custom((point, side) => function(point, (EvaluationSide)side).ToKernel(),
            (KernelEasingDirection)direction, breakpoints));
    }

    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));

    internal static ScalarJet SmoothShoulder(double x) => ScalarJet.FromKernel(KernelEasing.SmoothShoulder(x));
}

/// <summary>Normalized rise-hold-fall envelope: zero at both ends, one on the hold interval.</summary>
public sealed class RiseHoldFallEnvelope : IScalarFunction
{
    internal KernelEnvelope Kernel { get; }
    public double RiseEnd => Kernel.RiseEnd;
    public double FallStart => Kernel.FallStart;
    public double Minimum => Kernel.Minimum;
    public double Maximum => Kernel.Maximum;
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    public RiseHoldFallEnvelope(double riseEnd = 0.25, double fallStart = 0.75) => Kernel = new(riseEnd, fallStart);

    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));
}
