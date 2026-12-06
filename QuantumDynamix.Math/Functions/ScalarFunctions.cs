using System;
using System.Collections.Generic;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Functions;

/// <summary>Automatic reports only derivatives defined across a join; sided requests return limits.</summary>
public enum EvaluationSide { Automatic, Left, Right }

/// <summary>A value and up to three analytic derivatives with respect to the function's argument.</summary>
public readonly record struct ScalarJet
{
    private readonly double first;
    private readonly double second;
    private readonly double third;
    public double Value { get; }
    public int DerivativeOrder { get; }
    public double FirstDerivative => Derivative(1);
    public double SecondDerivative => Derivative(2);
    public double ThirdDerivative => Derivative(3);

    public ScalarJet(double value, double first = 0, double second = 0, double third = 0, int derivativeOrder = 3)
    {
        Check.Finite(value, nameof(value));
        Check.Finite(first, nameof(first));
        Check.Finite(second, nameof(second));
        Check.Finite(third, nameof(third));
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

    internal KernelJet ToKernel() => new(Value, first, second, third, DerivativeOrder);
    internal static ScalarJet FromKernel(KernelJet jet) =>
        new(jet.Value, jet.RawFirst, jet.RawSecond, jet.RawThird, jet.DerivativeOrder);

    internal ScalarJet Transform(double offset, double amplitude, double argumentScale) => new(
        offset + amplitude * Value, amplitude * argumentScale * first,
        amplitude * argumentScale * argumentScale * second,
        amplitude * argumentScale * argumentScale * argumentScale * third, DerivativeOrder);

    internal ScalarJet LimitOrder(int order) => new(Value, first, second, third, System.Math.Min(order, DerivativeOrder));
}

/// <summary>A pure scalar function. Breakpoints identify possible changes in derivative continuity.</summary>
public interface IScalarFunction
{
    double Minimum { get; }
    double Maximum { get; }
    IReadOnlyList<double> Breakpoints { get; }
    ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic);
}

/// <summary>Caller-defined mathematics; derivatives and sided limits are supplied by the caller.</summary>
public sealed class CustomFunction : IScalarFunction
{
    internal KernelCustomFunction Kernel { get; }
    public double Minimum => Kernel.Minimum;
    public double Maximum => Kernel.Maximum;
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    public CustomFunction(double minimum, double maximum, Func<double, EvaluationSide, ScalarJet> evaluate,
        IEnumerable<double>? breakpoints = null)
    {
        Check.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(evaluate);
        Kernel = new(minimum, maximum, (point, side) => evaluate(point, (EvaluationSide)side).ToKernel(), breakpoints);
    }

    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));
}

internal sealed class ScalarFunctionBridge(IScalarFunction function) : IKernelFunction
{
    internal IScalarFunction Source => function;

    internal static IKernelFunction Wrap(IScalarFunction function) => function switch
    {
        CustomFunction custom => custom.Kernel,
        EasingFunction easing => easing.Kernel,
        RiseHoldFallEnvelope envelope => envelope.Kernel,
        ScalarFunction scalar => scalar.Kernel,
        Timelines.FunctionSegment segment => segment.Kernel,
        Timelines.ScalarTimeline timeline => timeline.Kernel,
        _ => new ScalarFunctionBridge(function)
    };

    public double Minimum => function.Minimum;
    public double Maximum => function.Maximum;
    public IReadOnlyList<double> Breakpoints => function.Breakpoints;
    public KernelJet Evaluate(double argument, KernelSide side) => function.Evaluate(argument, (EvaluationSide)side).ToKernel();
}

internal static class Check
{
    internal static void Finite(double value, string name) => ScalarCheck.Finite(value, name);
    internal static void Interval(double minimum, double maximum) => ScalarCheck.Interval(minimum, maximum);
    internal static void Argument(double value, double minimum, double maximum, EvaluationSide side) =>
        ScalarCheck.Argument(value, minimum, maximum, (KernelSide)side);
    internal static bool Near(double a, double b, double tolerance) => ScalarCheck.Near(a, b, tolerance);
    internal static int Continuity(ScalarJet a, ScalarJet b, double tolerance = 1e-10) =>
        ScalarCheck.Continuity(a.ToKernel(), b.ToKernel(), tolerance);
}
