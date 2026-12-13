using System;
using System.Collections.Generic;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Functions;

/// <summary>Automatic reports only derivatives defined across a join; sided requests return limits.</summary>
public enum EvaluationSide
{
    /// <summary>Uses the common available derivative order at a join.</summary>
    Automatic,
    /// <summary>Component along the local left axis.</summary>
    Left,
    /// <summary>Requests the limit from larger arguments.</summary>
    Right
}

/// <summary>A value and up to three analytic derivatives with respect to the function's argument.</summary>
public readonly record struct ScalarJet
{
    private readonly double first;
    private readonly double second;
    private readonly double third;
    /// <summary>Scalar value at the specified coordinate in the channel units.</summary>
    public double Value { get; }
    /// <summary>Highest available derivative order, with zero denoting the value.</summary>
    public int DerivativeOrder { get; }
    /// <summary>First derivative with respect to the independent variable, if available.</summary>
    public double FirstDerivative => Derivative(1);
    /// <summary>Second derivative with respect to the independent variable, if available.</summary>
    public double SecondDerivative => Derivative(2);
    /// <summary>Third derivative with respect to the independent variable, if available.</summary>
    public double ThirdDerivative => Derivative(3);

    /// <summary>Stores a finite scalar and its available derivatives through order zero to three.</summary>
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

    /// <summary>Returns the requested derivative, or the value at order zero. An unavailable order fails.</summary>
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
    /// <summary>Lower endpoint of the independent variable.</summary>
    double Minimum { get; }
    /// <summary>Upper endpoint of the independent variable.</summary>
    double Maximum { get; }
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    IReadOnlyList<double> Breakpoints { get; }
    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
    ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic);
}

/// <summary>Caller-defined mathematics; derivatives and sided limits are supplied by the caller.</summary>
public sealed class CustomFunction : IScalarFunction
{
    internal KernelCustomFunction Kernel { get; }
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Kernel.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Kernel.Maximum;
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    /// <summary>Binds a pure sided evaluator to a finite interval and declared breakpoints.</summary>
    public CustomFunction(double minimum, double maximum, Func<double, EvaluationSide, ScalarJet> evaluate,
        IEnumerable<double>? breakpoints = null)
    {
        Check.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(evaluate);
        Kernel = new(minimum, maximum, (point, side) => evaluate(point, (EvaluationSide)side).ToKernel(), breakpoints);
    }

    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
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
