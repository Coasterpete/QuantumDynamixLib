using System;
using System.Collections.Generic;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Numerics;

public sealed class QuadratureSettings
{
    public double AbsoluteTolerance { get; }
    public double RelativeTolerance { get; }
    public int MaximumDepth { get; }
    public int MaximumEvaluations { get; }
    public QuadratureSettings(double absoluteTolerance = 1e-8, double relativeTolerance = 1e-10,
        int maximumDepth = 20, int maximumEvaluations = 100000)
    {
        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0 || !double.IsFinite(relativeTolerance)
            || relativeTolerance < 0 || relativeTolerance >= 1 || maximumDepth < 1 || maximumEvaluations < 15)
        { throw new ArgumentOutOfRangeException(nameof(absoluteTolerance), "Supply positive finite absolute tolerance and valid quadrature limits."); }
        AbsoluteTolerance = absoluteTolerance;
        RelativeTolerance = relativeTolerance;
        MaximumDepth = maximumDepth;
        MaximumEvaluations = maximumEvaluations;
    }
}

public readonly record struct QuadratureResult(double Value, double EstimatedAbsoluteError, int Evaluations, int Subintervals);

public sealed class NumericalConvergenceException : InvalidOperationException
{
    public int Iterations { get; }
    public double Residual { get; }
    internal (double Start, double End)? ParameterInterval { get; init; }
    internal (string Quantity, string Unit, double Limit)? ResidualBudget { get; init; }
    internal NumericalConvergenceException(string message, int iterations, double residual, Exception? inner = null) : base(message, inner)
    { Iterations = iterations; Residual = residual; }
}

/// <summary>Adaptive embedded 7/15 Gaussian-Kronrod quadrature with estimated errors.</summary>
public static class AdaptiveGaussKronrod
{
    internal static IEnumerable<(double Argument, double Weight)> WeightedNodes(double a, double b) =>
        GaussKronrod.WeightedNodes(a, b);

    public static QuadratureResult Integrate(Func<double, double> function, double minimum, double maximum,
        QuadratureSettings? settings = null) => Integrate(function, minimum, maximum, settings, null);

    internal static QuadratureResult Integrate(Func<double, double> function, double minimum, double maximum,
        QuadratureSettings? settings, List<QuadratureLeaf>? adaptiveLeaves)
    {
        ArgumentNullException.ThrowIfNull(function);
        Check.Finite(minimum, nameof(minimum));
        Check.Finite(maximum, nameof(maximum));
        if (minimum == maximum) { return new(0, 0, 0, 0); }
        if (minimum > maximum)
        {
            QuadratureResult reversed = Integrate(function, maximum, minimum, settings);
            return reversed with { Value = -reversed.Value };
        }
        Check.Interval(minimum, maximum);
        settings ??= new();
        try
        {
            Integral result = GaussKronrod.Integrate(function, minimum, maximum,
                new(settings.AbsoluteTolerance, settings.RelativeTolerance, settings.MaximumDepth, settings.MaximumEvaluations),
                adaptiveLeaves);
            return new(result.Value, result.EstimatedAbsoluteError, result.Evaluations, result.Subintervals);
        }
        catch (KernelConvergenceException ex)
        {
            throw new NumericalConvergenceException(ex.Message, ex.Iterations, ex.Residual)
            { ResidualBudget = ex.ResidualBudget };
        }
    }
}
