using System;
using System.Collections.Generic;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Numerics;

/// <summary>Adaptive integration tolerances and finite subdivision limits.</summary>
public sealed class QuadratureSettings
{
    /// <summary>Absolute error target in integral units.</summary>
    public double AbsoluteTolerance { get; }
    /// <summary>Dimensionless error target relative to the integral magnitude.</summary>
    public double RelativeTolerance { get; }
    /// <summary>Subdivision depth limit per branch.</summary>
    public int MaximumDepth { get; }
    /// <summary>Upper limit on function evaluations.</summary>
    public int MaximumEvaluations { get; }
    /// <summary>Sets absolute and relative error targets with bounded depth and evaluation count.</summary>
    public QuadratureSettings(double absoluteTolerance = 1e-8, double relativeTolerance = 1e-10,
        int maximumDepth = 20, int maximumEvaluations = 100000)
    {
        Validate(absoluteTolerance, relativeTolerance, maximumDepth, maximumEvaluations);
        AbsoluteTolerance = absoluteTolerance;
        RelativeTolerance = relativeTolerance;
        MaximumDepth = maximumDepth;
        MaximumEvaluations = maximumEvaluations;
    }

    internal QuadratureLimits Limits => new(AbsoluteTolerance, RelativeTolerance, MaximumDepth, MaximumEvaluations);

    internal QuadratureLimits WithTolerances(double absoluteTolerance, double relativeTolerance)
    {
        Validate(absoluteTolerance, relativeTolerance, MaximumDepth, MaximumEvaluations);
        return new(absoluteTolerance, relativeTolerance, MaximumDepth, MaximumEvaluations);
    }

    private static void Validate(double absoluteTolerance, double relativeTolerance, int maximumDepth, int maximumEvaluations)
    {
        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0 || !double.IsFinite(relativeTolerance)
            || relativeTolerance < 0 || relativeTolerance >= 1 || maximumDepth < 1 || maximumEvaluations < 15)
        { throw new ArgumentOutOfRangeException(nameof(absoluteTolerance), "Supply positive finite absolute tolerance and valid quadrature limits."); }
    }
}

/// <summary>Integral and estimated numerical error with the work performed.</summary>
/// <param name="Value">Signed integral in integrand units times argument units.</param>
/// <param name="EstimatedAbsoluteError">Estimated absolute discrepancy in output units. This is not a rigorous enclosure.</param>
/// <param name="Evaluations">Number of integrand evaluations.</param>
/// <param name="Subintervals">Number of final integration panels.</param>
public readonly record struct QuadratureResult(double Value, double EstimatedAbsoluteError, int Evaluations, int Subintervals);

/// <summary>The requested numerical tolerance could not be reached within the solver limits.</summary>
public sealed class NumericalConvergenceException : InvalidOperationException
{
    /// <summary>Number of iterations performed.</summary>
    public int Iterations { get; }
    /// <summary>Stage-specific numerical discrepancy in the units of the failed check.</summary>
    public double Residual { get; }
    internal (double Start, double End)? ParameterInterval { get; init; }
    internal (string Quantity, string Unit, double Limit)? ResidualBudget { get; init; }
    internal NumericalConvergenceException(string message, int iterations, double residual, Exception? inner = null) : base(message, inner)
    { Iterations = iterations; Residual = residual; }
}

/// <summary>Adaptive embedded 7/15 Gaussian-Kronrod quadrature with estimated errors.</summary>
public static class AdaptiveGaussKronrod
{
    private static readonly QuadratureLimits DefaultLimits = new QuadratureSettings().Limits;

    internal static IEnumerable<(double Argument, double Weight)> WeightedNodes(double a, double b) =>
        GaussKronrod.WeightedNodes(a, b);

    /// <summary>Integrates the supplied scalar function using adaptive Gaussâ€“Kronrod panels. Exhausting the limits raises a convergence exception.</summary>
    public static QuadratureResult Integrate(Func<double, double> function, double minimum, double maximum,
        QuadratureSettings? settings = null) => Integrate(function, minimum, maximum, settings, null);

    internal static QuadratureResult Integrate(Func<double, double> function, double minimum, double maximum,
        QuadratureSettings? settings, List<QuadratureLeaf>? adaptiveLeaves) =>
        Integrate(function, minimum, maximum, settings?.Limits ?? DefaultLimits, adaptiveLeaves);

    internal static QuadratureResult Integrate(Func<double, double> function, double minimum, double maximum,
        QuadratureLimits limits, List<QuadratureLeaf>? adaptiveLeaves = null)
    {
        ArgumentNullException.ThrowIfNull(function);
        Check.Finite(minimum, nameof(minimum));
        Check.Finite(maximum, nameof(maximum));
        if (minimum == maximum) { return new(0, 0, 0, 0); }
        if (minimum > maximum)
        {
            QuadratureResult reversed = Integrate(function, maximum, minimum, limits);
            return reversed with { Value = -reversed.Value };
        }
        Check.Interval(minimum, maximum);
        try
        {
            Integral result = GaussKronrod.Integrate(function, minimum, maximum, limits, adaptiveLeaves);
            return new(result.Value, result.EstimatedAbsoluteError, result.Evaluations, result.Subintervals);
        }
        catch (KernelConvergenceException ex)
        {
            throw new NumericalConvergenceException(ex.Message, ex.Iterations, ex.Residual)
            { ResidualBudget = ex.ResidualBudget };
        }
    }
}
