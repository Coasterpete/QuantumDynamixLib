using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Geometry;

/// <summary>Cached parameter and cumulative length.</summary>
/// <param name="Parameter">Independent spline parameter, distinct from station.</param>
/// <param name="Station">Cumulative distance from the origin in the path length units.</param>
public readonly record struct ArcLengthNode(double Parameter, double Station);
/// <summary>Parameter recovered from distance, with numerical residual and iteration count.</summary>
/// <param name="Parameter">Independent spline parameter, distinct from station.</param>
/// <param name="StationResidual">Station inversion discrepancy in path length units.</param>
/// <param name="EstimatedLengthError">Estimated integration error in path length units.</param>
/// <param name="Iterations">Number of iterations performed.</param>
public readonly record struct ArcLengthInversion(double Parameter, double StationResidual, double EstimatedLengthError, int Iterations);

/// <summary>Immutable cumulative arc-length map. Zero-length spans and possible value jumps are rejected.
/// Cached values and partial integrals share the requested absolute/relative length budget.</summary>
/// <remarks>Linear spans use projective station fractions. Higher degrees use estimated quadrature
/// errors after conditioning the rational denominator. A representable length need not have a
/// representable inverse parameter within the requested station tolerance.</remarks>
public sealed class ArcLengthMap
{
    private readonly double[] parameters;
    private readonly double[] stations;
    private readonly double[] errors;
    private readonly Func<double, double> speed;
    private readonly SeedPanel?[]? seeds;
    /// <summary>Spline associated with this result.</summary>
    public SplineCurve3d Curve { get; }
    /// <summary>Numerical settings used for the calculation.</summary>
    public QuadratureSettings Settings { get; }
    /// <summary>Total integrated length in curve coordinate units.</summary>
    public double Length => stations[^1];
    /// <summary>Quadrature evidence accumulated during map construction.</summary>
    public QuadratureResult Integration { get; }
    /// <summary>Cached samples in increasing coordinate order.</summary>
    public IReadOnlyList<ArcLengthNode> Nodes { get; }

    /// <summary>Integrates the source curve and rejects unresolved or zero-length spans.</summary>
    public ArcLengthMap(SplineCurve3d curve, QuadratureSettings? settings = null) : this(curve, settings, false) { }

    internal ArcLengthMap(SplineCurve3d curve, QuadratureSettings? settings, bool prepareSeeds)
    {
        ArgumentNullException.ThrowIfNull(curve);
        Curve = curve;
        speed = x => Curve.EvaluateTangentJet(x, EvaluationSide.Right).FirstDerivative.Length;
        Settings = settings ?? new();
        if (curve.Definition.Breakpoints.Any(x => curve.Definition.ContinuityAt(x) < 0))
        { throw new ArgumentException("Arc length requires a continuous curve definition.", nameof(curve)); }
        parameters = curve.Definition.Breakpoints.Prepend(curve.Minimum).Append(curve.Maximum).ToArray();
        stations = new double[parameters.Length];
        errors = new double[parameters.Length];
        List<QuadratureLeaf>? leaves = prepareSeeds ? new() : null;
        seeds = prepareSeeds ? new SeedPanel?[parameters.Length - 1] : null;
        int evaluations = 0;
        int subintervals = 0;
        for (int i = 1; i < parameters.Length; i++)
        {
            double a = parameters[i - 1];
            double b = parameters[i];
            leaves?.Clear();
            QuadratureResult result = IntegrateSpan(a, b, leaves);
            stations[i] = stations[i - 1] + result.Value;
            errors[i] = errors[i - 1] + result.EstimatedAbsoluteError;
            if (!double.IsFinite(stations[i]) || !(stations[i] > stations[i - 1]))
            {
                throw new ArgumentException(FormattableString.Invariant(
                    $"Arc-length integration cannot advance the cumulative station over spline parameters [{a:R}, {b:R}]. The integrated span length is {result.Value:R} m after {result.Subintervals} quadrature subintervals."),
                    nameof(curve));
            }
            if (leaves is { Count: > 1 })
            {
                seeds![i - 1] = SeedPanel.Create(leaves, stations[i - 1], stations[i]);
            }
            evaluations = checked(evaluations + result.Evaluations);
            subintervals = checked(subintervals + result.Subintervals);
        }
        Integration = new(Length, errors[^1], evaluations, subintervals);
        Nodes = Array.AsReadOnly(parameters.Select((p, i) => new ArcLengthNode(p, stations[i])).ToArray());
    }

    /// <summary>Evaluates cumulative length at the supplied curve parameter.</summary>
    public double StationAt(double parameter) => StationAndErrorAt(parameter).Station;

    internal (double Station, double EstimatedError) StationAndErrorAt(double parameter)
    {
        Check.Argument(parameter, Curve.Minimum, Curve.Maximum, EvaluationSide.Automatic);
        int exact = Array.BinarySearch(parameters, parameter);
        if (exact >= 0) { return (stations[exact], errors[exact]); }
        int lower = ~exact - 1;
        QuadratureResult partial = IntegrateSpan(parameters[lower], parameter);
        return (stations[lower] + partial.Value, errors[lower] + partial.EstimatedAbsoluteError);
    }

    /// <summary>Finds the curve parameter for a cumulative length. An unresolved parameter or exhausted budget raises an exception.</summary>
    public ArcLengthInversion Invert(double station, int maximumIterations = 64)
    {
        Check.Argument(station, 0, Length, EvaluationSide.Automatic);
        if (maximumIterations < 1) { throw new ArgumentOutOfRangeException(nameof(maximumIterations)); }
        int exact = Array.BinarySearch(stations, station);
        return Invert(station, maximumIterations, exact);
    }

    internal ArcLengthInversion InvertSeeded(double station, out bool usedSeed, int maximumIterations = 64)
    {
        Check.Argument(station, 0, Length, EvaluationSide.Automatic);
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumIterations, 1);
        int exact = Array.BinarySearch(stations, station);
        if (exact < 0 && seeds?[~exact - 1] is SeedPanel seed)
        {
            double start = seed.Estimate(station);
            int lower = ~exact - 1;
            if (start > parameters[lower] && start < parameters[lower + 1])
            {
                try
                {
                    ArcLengthInversion result = Invert(station, maximumIterations, exact, start);
                    usedSeed = true;
                    return result;
                }
                catch (Exception ex) when (ex is NumericalConvergenceException or ArithmeticException or ArgumentOutOfRangeException)
                {
                    // The original bracket and iteration budget are restored on an unsuccessful speculative solve.
                }
            }
        }
        usedSeed = false;
        return Invert(station, maximumIterations, exact);
    }

    // Produces reusable parameters and error estimates for subsequent geometry evaluation.
    // The cursor handles nearby stations, and the binary search handles jumps or reversals.
    internal void InvertBatch(ReadOnlySpan<double> input, Span<ArcLengthInversion> destination)
    {
        if (destination.Length < input.Length) { throw new ArgumentException("The inversion buffer is too short.", nameof(destination)); }
        int lower = 0;
        for (int i = 0; i < input.Length; i++)
        {
            double station = input[i];
            Check.Argument(station, 0, Length, EvaluationSide.Automatic);
            int exact = FindStation(station, lower);
            lower = exact >= 0 ? exact : ~exact - 1;
            destination[i] = Invert(station, 64, exact);
        }
    }

    private int FindStation(double station, int lower)
    {
        if (station >= stations[lower])
        {
            // Limit the cursor walk so sparse ordered queries retain logarithmic search.
            int last = System.Math.Min(stations.Length - 1, lower + 4);
            for (int i = lower; i <= last; i++)
            {
                if (station == stations[i]) { return i; }
                if (station < stations[i]) { return ~i; }
            }
        }
        return Array.BinarySearch(stations, station);
    }

    private ArcLengthInversion Invert(double station, int maximumIterations, int exact, double? initial = null)
    {
        if (exact >= 0) { return new(parameters[exact], 0, errors[exact], 0); }
        double tolerance = Settings.AbsoluteTolerance + Settings.RelativeTolerance * Length;
        int index = ~exact - 1;
        double low = parameters[index];
        double high = parameters[index + 1];
        double fraction = (station - stations[index]) / (stations[index + 1] - stations[index]);
        if (Curve.Definition.Degree == 1)
        {
            int first = Curve.Definition.FirstActive(low, EvaluationSide.Right);
            double left = Curve.Definition.Weights[first], right = Curve.Definition.Weights[first + 1];
            double scale = System.Math.Max(left, right);
            double numerator = fraction * (left / scale);
            fraction = numerator / (numerator + (1 - fraction) * (right / scale));
        }
        double parameter = initial ?? low + (high - low) * fraction;
        Inversion inversion = BracketedInversion.Solve(low, high, parameter, tolerance, maximumIterations,
            (Map: this, Index: index, Station: station), static (query, x) =>
            {
                ArcLengthMap map = query.Map;
                int i = query.Index;
                QuadratureResult partial = map.IntegrateSpan(map.parameters[i], x);
                return (map.stations[i] + partial.Value - query.Station, map.errors[i] + partial.EstimatedAbsoluteError);
            }, static (query, x) => query.Map.speed(x));
        if (inversion.Converged)
        {
            return new(inversion.Parameter, inversion.Residual, inversion.EstimatedError, inversion.Iterations);
        }

        double combinedError = System.Math.Abs(inversion.Residual) + inversion.EstimatedError;
        throw new NumericalConvergenceException(FormattableString.Invariant(
            $"Arc-length inversion for station {station:R} m failed after {inversion.Iterations} iterations. The spline parameter bracket is [{inversion.Low:R}, {inversion.High:R}]. The absolute station residual plus estimated length error is {combinedError:R} m against a limit of {tolerance:R} m."),
            inversion.Iterations, combinedError)
        {
            ParameterInterval = (inversion.Low, inversion.High),
            ResidualBudget = ("Absolute station residual plus arc-length error estimate", "m", tolerance)
        };
    }

    private QuadratureResult IntegrateSpan(double a, double b, List<QuadratureLeaf>? adaptiveLeaves = null)
    {
        if (a == b) { return new(0, 0, 0, 0); }
        double fraction = (b - a) / (Curve.Maximum - Curve.Minimum);
        var local = Settings.WithTolerances(System.Math.Max(double.Epsilon, Settings.AbsoluteTolerance * fraction / 4),
            Settings.RelativeTolerance / 4);
        try { return CurveLengthIntegration.Integrate(Curve, a, b, speed, local, adaptiveLeaves); }
        catch (NumericalConvergenceException ex)
        {
            double? tolerance = ex.ResidualBudget?.Limit;
            string limit = tolerance is double value ? FormattableString.Invariant($" against a limit of {value:R} m") : "";
            throw new NumericalConvergenceException(FormattableString.Invariant(
                $"Arc-length integration failed with an estimated length error of {ex.Residual:R} m{limit}. {ex.Message}"),
                ex.Iterations, ex.Residual, ex)
            {
                ParameterInterval = (a, b),
                ResidualBudget = tolerance.HasValue ? ("Arc-length quadrature error estimate", "m", tolerance.Value) : null
            };
        }
        catch (ArithmeticException ex)
        {
            throw new ArithmeticException(FormattableString.Invariant(
                $"Arc-length integration failed over spline parameters [{a:R}, {b:R}]. {ex.Message}"), ex);
        }
    }

    private sealed class SeedPanel(double[] parameters, double[] stations)
    {
        internal static SeedPanel? Create(List<QuadratureLeaf> leaves, double first, double last)
        {
            var parameters = new double[leaves.Count + 1];
            var stations = new double[parameters.Length];
            parameters[0] = leaves[0].Start;
            stations[0] = first;
            for (int i = 0; i < leaves.Count; i++)
            {
                QuadratureLeaf leaf = leaves[i];
                double next = i + 1 == leaves.Count ? last : stations[i] + leaf.Value;
                if (leaf.Start != parameters[i] || !(leaf.End > leaf.Start) || !(next > stations[i])
                    || !double.IsFinite(next))
                { return null; }
                parameters[i + 1] = leaf.End;
                stations[i + 1] = next;
            }
            return new(parameters, stations);
        }

        internal double Estimate(double station)
        {
            int exact = Array.BinarySearch(stations, station);
            if (exact >= 0) { return parameters[exact]; }
            int upper = ~exact;
            double fraction = (station - stations[upper - 1]) / (stations[upper] - stations[upper - 1]);
            return parameters[upper - 1] + (parameters[upper] - parameters[upper - 1]) * fraction;
        }
    }
}
