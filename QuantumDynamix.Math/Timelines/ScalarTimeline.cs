using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Timelines;

/// <summary>The independent variable, in seconds or metres. Output units belong to the bound property.</summary>
public enum ProfileDomain
{
    /// <summary>Elapsed time in seconds.</summary>
    Time,
    /// <summary>Distance in metres.</summary>
    Distance
}
/// <summary>Evaluation rule for arguments outside the authored interval.</summary>
public enum BoundaryPolicy
{
    /// <summary>Refuses out-of-domain arguments.</summary>
    Reject,
    /// <summary>Extends the endpoint value.</summary>
    Hold,
    /// <summary>Returns zero beyond the authored domain.</summary>
    Zero,
    /// <summary>Wraps arguments by the authored period.</summary>
    Repeat
}
/// <summary>One coordinate and its scalar channel value.</summary>
/// <param name="Coordinate">Independent coordinate in the timeline domain.</param>
/// <param name="Value">Scalar value at the specified coordinate in the channel units.</param>
public readonly record struct TimelineKeyframe(double Coordinate, double Value);
/// <summary>Sided derivative agreement at a segment boundary.</summary>
/// <param name="Coordinate">Independent coordinate in the timeline domain.</param>
/// <param name="ContinuousDerivativeOrder">Highest derivative order shared across the join.</param>
public readonly record struct ContinuityDiagnostic(double Coordinate, int ContinuousDerivativeOrder);

/// <summary>Maps a normalized function into a physical interval and scales its value and derivatives.</summary>
public sealed class FunctionSegment : IScalarFunction
{
    internal KernelSegment Kernel { get; }
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Kernel.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Kernel.Maximum;
    /// <summary>Additive shift in output units.</summary>
    public double Offset => Kernel.Offset;
    /// <summary>Multiplier applied to the normalized function.</summary>
    public double Scale => Kernel.Scale;
    /// <summary>Underlying normalized scalar function.</summary>
    public IScalarFunction Function { get; }
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    /// <summary>Scales a normalized function over a finite interval and shifts its output.</summary>
    public FunctionSegment(double minimum, double maximum, IScalarFunction function, double scale = 1, double offset = 0)
    {
        Check.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(function);
        Function = function;
        Kernel = new(minimum, maximum, ScalarFunctionBridge.Wrap(function), scale, offset);
    }

    /// <summary>Maps a zero-to-one easing function between the specified endpoint values.</summary>
    public static FunctionSegment Transition(double minimum, double maximum, double from, double to, IScalarFunction? easing = null)
    {
        Check.Finite(from, nameof(from));
        Check.Finite(to, nameof(to));
        easing ??= new EasingFunction();
        if (!Check.Near(easing.Evaluate(0).Value, 0, 1e-12) || !Check.Near(easing.Evaluate(1).Value, 1, 1e-12))
        { throw new ArgumentException("Transition easing must run from zero to one.", nameof(easing)); }
        return new(minimum, maximum, easing, to - from, from);
    }

    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));
}

/// <summary>Immutable, contiguous piecewise scalar mathematics; no integration, clocks, or physical state.</summary>
public sealed class ScalarTimeline : IScalarFunction
{
    internal KernelTimeline Kernel { get; }
    /// <summary>Independent coordinate in seconds or metres.</summary>
    public ProfileDomain Domain { get; }
    /// <summary>Out-of-range evaluation policy.</summary>
    public BoundaryPolicy Boundary => (BoundaryPolicy)Kernel.Boundary;
    /// <summary>Whether the timeline admits value jumps.</summary>
    public bool AllowsDiscontinuities => Kernel.AllowsDiscontinuities;
    /// <summary>Numerical comparison threshold for continuity checks.</summary>
    public double ContinuityTolerance => Kernel.ContinuityTolerance;
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Kernel.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Kernel.Maximum;
    /// <summary>Ordered pieces of the scalar timeline.</summary>
    public IReadOnlyList<IScalarFunction> Segments { get; }
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    /// <summary>Joins ordered segments under the supplied boundary and continuity policies.</summary>
    public ScalarTimeline(ProfileDomain domain, IEnumerable<IScalarFunction> segments, BoundaryPolicy boundary = BoundaryPolicy.Reject,
        bool allowDiscontinuities = false, double continuityTolerance = 1e-10)
    {
        ArgumentNullException.ThrowIfNull(segments);
        if (!Enum.IsDefined(domain) || !Enum.IsDefined(boundary)) { throw new ArgumentOutOfRangeException(nameof(domain)); }
        if (!double.IsFinite(continuityTolerance) || continuityTolerance < 0) { throw new ArgumentOutOfRangeException(nameof(continuityTolerance)); }
        IScalarFunction[] copy = segments.ToArray();
        if (copy.Length == 0 || copy.Any(s => s is null)) { throw new ArgumentException("Supply at least one non-null segment.", nameof(segments)); }
        Domain = domain;
        Segments = Array.AsReadOnly(copy);
        Kernel = new(copy.Select(ScalarFunctionBridge.Wrap), (KernelBoundary)boundary, allowDiscontinuities, continuityTolerance);
    }

    /// <summary>Builds contiguous transitions from ordered keyframes in the supplied domain.</summary>
    public static ScalarTimeline FromKeyframes(ProfileDomain domain, IEnumerable<TimelineKeyframe> keyframes,
        BoundaryPolicy boundary = BoundaryPolicy.Reject, IScalarFunction? easing = null)
    {
        ArgumentNullException.ThrowIfNull(keyframes);
        TimelineKeyframe[] keys = keyframes.ToArray();
        if (keys.Length < 2) { throw new ArgumentException("Supply at least two keyframes.", nameof(keyframes)); }
        return new(domain, keys.Zip(keys.Skip(1), (a, b) => FunctionSegment.Transition(a.Coordinate, b.Coordinate, a.Value, b.Value, easing)), boundary);
    }

    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));

    /// <summary>Returns only joins that fail the requested order. -1 means the values jump.</summary>
    public IReadOnlyList<ContinuityDiagnostic> ValidateContinuity(int requiredOrder) => Array.AsReadOnly(
        Kernel.ValidateContinuity(requiredOrder).Select(d => new ContinuityDiagnostic(d.Coordinate, d.ContinuousDerivativeOrder)).ToArray());

    /// <summary>Stateless time-origin evaluation, safe for repeated solver trial evaluations.</summary>
    public ScalarJet EvaluateAtTime(double simulationTime, double originTime, EvaluationSide side = EvaluationSide.Automatic)
    {
        if (Domain != ProfileDomain.Time) { throw new InvalidOperationException("This profile is distance based."); }
        Check.Finite(simulationTime, nameof(simulationTime));
        Check.Finite(originTime, nameof(originTime));
        return Evaluate(simulationTime - originTime, side);
    }
}
