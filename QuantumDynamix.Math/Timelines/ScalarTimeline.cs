using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Timelines;

/// <summary>The independent variable, in seconds or metres. Output units belong to the bound property.</summary>
public enum ProfileDomain { Time, Distance }
public enum BoundaryPolicy { Reject, Hold, Zero, Repeat }
public readonly record struct TimelineKeyframe(double Coordinate, double Value);
public readonly record struct ContinuityDiagnostic(double Coordinate, int ContinuousDerivativeOrder);

/// <summary>Maps a normalized function into a physical interval and scales its value and derivatives.</summary>
public sealed class FunctionSegment : IScalarFunction
{
    internal KernelSegment Kernel { get; }
    public double Minimum => Kernel.Minimum;
    public double Maximum => Kernel.Maximum;
    public double Offset => Kernel.Offset;
    public double Scale => Kernel.Scale;
    public IScalarFunction Function { get; }
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

    public FunctionSegment(double minimum, double maximum, IScalarFunction function, double scale = 1, double offset = 0)
    {
        Check.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(function);
        Function = function;
        Kernel = new(minimum, maximum, ScalarFunctionBridge.Wrap(function), scale, offset);
    }

    public static FunctionSegment Transition(double minimum, double maximum, double from, double to, IScalarFunction? easing = null)
    {
        Check.Finite(from, nameof(from));
        Check.Finite(to, nameof(to));
        easing ??= new EasingFunction();
        if (!Check.Near(easing.Evaluate(0).Value, 0, 1e-12) || !Check.Near(easing.Evaluate(1).Value, 1, 1e-12))
        { throw new ArgumentException("Transition easing must run from zero to one.", nameof(easing)); }
        return new(minimum, maximum, easing, to - from, from);
    }

    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));
}

/// <summary>Immutable, contiguous piecewise scalar mathematics; no integration, clocks, or physical state.</summary>
public sealed class ScalarTimeline : IScalarFunction
{
    internal KernelTimeline Kernel { get; }
    public ProfileDomain Domain { get; }
    public BoundaryPolicy Boundary => (BoundaryPolicy)Kernel.Boundary;
    public bool AllowsDiscontinuities => Kernel.AllowsDiscontinuities;
    public double ContinuityTolerance => Kernel.ContinuityTolerance;
    public double Minimum => Kernel.Minimum;
    public double Maximum => Kernel.Maximum;
    public IReadOnlyList<IScalarFunction> Segments { get; }
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;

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

    public static ScalarTimeline FromKeyframes(ProfileDomain domain, IEnumerable<TimelineKeyframe> keyframes,
        BoundaryPolicy boundary = BoundaryPolicy.Reject, IScalarFunction? easing = null)
    {
        ArgumentNullException.ThrowIfNull(keyframes);
        TimelineKeyframe[] keys = keyframes.ToArray();
        if (keys.Length < 2) { throw new ArgumentException("Supply at least two keyframes.", nameof(keyframes)); }
        return new(domain, keys.Zip(keys.Skip(1), (a, b) => FunctionSegment.Transition(a.Coordinate, b.Coordinate, a.Value, b.Value, easing)), boundary);
    }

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
