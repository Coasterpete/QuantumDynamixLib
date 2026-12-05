using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines.Curves;

/// <summary>Positional tolerance and resource limits for an approximate edit.</summary>
/// <param name="AbsoluteTolerance">Maximum same-parameter error, in metres for spatial curves and value units for scalar curves.</param>
/// <param name="MaximumWork">Maximum charged coefficient, fitting, and verification work.</param>
/// <param name="MaximumSubdivisionDepth">Maximum dyadic subdivision depth per Bézier span, from zero to 48.</param>
public readonly record struct SplineEditSettings(double AbsoluteTolerance, int MaximumWork = 1_000_000,
    int MaximumSubdivisionDepth = 18);

/// <summary>Outcome of a tolerance-controlled spline edit.</summary>
public enum SplineEditStatus
{
    /// <summary>All spans were proved to satisfy the requested tolerance.</summary>
    Accepted,
    /// <summary>A witnessed deviation was proved to exceed the tolerance.</summary>
    ToleranceExceeded,
    /// <summary>Available subdivision failed to decide the tolerance.</summary>
    ToleranceUnresolved,
    /// <summary>The requested work budget was used or the next stage could not fit.</summary>
    WorkLimit,
    /// <summary>The caller cancelled the edit.</summary>
    Cancelled,
    /// <summary>A candidate or error bound could not be represented reliably.</summary>
    NumericalFailure
}

/// <summary>Numerical evidence for an approximate edit.</summary>
/// <param name="Status">The overall acceptance status.</param>
/// <param name="ConservativeUpperBound">Certified upper bound over the whole domain, available on acceptance.</param>
/// <param name="LargestObservedDeviation">Largest evaluated deviation observed so far, when available.</param>
/// <param name="WitnessParameter">Parameter of the largest observed deviation, when available.</param>
/// <param name="UnresolvedInterval">A parameter interval still requiring resolution, if any.</param>
/// <param name="WorkUsed">Charged work before termination.</param>
/// <param name="Message">Human-readable diagnostic.</param>
/// <param name="WitnessSide">The limit at a repeated knot used by the reported witness.</param>
/// <param name="UnresolvedIntervalUpperBound">Conservative bound over the unresolved interval, when one was computed.</param>
public sealed record SplineEditDiagnostics(SplineEditStatus Status, double? ConservativeUpperBound,
    double? LargestObservedDeviation, double? WitnessParameter, (double Minimum, double Maximum)? UnresolvedInterval,
    int WorkUsed, string Message, Math.Functions.EvaluationSide WitnessSide = Math.Functions.EvaluationSide.Automatic,
    double? UnresolvedIntervalUpperBound = null);

/// <summary>Result of a tolerance-controlled edit to an immutable curve.</summary>
/// <typeparam name="TCurve">The scalar or spatial curve type.</typeparam>
/// <param name="Curve">The accepted candidate, or null if acceptance was not established.</param>
/// <param name="Diagnostics">Verification results and work usage.</param>
public sealed record SplineEditResult<TCurve>(TCurve? Curve, SplineEditDiagnostics Diagnostics) where TCurve : class;

public static partial class SplineCurveEditing
{
    /// <summary>Attempts to remove one copy of an existing interior knot from an open spatial curve.</summary>
    public static SplineEditResult<SplineCurve3d> TryRemoveKnot(SplineCurve3d curve, double parameter,
        SplineEditSettings settings, CancellationToken cancellationToken = default) =>
        Remove(Source(curve), parameter, settings, cancellationToken, candidate => candidate.Spatial());

    /// <summary>Attempts to remove one copy of an existing interior knot from an open scalar spline.</summary>
    public static SplineEditResult<ScalarSpline> TryRemoveKnot(ScalarSpline curve, double parameter,
        SplineEditSettings settings, CancellationToken cancellationToken = default) =>
        Remove(Source(curve), parameter, settings, cancellationToken, candidate => candidate.Scalar());

    /// <summary>Attempts to lower an open spatial curve by one degree, using a rank-checked homogeneous fit.</summary>
    public static SplineEditResult<SplineCurve3d> TryReduceDegree(SplineCurve3d curve, SplineEditSettings settings,
        CancellationToken cancellationToken = default) =>
        Reduce(Source(curve), settings, cancellationToken, candidate => candidate.Spatial());

    /// <summary>Attempts to lower an open scalar spline by one degree, using a rank-checked homogeneous fit.</summary>
    public static SplineEditResult<ScalarSpline> TryReduceDegree(ScalarSpline curve, SplineEditSettings settings,
        CancellationToken cancellationToken = default) =>
        Reduce(Source(curve), settings, cancellationToken, candidate => candidate.Scalar());

    private static SplineEditResult<T> Remove<T>(CurveSource curve, double parameter, SplineEditSettings settings,
        CancellationToken token, Func<CurveSource, T> materialize) where T : class
    {
        CheckOpen(curve.Definition);
        CheckInterior(curve.Definition, parameter);
        if (!curve.Definition.Knots.Contains(parameter))
        { throw new ArgumentException("There is no knot at the specified parameter.", nameof(parameter)); }
        return Attempt(curve, settings, token, materialize, work =>
        {
            work.Charge((long)curve.Definition.Knots.Count * (2L * curve.Definition.Degree + 4));
            var origin = curve.EditOrigin();
            var original = SplineEditing.Restrict(curve.Net(origin), curve.Definition.Minimum, curve.Definition.Maximum, HomogeneousPoint.Blend);
            return CurveSource.FromNet(SplineEditing.Remove(original, parameter, HomogeneousPoint.Solve), origin: origin);
        });
    }

    private static SplineEditResult<T> Reduce<T>(CurveSource curve, SplineEditSettings settings, CancellationToken token,
        Func<CurveSource, T> materialize) where T : class
    {
        CheckOpen(curve.Definition);
        if (curve.Definition.Degree <= 1)
        { throw new NotSupportedException("The current spline definition requires degree one or higher."); }
        return Attempt(curve, settings, token, materialize, work => ReduceNet(curve, work));
    }

    private static CurveSource ReduceNet(CurveSource original, EditWork work)
    {
        int p = original.Definition.Degree;
        int q = p - 1;
        work.Charge(original.Definition.ControlPointCount);
        var origin = original.EditOrigin();
        var source = original.Net(origin);
        var spans = SplineEditing.Extract(source, HomogeneousPoint.Blend, charge: work.Charge);
        double[] breaks = spans.Skip(1).Select(span => span.Minimum).ToArray();
        double[] knots = Enumerable.Repeat(source.Minimum, q + 1).Concat(
            breaks.SelectMany(knot => Enumerable.Repeat(knot, SplineEditing.Multiplicity(source.Knots, knot) - 1)))
            .Concat(Enumerable.Repeat(source.Maximum, q + 1)).ToArray();
        int count = knots.Length - q - 1;
        int rows = checked(spans.Length * (p + 1));
        work.Charge((long)rows * count);
        double[,] matrix = new double[rows, count];
        for (int column = 0; column < count; column++)
        {
            var basis = new double[count];
            basis[column] = 1;
            var pieces = SplineEditing.Extract<double>(new(q, knots, basis), BlendScalar, breaks, work.Charge);
            for (int s = 0; s < spans.Length; s++)
            {
                double[] elevated = SplineEditing.ElevateBezier(pieces[s].Controls, p, BlendScalar);
                for (int i = 0; i <= p; i++) { matrix[s * (p + 1) + i, column] = elevated[i]; }
            }
        }
        HomogeneousPoint[] data = spans.SelectMany(s => s.Controls).ToArray();
        double[][] rhs = [data.Select(h => h.X).ToArray(), data.Select(h => h.Y).ToArray(),
            data.Select(h => h.Z).ToArray(), data.Select(h => h.W).ToArray()];
        work.Charge(checked((long)rows * count * (count + 4L)));
        double[][] solution = ConstrainedLeastSquares.SolveUnconstrained(matrix, rhs)
            ?? throw new ArithmeticException("Degree reduction has a rank-deficient Bernstein fitting matrix.");
        return CurveSource.FromNet(new(q, knots, Enumerable.Range(0, count)
            .Select(i => new HomogeneousPoint(solution[0][i], solution[1][i], solution[2][i], solution[3][i])).ToArray()), origin: origin);

        static double BlendScalar(double a, double b, KnotBlend edit) =>
            System.Math.FusedMultiplyAdd(edit.Fraction, b - a, a);
    }

    private static SplineEditResult<T> Attempt<T>(CurveSource original, SplineEditSettings settings,
        CancellationToken token, Func<CurveSource, T> materialize, Func<EditWork, CurveSource> propose) where T : class
    {
        if (!double.IsFinite(settings.AbsoluteTolerance) || settings.AbsoluteTolerance <= 0
            || settings.MaximumWork < 1 || settings.MaximumSubdivisionDepth is < 0 or > 48)
        { throw new ArgumentOutOfRangeException(nameof(settings)); }
        var work = new EditWork(settings, token, original.Definition.Minimum, original.Definition.Maximum);
        var proof = new SplineErrorBound(work);
        try
        {
            work.Charge(0);
            CurveSource candidate = propose(work);
            T result = materialize(candidate);
            proof.Verify(original, candidate);
            work.Charge(0);
            return new(result, proof.Diagnostics(SplineEditStatus.Accepted, "Every common span is within tolerance."));
        }
        catch (OperationCanceledException)
        { return new(null, proof.Diagnostics(SplineEditStatus.Cancelled, "The edit was cancelled.")); }
        catch (EditVerificationException e)
        { return new(null, proof.Diagnostics(e.Status, e.Message)); }
        catch (ArithmeticException e)
        { return new(null, proof.Diagnostics(SplineEditStatus.NumericalFailure, e.Message)); }
        catch (ArgumentException e)
        { return new(null, proof.Diagnostics(SplineEditStatus.NumericalFailure, e.Message)); }
    }
}

internal sealed class EditWork(SplineEditSettings settings, CancellationToken token, double minimum, double maximum)
{
    internal SplineEditSettings Settings { get; } = settings;
    internal (double Minimum, double Maximum) Interval { get; set; } = (minimum, maximum);
    internal int Used { get; private set; }

    internal void Charge(long amount)
    {
        token.ThrowIfCancellationRequested();
        if (amount > Settings.MaximumWork - Used)
        { throw new EditVerificationException(SplineEditStatus.WorkLimit, "The next operation would exceed the work limit."); }
        Used += checked((int)amount);
    }
}

internal sealed class EditVerificationException(SplineEditStatus status, string message) : Exception(message)
{
    internal SplineEditStatus Status { get; } = status;
}
