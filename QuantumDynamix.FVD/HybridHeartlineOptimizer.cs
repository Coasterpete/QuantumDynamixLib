using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.FVD;

/// <summary>Creates ordered region definitions from one vector of adjustable parameters.</summary>
/// <param name="variables">Physical parameter values. Copy any values needed by a returned profile callback.</param>
/// <param name="cancellationToken">Cooperative cancellation.</param>
/// <returns>Ordered definitions, or null for a parameter vector outside the candidate model's domain.</returns>
public delegate IReadOnlyList<HybridHeartlineRegion>? HybridHeartlineCandidateFactory(ReadOnlySpan<double> variables,
    CancellationToken cancellationToken);

/// <summary>Evaluates caller-defined weighted objectives and hard constraints for a completed candidate.</summary>
/// <param name="candidate">Candidate geometry and motion with resolved ordered regions.</param>
/// <param name="residuals">Objective residuals in the caller's scales and weights.</param>
/// <param name="equalities">Hard residuals with a target of zero.</param>
/// <param name="inequalities">Hard residuals whose valid values are at most zero.</param>
/// <returns>True when all residuals were established.</returns>
public delegate bool HybridHeartlineCandidateResiduals(HybridHeartlineResult candidate, Span<double> residuals,
    Span<double> equalities, Span<double> inequalities);

/// <summary>Optimization and independent verification results for one candidate.</summary>
/// <param name="Optimization">Numerical solver outcome, parameter vector, evaluation counts, and original model residuals.</param>
/// <param name="Candidate">A freshly rebuilt hybrid candidate when available.</param>
/// <param name="Endpoint">Physical seam or endpoint residuals remeasured after the solve.</param>
/// <param name="AdditionalConstraintsVerified">Whether the fresh candidate passed the additional independent physical predicate.</param>
public sealed record HybridHeartlineOptimizationResult(NonlinearOptimizationResult Optimization,
    HybridHeartlineResult? Candidate, HybridHeartlineJoin? Endpoint, bool AdditionalConstraintsVerified)
{
    /// <summary>Whether the candidate passes the numerical and independent physical checks. It may be feasible before stationarity is reached.</summary>
    public bool IsFeasible => Optimization.IsFeasible && Endpoint is { Matches: true } && AdditionalConstraintsVerified;
}

/// <summary>Optimizes adjustable hybrid-region inputs and independently checks the returned closure or transition.</summary>
public static class HybridHeartlineOptimizer
{
    /// <summary>Solves for checked seam closure or a prescribed terminal state.</summary>
    /// <param name="createCandidate">Deterministic function producing ordered regions for one bounded parameter vector.</param>
    /// <param name="variables">Parameter scales and inclusive bounds in the candidate factory's order.</param>
    /// <param name="startingPoints">Ordered parameter vectors supplied to the deterministic multi-start loop.</param>
    /// <param name="initial">Initial pose, bank, and speed.</param>
    /// <param name="worldGravity">World gravity in m/s².</param>
    /// <param name="tolerances">Positive tolerances for required endpoint quantities, and independent join tolerances.</param>
    /// <param name="terminalTarget">Target state for endpoint matching, or null to match the candidate's own start for circuit closure. Time and station are carried for caller objectives.</param>
    /// <param name="options">Solver controls and shared evaluation budget.</param>
    /// <param name="residualCount">Number of additional weighted objective residuals. A default objective favors the first starting vector.</param>
    /// <param name="equalityCount">Number of additional hard equalities.</param>
    /// <param name="inequalityCount">Number of additional hard inequalities.</param>
    /// <param name="evaluate">Additional objective and hard residual evaluator.</param>
    /// <param name="verifyAdditionalConstraints">Independent physical predicate required for additional hard constraints. Any continuous clearance predicate must establish conservative coverage.</param>
    /// <param name="cancellationToken">Cooperative cancellation during region builds and optimization.</param>
    public static HybridHeartlineOptimizationResult Optimize(HybridHeartlineCandidateFactory createCandidate,
        IEnumerable<OptimizationVariable> variables, IEnumerable<double[]> startingPoints, HybridHeartlineStart initial,
        Vector3d worldGravity, HybridHeartlineTolerances tolerances, HybridHeartlineBoundary? terminalTarget = null,
        NonlinearOptimizationOptions? options = null, int residualCount = 0, int equalityCount = 0,
        int inequalityCount = 0, HybridHeartlineCandidateResiduals? evaluate = null,
        Func<HybridHeartlineResult, CancellationToken, bool>? verifyAdditionalConstraints = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(createCandidate);
        ArgumentNullException.ThrowIfNull(variables);
        ArgumentNullException.ThrowIfNull(startingPoints);
        ArgumentNullException.ThrowIfNull(tolerances);
        tolerances.Validate();
        ArgumentOutOfRangeException.ThrowIfNegative(residualCount);
        ArgumentOutOfRangeException.ThrowIfNegative(equalityCount);
        ArgumentOutOfRangeException.ThrowIfNegative(inequalityCount);
        if ((residualCount > 0 || equalityCount > 0 || inequalityCount > 0) && evaluate is null)
        { throw new ArgumentException("Supply the callback for additional residuals.", nameof(evaluate)); }
        if ((equalityCount > 0 || inequalityCount > 0) && verifyAdditionalConstraints is null)
        { throw new ArgumentException("Supply an independent verifier for additional hard constraints.", nameof(verifyAdditionalConstraints)); }
        if (terminalTarget is HybridHeartlineBoundary requestedEnd)
        {
            requestedEnd.RiderPose.Validate(nameof(terminalTarget));
            if (!(requestedEnd.SpeedMetresPerSecond > 0) || !double.IsFinite(requestedEnd.SpeedMetresPerSecond)
                || !double.IsFinite(requestedEnd.BankRadians) || requestedEnd.RollRateRadiansPerSecond is not double roll
                || !double.IsFinite(roll) || requestedEnd.WorldCurvaturePerMetre is null || requestedEnd.WorldAcceleration is null
                || requestedEnd.RiderSpecificForce is null
                || (tolerances.ForceOnsetMetresPerSecondCubed.HasValue && requestedEnd.RiderForceOnset is null))
            { throw new ArgumentException("A finite forward terminal state must provide the requested motion channels.", nameof(terminalTarget)); }
        }

        List<double> physicalLimits = [tolerances.PositionMetres, tolerances.OrientationRadians, tolerances.CurvaturePerMetre,
            tolerances.SpeedMetresPerSecond, tolerances.BankRadians, tolerances.RollRateRadiansPerSecond,
            tolerances.AccelerationMetresPerSecondSquared, tolerances.SpecificForceMetresPerSecondSquared];
        if (tolerances.ForceOnsetMetresPerSecondCubed is double forceOnset) { physicalLimits.Add(forceOnset); }
        if (physicalLimits.Any(limit => limit <= 0))
        { throw new ArgumentException("Optimized endpoint tolerances must be strictly positive.", nameof(tolerances)); }

        OptimizationVariable[] parameters = variables.ToArray();
        double[][] starts = startingPoints.Select(start => start is null ? throw new ArgumentException(
            "Starting vectors must be non-null.", nameof(startingPoints)) : (double[])start.Clone()).ToArray();
        if (starts.Length == 0) { throw new ArgumentException("Supply at least one parameter vector.", nameof(startingPoints)); }
        options ??= new();
        // Allow a small interior margin in the numerical solve before applying the original physical limits.
        double workingLimit = 1 - System.Math.Min(0.01, 2 * options.ConstraintTolerance);
        int objectiveCount = residualCount > 0 ? residualCount : parameters.Length;
        var problem = new NonlinearOptimizationProblem(parameters, objectiveCount, equalityCount,
            checked(physicalLimits.Count + inequalityCount), Evaluate);
        NonlinearOptimizationResult optimization = NonlinearOptimizer.Minimize(problem, starts, options, cancellationToken);
        if (optimization.Variables is null || cancellationToken.IsCancellationRequested)
        { return new(optimization, null, null, false); }

        try
        {
            HybridHeartlineResult? candidate = Build(optimization.Variables.ToArray());
            if (candidate?.Status != HybridHeartlineStatus.Completed) { return new(optimization, candidate, null, false); }
            HybridHeartlineJoin endpoint = Endpoint(candidate);
            bool verified = verifyAdditionalConstraints?.Invoke(candidate, cancellationToken) ?? true;
            cancellationToken.ThrowIfCancellationRequested();
            return new(optimization, candidate, endpoint, verified);
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        { return new(optimization, null, null, false); }

        HybridHeartlineResult? Build(ReadOnlySpan<double> values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            IReadOnlyList<HybridHeartlineRegion>? definitions = createCandidate(values, cancellationToken);
            return definitions is null ? null : new HybridHeartlineSession().Build(0, definitions,
                initial, worldGravity, tolerances, cancellationToken);
        }

        HybridHeartlineJoin Endpoint(HybridHeartlineResult candidate) => terminalTarget is HybridHeartlineBoundary target
            ? HybridHeartlineSession.Compare(candidate.Regions[^1].Exit, target, tolerances, requireDerivatives: true)
            : HybridHeartlineSession.CheckClosure(candidate, tolerances);

        bool Evaluate(ReadOnlySpan<double> values, Span<double> residuals, Span<double> equalities, Span<double> inequalities)
        {
            HybridHeartlineResult? candidate = Build(values);
            if (candidate?.Status != HybridHeartlineStatus.Completed) { return false; }
            HybridHeartlineJoin endpoint = Endpoint(candidate);
            if (endpoint.CurvaturePerMetre is not double curvature || endpoint.RollRateRadiansPerSecond is not double roll
                || endpoint.AccelerationMetresPerSecondSquared is not double acceleration
                || endpoint.SpecificForceMetresPerSecondSquared is not double force) { return false; }
            ReadOnlySpan<double> errors = [endpoint.PositionMetres, endpoint.OrientationRadians, curvature,
                endpoint.SpeedMetresPerSecond, endpoint.BankRadians, roll, acceleration, force,
                endpoint.ForceOnsetMetresPerSecondCubed ?? double.PositiveInfinity];
            for (int i = 0; i < physicalLimits.Count; i++)
            {
                double ratio = errors[i] / physicalLimits[i];
                inequalities[i] = ratio - workingLimit;
                if (!double.IsFinite(inequalities[i])) { return false; }
            }

            if (residualCount == 0)
            {
                for (int i = 0; i < parameters.Length; i++)
                { residuals[i] = (values[i] - starts[0][i]) / parameters[i].Scale; }
            }
            Span<double> extraResiduals = residualCount == 0 ? Span<double>.Empty : residuals;
            return evaluate?.Invoke(candidate, extraResiduals, equalities, inequalities[physicalLimits.Count..]) ?? true;
        }
    }
}
