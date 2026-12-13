using System;
using QuantumDynamix.Math.Numerics;
using System.Collections.Generic;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Splines.Fitting;

namespace QuantumDynamix.FVD;

/// <summary>Integration estimates, sampled residuals and source continuity evidence.</summary>
public sealed class HeartlineReconstructionDiagnostics
{
    internal HeartlineReconstructionDiagnostics() { }

    /// <summary>Proven forward speed lower bound in m/s.</summary>
    public double ProvenForwardSpeedLowerBoundMetresPerSecond { get; internal init; }
    /// <summary>Estimated position error in metres.</summary>
    public double EstimatedPositionErrorMetres { get; internal init; }
    /// <summary>Estimated frame error in radians.</summary>
    public double EstimatedFrameErrorRadians { get; internal init; }
    /// <summary>Maximum observed curvature residual in inverse metres.</summary>
    public double MaximumObservedCurvatureResidualPerMetre { get; internal init; }
    /// <summary>Maximum observed unbanked roll rate in rad/m.</summary>
    public double MaximumObservedUnbankedRollRateRadiansPerMetre { get; internal init; }
    /// <summary>Maximum estimated station mapping error in metres.</summary>
    public double MaximumEstimatedStationMappingErrorMetres { get; internal init; }
    /// <summary>Maximum estimated time mapping error in seconds.</summary>
    public double MaximumEstimatedTimeMappingErrorSeconds { get; internal init; }
    /// <summary>Work charged against the supplied numerical budget.</summary>
    public int WorkUsed { get; internal init; }

        /// <summary>Sided channel comparisons at source station boundaries.</summary>
    public IReadOnlyList<(string ChannelId, double SourceStationMetres, RegionJoinDiagnostic Comparison)>
        AccelerationJoins { get; internal init; } = [];

        /// <summary>Sided bank comparisons at source station boundaries.</summary>
    public IReadOnlyList<(double SourceStationMetres, RegionJoinDiagnostic Comparison)>
        BankJoins { get; internal init; } = [];
}

/// <summary>Solver and residual diagnostics for the latest candidate, with totals across the fit operation.</summary>
/// <remarks>Residuals are available when the latest candidate completed sampled forward verification.</remarks>
public sealed class HeartlineFitDiagnostics
{
    internal HeartlineFitDiagnostics() { }

    /// <summary>Constrained fit rank and residual evidence if the solver ran.</summary>
    public FitDiagnostics? Solver { get; internal init; }
    /// <summary>Number of fit passes including refinement.</summary>
    public int RefinementPasses { get; internal init; }
    /// <summary>Number of forward checks across fit passes.</summary>
    public int VerificationSamples { get; internal init; }
    /// <summary>Maximum position error in metres at verification samples.</summary>
    public double? MaximumPositionErrorMetres { get; internal init; }
    /// <summary>Maximum tangent error in radians at verification samples.</summary>
    public double? MaximumTangentErrorRadians { get; internal init; }
    /// <summary>Maximum curvature error in inverse metres at verification samples.</summary>
    public double? MaximumCurvatureErrorPerMetre { get; internal init; }
    /// <summary>Maximum station drift in metres at verification samples.</summary>
    public double? MaximumStationDriftMetres { get; internal init; }
    /// <summary>Length error in metres at verification samples.</summary>
    public double? LengthErrorMetres { get; internal init; }
    /// <summary>Maximum coordinate acceleration errors in m/s² at verification samples.</summary>
    public Vector3d? MaximumCoordinateAccelerationErrorsMetresPerSecondSquared { get; internal init; }
        /// <summary>Largest sampled frame discrepancy in radians with source station in metres and side.</summary>
    public (double ErrorRadians, double SourceStationMetres, EvaluationSide Side)?
        WorstBankedFrameError { get; internal init; }
        /// <summary>Signed roll discrepancy in radians at the worst sampled source station and side.</summary>
    public (double SignedErrorRadians, double SourceStationMetres, EvaluationSide Side)?
        WorstBankRollError { get; internal init; }
}

/// <summary>Reason reconstruction or forward fit verification stopped.</summary>
public enum HeartlineFailureCode
{
    /// <summary>Inputs failed domain or consistency checks.</summary>
    InvalidInput,
    /// <summary>Sided values or derivatives exceed the required join tolerance.</summary>
    ContinuityRequirementFailed,
    /// <summary>Required acceleration enclosure was not supplied.</summary>
    MissingAccelerationBounds,
    /// <summary>Supplied acceleration bounds failed validation.</summary>
    InvalidAccelerationBounds,
    /// <summary>The forward-speed domain ended at or below zero.</summary>
    NonPositiveSpeed,
    /// <summary>Speed fell below the prescribed lower limit.</summary>
    SpeedBelowMinimum,
    /// <summary>Positive speed could not be established throughout the interval.</summary>
    SpeedPositivityUnresolved,
    /// <summary>The source longitudinal trajectory could not be evaluated.</summary>
    SourceTrajectoryFailed,
    /// <summary>The station and time conversion failed its checks.</summary>
    MotionMappingFailed,
    /// <summary>A required model evaluation failed.</summary>
    EvaluationFailed,
    /// <summary>A required intermediate or result is outside the representable range.</summary>
    NumericalRangeExceeded,
    /// <summary>Numerical refinement exhausted its work allowance.</summary>
    NumericalBudgetExceeded,
    /// <summary>Constrained spline fitting did not yield a usable candidate.</summary>
    SplineSolveFailed,
    /// <summary>Regularity could not be established within the verification budget.</summary>
    SplineRegularityUnresolved,
    /// <summary>Forward verification exceeded a caller tolerance.</summary>
    FitToleranceExceeded
}

/// <summary>A reconstruction or fit failure. Source intervals use local numerical metres.</summary>
public sealed record HeartlineFailure(
    HeartlineFailureCode Code,
    string Message,
    (ProfileDomain Domain, double Start, double End)? AuthoredInterval,
    (double StartMetres, double EndMetres)? SourceStationInterval,
    int? RegionIndex,
    string? ChannelId,
    EvaluationSide? Side,
    (string Quantity, string Unit, double Observed, double Limit)? Measurement);

/// <summary>Reconstruction failure with diagnostic context and consumed work.</summary>
public sealed class HeartlineReconstructionException : InvalidOperationException
{
    internal HeartlineReconstructionException(HeartlineFailure failure, int workUsed, Exception? inner = null)
        : base(failure.Message, inner)
    {
        Failure = failure;
        WorkUsed = workUsed;
    }

    /// <summary>Failure classification or detail for the attempted operation.</summary>
    public HeartlineFailure Failure { get; }
    /// <summary>Work charged against the supplied numerical budget.</summary>
    public int WorkUsed { get; }
}

internal sealed class ReconstructionWork(int maximumWork, PreviewWorkBudget? preview = null)
{
    internal PreviewWorkBudget? Preview => preview;
    internal int Used { get; private set; }
    internal int Remaining => maximumWork - Used;
    internal double StationError { get; set; }
    internal double TimeError { get; set; }

    internal void Charge(double? station = null, int count = 1, bool chargePreview = true)
    {
        if (chargePreview) { preview?.Charge(count); }
        if (count > Remaining)
        {
            throw Fail(HeartlineFailureCode.NumericalBudgetExceeded, "The reconstruction work limit was exhausted.",
                station is double s ? (s, s) : null);
        }
        Used += count;
    }

    internal HeartlineReconstructionException Fail(HeartlineFailureCode code, string message,
        (double Start, double End)? station = null, (ProfileDomain Domain, double Start, double End)? authored = null,
        int? region = null, string? channel = null, EvaluationSide? side = null,
        (string Quantity, string Unit, double Observed, double Limit)? measurement = null, Exception? inner = null) =>
        new(new(code, message, authored, station, region, channel, side, measurement), Used, inner);
}
