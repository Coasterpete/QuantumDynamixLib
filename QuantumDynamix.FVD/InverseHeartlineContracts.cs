using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

namespace QuantumDynamix.FVD;

/// <summary>Rider force and roll profiles over one contiguous time or distance interval.</summary>
public sealed class InverseHeartlineProfiles
{
    /// <summary>Creates profiles with matching domains and interval endpoints.</summary>
    /// <param name="lateralSpecificForce">Leftward rider specific force, in m/s².</param>
    /// <param name="verticalSpecificForce">Upward rider specific force, in m/s².</param>
    /// <param name="longitudinalSpecificForce">Forward rider specific force, in m/s².</param>
    /// <param name="tangentialCoordinateAcceleration">Time derivative of forward speed, in m/s². When a longitudinal specific force is also supplied, it is checked against this prescription.</param>
    /// <param name="banking">Bank in radians relative to a rotation-minimizing frame. Requires a sided first derivative.</param>
    /// <param name="rollRate">Right-handed roll rate about the forward axis, in rad/s in either domain. Supply at most one of banking and roll rate.</param>
    public InverseHeartlineProfiles(ScalarTimeline lateralSpecificForce, ScalarTimeline verticalSpecificForce,
        ScalarTimeline? longitudinalSpecificForce = null, ScalarTimeline? tangentialCoordinateAcceleration = null,
        ScalarTimeline? banking = null, ScalarTimeline? rollRate = null)
    {
        ArgumentNullException.ThrowIfNull(lateralSpecificForce);
        ArgumentNullException.ThrowIfNull(verticalSpecificForce);
        if (longitudinalSpecificForce is null && tangentialCoordinateAcceleration is null)
        { throw new ArgumentException("Supply a longitudinal specific force or tangential coordinate acceleration."); }
        if (banking is not null && rollRate is not null)
        { throw new ArgumentException("Supply at most one roll prescription."); }

        Domain = lateralSpecificForce.Domain;
        Start = lateralSpecificForce.Minimum;
        End = lateralSpecificForce.Maximum;
        if (!double.IsFinite(End - Start))
        { throw new ArgumentException("The profile interval must have a finite width.", nameof(lateralSpecificForce)); }

        ScalarTimeline?[] profiles = [lateralSpecificForce, verticalSpecificForce, longitudinalSpecificForce,
            tangentialCoordinateAcceleration, banking, rollRate];
        var breaks = new SortedSet<double> { Start, End };
        foreach (ScalarTimeline? profile in profiles)
        {
            if (profile is null) { continue; }
            if (profile.Domain != Domain || profile.Minimum != Start || profile.Maximum != End)
            { throw new ArgumentException("All profiles must share the same domain and exact interval endpoints."); }
            breaks.UnionWith(profile.Breakpoints.Where(coordinate => coordinate > Start && coordinate < End));
        }

        if (banking?.ValidateContinuity(0).Count > 0)
        { throw new ArgumentException("Bank angle must be continuous at authored joins.", nameof(banking)); }
        Boundaries = breaks.ToArray();
        LateralSpecificForce = lateralSpecificForce;
        VerticalSpecificForce = verticalSpecificForce;
        LongitudinalSpecificForce = longitudinalSpecificForce;
        TangentialCoordinateAcceleration = tangentialCoordinateAcceleration;
        Banking = banking;
        RollRate = rollRate;
    }

    /// <summary>Authored independent variable in seconds or metres.</summary>
    public ProfileDomain Domain { get; }
    /// <summary>First authored coordinate.</summary>
    public double Start { get; }
    /// <summary>Last authored coordinate.</summary>
    public double End { get; }
    /// <summary>Leftward rider specific force in m/s².</summary>
    public ScalarTimeline LateralSpecificForce { get; }
    /// <summary>Upward rider specific force in m/s².</summary>
    public ScalarTimeline VerticalSpecificForce { get; }
    /// <summary>Optional forward rider specific force in m/s².</summary>
    public ScalarTimeline? LongitudinalSpecificForce { get; }
    /// <summary>Optional prescription of the time derivative of speed, in m/s².</summary>
    public ScalarTimeline? TangentialCoordinateAcceleration { get; }
    /// <summary>Optional bank in radians relative to a rotation-minimizing frame.</summary>
    public ScalarTimeline? Banking { get; }
    /// <summary>Optional right-handed roll rate in rad/s.</summary>
    public ScalarTimeline? RollRate { get; }
    internal double[] Boundaries { get; }
}

/// <summary>Initial conditions for forward, ideal-point inverse reconstruction.</summary>
/// <param name="Profiles">Authored force and roll profiles.</param>
/// <param name="InitialRiderPose">Initial world position in metres and banked forward-left-up orientation.</param>
/// <param name="InitialSpeedMetresPerSecond">Initial positive forward speed.</param>
/// <param name="WorldGravity">Constant world gravitational acceleration in m/s².</param>
/// <param name="InitialBankRadians">Initial bank relative to the chosen rotation-minimizing reference for roll-rate or zero-roll authoring. An authored bank timeline supplies its own initial value.</param>
public sealed record InverseHeartlineRequest(InverseHeartlineProfiles Profiles, RigidPose3d InitialRiderPose,
    double InitialSpeedMetresPerSecond, Vector3d WorldGravity, double InitialBankRadians = 0);

/// <summary>Absolute integration tolerances, limits, and evaluation budget for one inverse reconstruction.</summary>
public sealed class InverseHeartlineSettings
{
    /// <summary>Maximum RK integration step in authored seconds or metres.</summary>
    public required double MaximumStep { get; init; }
    /// <summary>Absolute position and station error target in metres.</summary>
    public double PositionToleranceMetres { get; init; } = 1e-5;
    /// <summary>Absolute orientation error target in radians.</summary>
    public double OrientationToleranceRadians { get; init; } = 1e-6;
    /// <summary>Absolute speed error target in m/s.</summary>
    public double SpeedToleranceMetresPerSecond { get; init; } = 1e-6;
    /// <summary>Absolute elapsed time error target in seconds.</summary>
    public double TimeToleranceSeconds { get; init; } = 1e-6;
    /// <summary>Maximum sampled disagreement between redundant longitudinal inputs, in m/s².</summary>
    public double LongitudinalConsistencyToleranceMetresPerSecondSquared { get; init; } = 1e-6;
    /// <summary>Strict positive speed floor, in m/s. The integration ends at the first numerically located forward-domain boundary.</summary>
    public double MinimumForwardSpeedMetresPerSecond { get; init; } = 1e-3;
    /// <summary>Maximum unresolved authored interval for locating the forward-speed boundary.</summary>
    public double SpeedEventCoordinateTolerance { get; init; } = 1e-6;
    /// <summary>Maximum force-profile evaluations, including rejected trial steps and reporting samples.</summary>
    public int MaximumEvaluations { get; init; } = 200_000;

    internal void Validate()
    {
        Positive(MaximumStep, nameof(MaximumStep));
        Positive(PositionToleranceMetres, nameof(PositionToleranceMetres));
        Positive(OrientationToleranceRadians, nameof(OrientationToleranceRadians));
        Positive(SpeedToleranceMetresPerSecond, nameof(SpeedToleranceMetresPerSecond));
        Positive(TimeToleranceSeconds, nameof(TimeToleranceSeconds));
        Positive(LongitudinalConsistencyToleranceMetresPerSecondSquared, nameof(LongitudinalConsistencyToleranceMetresPerSecondSquared));
        Positive(MinimumForwardSpeedMetresPerSecond, nameof(MinimumForwardSpeedMetresPerSecond));
        Positive(SpeedEventCoordinateTolerance, nameof(SpeedEventCoordinateTolerance));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(MaximumEvaluations);
    }

    private static void Positive(double value, string parameter)
    {
        if (!double.IsFinite(value) || value <= 0) { throw new ArgumentOutOfRangeException(parameter); }
    }
}

/// <summary>Termination reason of a specific-force reconstruction.</summary>
public enum InverseHeartlineStatus
{
    /// <summary>The authored interval was evaluated to its end.</summary>
    Completed,
    /// <summary>The positive-speed model reached the configured forward-speed boundary. The physical stop or reversal is outside this continuation.</summary>
    ForwardSpeedLimit,
    /// <summary>The supplied initial speed is nonfinite or at or below the configured floor.</summary>
    InvalidInitialSpeed,
    /// <summary>The redundant longitudinal targets disagree at a probed state.</summary>
    InconsistentLongitudinalTargets,
    /// <summary>A required profile value or derivative is unavailable.</summary>
    InvalidProfile,
    /// <summary>The calculation exhausted its evaluation budget.</summary>
    BudgetExceeded,
    /// <summary>The calculation could not resolve a sufficiently accurate or representable state.</summary>
    NumericalFailure,
    /// <summary>Cancellation was observed.</summary>
    Cancelled
}

/// <summary>One accepted state and its sided kinematics in a forward inverse reconstruction.</summary>
/// <param name="Coordinate">Authored coordinate, in seconds or metres.</param>
/// <param name="Side">Profile limit used for this sample.</param>
/// <param name="ElapsedSeconds">Time since the initial state.</param>
/// <param name="StationMetres">Forward distance from the initial state.</param>
/// <param name="RiderPose">World position in metres and banked forward-left-up orientation.</param>
/// <param name="SpeedMetresPerSecond">Positive forward speed.</param>
/// <param name="BankRadians">Bank relative to the rotation-minimizing frame.</param>
/// <param name="RollRateRadiansPerSecond">Right-handed roll rate about the forward axis.</param>
/// <param name="WorldCurvaturePerMetre">World curvature vector of the heartline.</param>
/// <param name="WorldAcceleration">World coordinate acceleration in m/s².</param>
/// <param name="RiderSpecificForce">Specific force in forward-left-up rider axes, in m/s².</param>
/// <param name="WorldAngularVelocity">World angular velocity in rad/s.</param>
/// <param name="WorldAngularAcceleration">World angular acceleration in rad/s² when the needed profile derivatives exist.</param>
/// <param name="WorldJerk">Time derivative of world coordinate acceleration in m/s³, when available.</param>
/// <param name="RiderForceOnset">Time derivative of specific-force components on the rotating rider axes, in m/s³, when available.</param>
public readonly record struct InverseHeartlineSample(double Coordinate, EvaluationSide Side, double ElapsedSeconds,
    double StationMetres, RigidPose3d RiderPose, double SpeedMetresPerSecond, double BankRadians,
    double RollRateRadiansPerSecond, Vector3d WorldCurvaturePerMetre, Vector3d WorldAcceleration,
    Vector3d RiderSpecificForce, Vector3d WorldAngularVelocity, Vector3d? WorldAngularAcceleration,
    Vector3d? WorldJerk, Vector3d? RiderForceOnset);

/// <summary>Immutable accepted samples and the termination information for one reconstruction.</summary>
public sealed class InverseHeartlineResult
{
    internal InverseHeartlineResult(InverseHeartlineStatus status, List<InverseHeartlineSample> samples,
        int evaluations, double coordinate, double? residual, string message)
    {
        Status = status;
        Samples = Array.AsReadOnly(samples.ToArray());
        Evaluations = evaluations;
        DiagnosticCoordinate = coordinate;
        LongitudinalResidualMetresPerSecondSquared = residual;
        Message = message;
    }

    /// <summary>Why the reconstruction ended.</summary>
    public InverseHeartlineStatus Status { get; }
    /// <summary>Chronological accepted samples. An interior authored breakpoint can have both left and right samples.</summary>
    public IReadOnlyList<InverseHeartlineSample> Samples { get; }
    /// <summary>Number of evaluations of the profile set.</summary>
    public int Evaluations { get; }
    /// <summary>Authored diagnostic coordinate. For a forward-speed event, this is the first unresolved trial coordinate adjacent to the accepted prefix.</summary>
    public double DiagnosticCoordinate { get; }
    /// <summary>Absolute redundant-target disagreement in m/s², when available.</summary>
    public double? LongitudinalResidualMetresPerSecondSquared { get; }
    /// <summary>Short description of the termination.</summary>
    public string Message { get; }
}
