using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Timelines;

namespace QuantumDynamix.Track;

/// <summary>Absolute integration targets in metres and metres per second for one time trajectory.</summary>
public sealed class TimeTrajectorySettings
{
    /// <summary>Sets positive station and velocity error budgets for time integration.</summary>
    public TimeTrajectorySettings(double stationAbsoluteToleranceMetres, double velocityAbsoluteToleranceMetresPerSecond,
        int maximumDepth, int maximumWork)
    {
        TrajectoryValidation.Positive(stationAbsoluteToleranceMetres, nameof(stationAbsoluteToleranceMetres));
        TrajectoryValidation.Positive(velocityAbsoluteToleranceMetresPerSecond, nameof(velocityAbsoluteToleranceMetresPerSecond));
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumDepth, 1);
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumWork, 1);
        StationAbsoluteToleranceMetres = stationAbsoluteToleranceMetres;
        VelocityAbsoluteToleranceMetresPerSecond = velocityAbsoluteToleranceMetresPerSecond;
        MaximumDepth = maximumDepth;
        MaximumWork = maximumWork;
    }

    /// <summary>Station absolute tolerance in metres.</summary>
    public double StationAbsoluteToleranceMetres { get; }
    /// <summary>Velocity absolute tolerance in m/s.</summary>
    public double VelocityAbsoluteToleranceMetresPerSecond { get; }
    /// <summary>Subdivision depth per quadrature call, starting at zero.</summary>
    public int MaximumDepth { get; }
    /// <summary>Total evaluations per build or per independent trajectory query.</summary>
    public int MaximumWork { get; }
}

/// <summary>Absolute integration targets in seconds and metres per second for one forward distance trajectory.</summary>
public sealed class DistanceTrajectorySettings
{
    /// <summary>Sets positive time and velocity error budgets for forward distance integration.</summary>
    public DistanceTrajectorySettings(double elapsedTimeAbsoluteToleranceSeconds, double velocityAbsoluteToleranceMetresPerSecond,
        int maximumDepth, int maximumWork)
    {
        TrajectoryValidation.Positive(elapsedTimeAbsoluteToleranceSeconds, nameof(elapsedTimeAbsoluteToleranceSeconds));
        TrajectoryValidation.Positive(velocityAbsoluteToleranceMetresPerSecond, nameof(velocityAbsoluteToleranceMetresPerSecond));
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumDepth, 1);
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumWork, 1);
        ElapsedTimeAbsoluteToleranceSeconds = elapsedTimeAbsoluteToleranceSeconds;
        VelocityAbsoluteToleranceMetresPerSecond = velocityAbsoluteToleranceMetresPerSecond;
        MaximumDepth = maximumDepth;
        MaximumWork = maximumWork;
    }

    /// <summary>Elapsed time absolute tolerance in seconds.</summary>
    public double ElapsedTimeAbsoluteToleranceSeconds { get; }
    /// <summary>Velocity absolute tolerance in m/s.</summary>
    public double VelocityAbsoluteToleranceMetresPerSecond { get; }
    /// <summary>Subdivision depth per original positivity panel and per quadrature call, starting at zero.</summary>
    public int MaximumDepth { get; }
    /// <summary>Total work per build or per independent trajectory query, including nested evaluations and positivity checks.</summary>
    public int MaximumWork { get; }
    /// <summary>Opts in to bounded analytic primitives for supported built-in constant and affine acceleration profiles.</summary>
    /// <remarks>The default uses the established reference quadrature. Unsupported shapes and primitives whose rounding estimates exceed the local budget use the same reference path.</remarks>
    public bool UseAnalyticAccelerationPrimitives { get; init; }
}

/// <summary>Estimated absolute integration and accumulation errors. These estimates are not certified error bounds.</summary>
public readonly record struct TrajectoryErrorEstimate
{
    /// <summary>Stores absolute errors in seconds, metres and m/s.</summary>
    public TrajectoryErrorEstimate(double elapsedTimeSeconds, double stationMetres, double velocityMetresPerSecond)
    {
        TrajectoryValidation.Nonnegative(elapsedTimeSeconds, nameof(elapsedTimeSeconds));
        TrajectoryValidation.Nonnegative(stationMetres, nameof(stationMetres));
        TrajectoryValidation.Nonnegative(velocityMetresPerSecond, nameof(velocityMetresPerSecond));
        ElapsedTimeSeconds = elapsedTimeSeconds;
        StationMetres = stationMetres;
        VelocityMetresPerSecond = velocityMetresPerSecond;
    }

    /// <summary>Estimated absolute time error in seconds.</summary>
    public double ElapsedTimeSeconds { get; }
    /// <summary>Estimated absolute station error in metres.</summary>
    public double StationMetres { get; }
    /// <summary>Estimated absolute speed error in m/s.</summary>
    public double VelocityMetresPerSecond { get; }
}

/// <summary>Inclusive acceleration enclosure in m/s² for a requested subinterval.</summary>
public readonly record struct AccelerationRange(double LowerMetresPerSecondSquared, double UpperMetresPerSecondSquared);

/// <summary>Supplies a conservative enclosure over every real station in one acceleration piece, or null if unavailable.</summary>
/// <remarks>Use inward limits at the two endpoints. The provider must be deterministic and account for roundoff
/// in the returned bounds. The bounds must also contain the evaluated acceleration values.</remarks>
public delegate AccelerationRange? AccelerationRangeProvider(LongitudinalAccelerationBinding binding,
    double startStationMetres, double endStationMetres);

/// <summary>Cause of trajectory construction or evaluation failure.</summary>
public enum TrajectoryFailureCode
{
    /// <summary>Sided values or derivatives exceed the required join tolerance.</summary>
    ContinuityRequirementFailed,
    /// <summary>Required acceleration enclosure was not supplied.</summary>
    MissingAccelerationBounds,
    /// <summary>Supplied acceleration bounds failed validation.</summary>
    InvalidAccelerationBounds,
    /// <summary>The forward-speed domain ended at or below zero.</summary>
    NonPositiveSpeed,
    /// <summary>Positive speed could not be established throughout the interval.</summary>
    SpeedPositivityUnresolved,
    /// <summary>Numerical refinement exhausted its work allowance.</summary>
    NumericalBudgetExceeded,
    /// <summary>A required intermediate or result is outside the representable range.</summary>
    NumericalRangeExceeded,
    /// <summary>A required model evaluation failed.</summary>
    EvaluationFailed
}

/// <summary>A trajectory failure with a coordinate interval in authored seconds or heartline metres.</summary>
public sealed class TrajectoryException : InvalidOperationException
{
    internal TrajectoryException(TrajectoryFailureCode code, string message, ProfileDomain domain,
        double startCoordinate, double endCoordinate, int workUsed, int? regionIndex = null,
        (double Lower, double Upper)? squaredSpeedEnclosure = null, TrajectoryErrorEstimate? estimatedAbsoluteError = null,
        IReadOnlyList<AccelerationJoinDiagnostic>? continuityFailures = null, Exception? innerException = null)
        : base(message, innerException)
    {
        Code = code;
        Domain = domain;
        StartCoordinate = startCoordinate;
        EndCoordinate = endCoordinate;
        WorkUsed = workUsed;
        RegionIndex = regionIndex;
        SquaredSpeedEnclosure = squaredSpeedEnclosure;
        EstimatedAbsoluteError = estimatedAbsoluteError;
        ContinuityFailures = continuityFailures is null
            ? Array.Empty<AccelerationJoinDiagnostic>() : Array.AsReadOnly(continuityFailures.ToArray());
    }

    /// <summary>Classification of the trajectory failure.</summary>
    public TrajectoryFailureCode Code { get; }
    /// <summary>Independent coordinate in seconds or metres.</summary>
    public ProfileDomain Domain { get; }
    /// <summary>Beginning of the affected interval in the declared domain.</summary>
    public double StartCoordinate { get; }
    /// <summary>End of the affected interval in the declared domain.</summary>
    public double EndCoordinate { get; }
    /// <summary>Work charged against the supplied numerical budget.</summary>
    public int WorkUsed { get; }
    /// <summary>Zero-based index of the associated region.</summary>
    public int? RegionIndex { get; }
    /// <summary>Squared-speed enclosure in m²/s², when available.</summary>
    public (double Lower, double Upper)? SquaredSpeedEnclosure { get; }
    /// <summary>Estimated absolute discrepancy in output units. This is not a rigorous enclosure.</summary>
    public TrajectoryErrorEstimate? EstimatedAbsoluteError { get; }
    /// <summary>Source joins that failed the requested continuity checks.</summary>
    public IReadOnlyList<AccelerationJoinDiagnostic> ContinuityFailures { get; }
}

/// <summary>Initial heartline station in metres and signed station velocity in metres per second, at profile start.</summary>
public readonly record struct TimeMotionInitialConditions(double HeartlineStationMetres, double HeartlineVelocityMetresPerSecond);

/// <summary>Predicted coordinate motion with elapsed time measured from the start of the profile.</summary>
public readonly record struct LongitudinalMotionSample(double ElapsedSeconds, double HeartlineStationMetres,
    double HeartlineVelocityMetresPerSecond, double LongitudinalAccelerationMetresPerSecondSquared,
    TrajectoryErrorEstimate EstimatedAbsoluteError);

internal static class TrajectoryValidation
{
    internal static void Positive(double value, string name)
    {
        if (!double.IsFinite(value) || value <= 0)
        { throw new ArgumentOutOfRangeException(name, "Supply a finite, strictly positive value."); }
    }

    internal static void Nonnegative(double value, string name)
    {
        if (!double.IsFinite(value) || value < 0)
        { throw new ArgumentOutOfRangeException(name, "Supply a finite, nonnegative value."); }
    }
}
