using System;

namespace QuantumDynamix.Physics;

/// <summary>Bounded search controls, not certified global collision-detection bounds or engineering tolerances.</summary>
public sealed class ContactGeometrySettings
{
    /// <summary>Maximum positional residual in metres.</summary>
    public double PositionTolerance { get; }
    /// <summary>Dimensionless residual limit for a common normal.</summary>
    public double TangencyTolerance { get; }
    /// <summary>Fraction of the search domain reserved at a trim edge.</summary>
    public double BoundaryFraction { get; }
    /// <summary>Relative perturbation for numerical derivatives.</summary>
    public double DifferenceStep { get; }
    /// <summary>Initial samples per search dimension, from 3 through 32.</summary>
    public int SeedsPerAxis { get; }
    /// <summary>Iteration cap for an individual search.</summary>
    public int MaximumIterations { get; }
    /// <summary>Upper limit on function evaluations.</summary>
    public int MaximumEvaluations { get; }

    /// <summary>Sets bounded local search controls. Position tolerance is in metres.</summary>
    public ContactGeometrySettings(double positionTolerance = 1e-9, double tangencyTolerance = 1e-8,
        double boundaryFraction = 1e-7, double differenceStep = 1e-4,
        int seedsPerAxis = 3, int maximumIterations = 40, int maximumEvaluations = 20000)
    {
        ContactChecks.Positive(positionTolerance, nameof(positionTolerance));
        ContactChecks.Positive(tangencyTolerance, nameof(tangencyTolerance));
        ContactChecks.Positive(boundaryFraction, nameof(boundaryFraction));
        ContactChecks.Positive(differenceStep, nameof(differenceStep));
        if (tangencyTolerance >= 0.1 || boundaryFraction >= 0.1 || differenceStep >= 0.1
            || seedsPerAxis < 3 || seedsPerAxis > 32 || maximumIterations < 1 || maximumEvaluations < 1)
        { throw new ArgumentOutOfRangeException(nameof(seedsPerAxis), "Invalid search controls."); }
        PositionTolerance = positionTolerance;
        TangencyTolerance = tangencyTolerance;
        BoundaryFraction = boundaryFraction;
        DifferenceStep = differenceStep;
        SeedsPerAxis = seedsPerAxis;
        MaximumIterations = maximumIterations;
        MaximumEvaluations = maximumEvaluations;
    }
}

/// <summary>First-order discrete contact controls. Movement/correction limits are explicitly supplied
/// by the caller, in metres and radians; they do not guarantee continuous collision detection.</summary>
public sealed class ContactSolverSettings
{
    /// <summary>Geometry and search controls for the declared contact patches.</summary>
    public ContactGeometrySettings Geometry { get; }
    /// <summary>Joint solver controls used with rigid contact.</summary>
    public ConstrainedSolverSettings Joints { get; }
    /// <summary>Per-step point movement limit in metres.</summary>
    public double MaximumPointTravel { get; }
    /// <summary>Per-step rotation limit in radians.</summary>
    public double MaximumAngularStep { get; }
    /// <summary>Maximum numerical translation correction in metres.</summary>
    public double MaximumPositionCorrection { get; }
    /// <summary>Maximum numerical attitude correction in radians.</summary>
    public double MaximumOrientationCorrection { get; }
    /// <summary>Maximum positional residual in metres.</summary>
    public double PositionTolerance { get; }
    /// <summary>Linear velocity residual limit in m/s.</summary>
    public double VelocityTolerance { get; }
    /// <summary>Impulse tolerance in NÂ·s, applied to the full published resultant diameter for certification.</summary>
    public double ImpulseTolerance { get; }
    /// <summary>Iteration cap for the normal active set.</summary>
    public int MaximumActiveSetIterations { get; }
    /// <summary>Iteration cap for endpoint pose correction.</summary>
    public int MaximumProjectionIterations { get; }
    /// <summary>Number of discrete travel checks, from 2 through 1024. Intervening events may be missed.</summary>
    public int TravelSamples { get; }

    /// <summary>Validates positive travel and projection limits in metres and radians and finite solver budgets.</summary>
    public ContactSolverSettings(double maximumPointTravel, double maximumAngularStep,
        double maximumPositionCorrection, double maximumOrientationCorrection,
        ContactGeometrySettings? geometry = null, ConstrainedSolverSettings? joints = null,
        double positionTolerance = 1e-8, double velocityTolerance = 1e-8, double impulseTolerance = 1e-10,
        int maximumActiveSetIterations = 128, int maximumProjectionIterations = 12, int travelSamples = 4)
    {
        ContactChecks.Positive(maximumPointTravel, nameof(maximumPointTravel));
        ContactChecks.Positive(maximumAngularStep, nameof(maximumAngularStep));
        ContactChecks.Positive(maximumPositionCorrection, nameof(maximumPositionCorrection));
        ContactChecks.Positive(maximumOrientationCorrection, nameof(maximumOrientationCorrection));
        ContactChecks.Positive(positionTolerance, nameof(positionTolerance));
        ContactChecks.Positive(velocityTolerance, nameof(velocityTolerance));
        ContactChecks.Positive(impulseTolerance, nameof(impulseTolerance));
        if (maximumActiveSetIterations < 1 || maximumProjectionIterations < 1 || travelSamples < 2 || travelSamples > 1024)
        { throw new ArgumentOutOfRangeException(nameof(maximumActiveSetIterations)); }
        Geometry = geometry ?? new();
        Joints = joints ?? ConstrainedSolverSettings.Default;
        if (positionTolerance < Geometry.PositionTolerance)
        { throw new ArgumentException("Contact position tolerance must cover the geometry search tolerance."); }
        MaximumPointTravel = maximumPointTravel;
        MaximumAngularStep = maximumAngularStep;
        MaximumPositionCorrection = maximumPositionCorrection;
        MaximumOrientationCorrection = maximumOrientationCorrection;
        PositionTolerance = positionTolerance;
        VelocityTolerance = velocityTolerance;
        ImpulseTolerance = impulseTolerance;
        MaximumActiveSetIterations = maximumActiveSetIterations;
        MaximumProjectionIterations = maximumProjectionIterations;
        TravelSamples = travelSamples;
    }
}
