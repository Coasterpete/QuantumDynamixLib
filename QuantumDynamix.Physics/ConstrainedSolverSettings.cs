using System;

namespace QuantumDynamix.Physics;

/// <summary>Immutable provisional numerical controls; these do not establish application accuracy requirements.</summary>
/// <remarks>Position/velocity tolerances bound each joint's Euclidean error in m and m/s. Newton uses a
/// dimensionless infinity norm, scaled per body by the maximum of its velocity scale floor, initial speed,
/// and predicted velocity change. Linear tolerance is a scaled normwise backward error. MinimumScaledPivot
/// bounds Cholesky pivots after unit-diagonal scaling and relative LU pivots after row scaling.</remarks>
public sealed class ConstrainedSolverSettings
{
    /// <summary>Shared immutable numerical defaults.</summary>
    public static ConstrainedSolverSettings Default { get; } = new();

    /// <summary>Numerical limits on angular constraint errors.</summary>
    public AngularConstraintSettings AngularConstraints { get; }
    /// <summary>Maximum positional residual in metres.</summary>
    public double PositionTolerance { get; }
    /// <summary>Linear velocity residual limit in m/s.</summary>
    public double VelocityTolerance { get; }
    /// <summary>Dimensionless scaled Newton residual limit.</summary>
    public double NonlinearTolerance { get; }
    /// <summary>Scaled normwise backward error limit.</summary>
    public double LinearSolveTolerance { get; }
    /// <summary>Dimensionless lower bound on acceptable scaled pivots.</summary>
    public double MinimumScaledPivot { get; }
    /// <summary>Positive velocity scale floor in m/s.</summary>
    public double LinearVelocityScale { get; }
    /// <summary>Positive angular rate scale floor in rad/s.</summary>
    public double AngularVelocityScale { get; }
    /// <summary>Relative step for numerical differentiation.</summary>
    public double FiniteDifferenceStep { get; }
    /// <summary>Maximum Newton iterations per solve.</summary>
    public int MaxNonlinearIterations { get; }
    /// <summary>Maximum iterations for a constraint projection.</summary>
    public int MaxProjectionIterations { get; }
    /// <summary>Trial limit for line search.</summary>
    public int MaxLineSearchIterations { get; }

    /// <summary>Validates positive solve tolerances, velocity scales and iteration limits.</summary>
    public ConstrainedSolverSettings(
        double positionTolerance = 1e-10,
        double velocityTolerance = 1e-10,
        double nonlinearTolerance = 1e-11,
        double linearSolveTolerance = 1e-11,
        double minimumScaledPivot = 1e-12,
        double linearVelocityScale = 1,
        double angularVelocityScale = 1,
        double finiteDifferenceStep = 6e-6,
        int maxNonlinearIterations = 20,
        int maxProjectionIterations = 12,
        int maxLineSearchIterations = 12)
        : this(AngularConstraintSettings.Default, positionTolerance, velocityTolerance, nonlinearTolerance,
            linearSolveTolerance, minimumScaledPivot, linearVelocityScale, angularVelocityScale, finiteDifferenceStep,
            maxNonlinearIterations, maxProjectionIterations, maxLineSearchIterations)
    {
    }

    /// <summary>Validates positive solve tolerances, velocity scales and iteration limits.</summary>
    public ConstrainedSolverSettings(AngularConstraintSettings angularConstraints,
        double positionTolerance = 1e-10, double velocityTolerance = 1e-10,
        double nonlinearTolerance = 1e-11, double linearSolveTolerance = 1e-11,
        double minimumScaledPivot = 1e-12, double linearVelocityScale = 1, double angularVelocityScale = 1,
        double finiteDifferenceStep = 6e-6, int maxNonlinearIterations = 20,
        int maxProjectionIterations = 12, int maxLineSearchIterations = 12)
    {
        ArgumentNullException.ThrowIfNull(angularConstraints);
        AngularConstraints = angularConstraints;
        RequirePositive(positionTolerance, nameof(positionTolerance));
        RequirePositive(velocityTolerance, nameof(velocityTolerance));
        RequirePositive(nonlinearTolerance, nameof(nonlinearTolerance));
        RequirePositive(linearSolveTolerance, nameof(linearSolveTolerance));
        RequirePositive(minimumScaledPivot, nameof(minimumScaledPivot));
        RequirePositive(linearVelocityScale, nameof(linearVelocityScale));
        RequirePositive(angularVelocityScale, nameof(angularVelocityScale));
        RequirePositive(finiteDifferenceStep, nameof(finiteDifferenceStep));
        if (minimumScaledPivot >= 1)
        {
            throw new ArgumentOutOfRangeException(nameof(minimumScaledPivot), "The scaled pivot floor must be below one.");
        }

        if (finiteDifferenceStep >= 1)
        {
            throw new ArgumentOutOfRangeException(nameof(finiteDifferenceStep), "The relative difference step must be below one.");
        }

        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxNonlinearIterations);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxProjectionIterations);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxLineSearchIterations);
        PositionTolerance = positionTolerance;
        VelocityTolerance = velocityTolerance;
        NonlinearTolerance = nonlinearTolerance;
        LinearSolveTolerance = linearSolveTolerance;
        MinimumScaledPivot = minimumScaledPivot;
        LinearVelocityScale = linearVelocityScale;
        AngularVelocityScale = angularVelocityScale;
        FiniteDifferenceStep = finiteDifferenceStep;
        MaxNonlinearIterations = maxNonlinearIterations;
        MaxProjectionIterations = maxProjectionIterations;
        MaxLineSearchIterations = maxLineSearchIterations;
    }

    private static void RequirePositive(double value, string name)
    {
        if (!double.IsFinite(value) || value <= 0)
        {
            throw new ArgumentOutOfRangeException(name, "Control must be finite and positive.");
        }
    }
}
