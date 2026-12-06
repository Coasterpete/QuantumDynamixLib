using System;
using System.Collections.Generic;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;

namespace QuantumDynamix.Telemetry;

/// <summary>Direction along the geometric station axis.</summary>
public enum TelemetryTraversalDirection
{
    /// <summary>No change of station at this instant.</summary>
    Stationary,
    /// <summary>Motion toward increasing station.</summary>
    IncreasingStation,
    /// <summary>Motion toward decreasing station.</summary>
    DecreasingStation
}

/// <summary>Chronological sample location, with optional route localization.</summary>
/// <param name="TimeSeconds">Accepted simulation time in seconds.</param>
/// <param name="StationMetres">Geometric station in metres, if available.</param>
/// <param name="PassIndex">Nonnegative caller-assigned traversal identifier.</param>
/// <param name="Direction">Instantaneous travel direction along the station axis.</param>
public readonly record struct TelemetryLocation(double TimeSeconds, double? StationMetres,
    long PassIndex = 0, TelemetryTraversalDirection Direction = TelemetryTraversalDirection.Stationary);

/// <summary>Motion of a seat or other sampled frame relative to the owning body.</summary>
/// <param name="PoseInBody">Origin in metres from the body COM and rotation from point axes into body axes.</param>
/// <param name="RelativeVelocityInBody">Origin's derivative in rotating body axes, m/s.</param>
/// <param name="RelativeAccelerationInBody">Origin's second derivative in rotating body axes, m/s².</param>
/// <param name="RelativeAngularVelocityInBody">Point-frame angular velocity relative to body, in body axes, rad/s.</param>
/// <param name="RelativeAngularAccelerationInBody">Derivative of relative angular velocity in body axes, rad/s².</param>
public readonly record struct PointMotionInBody(RigidPose3d PoseInBody, Vector3d RelativeVelocityInBody = default,
    Vector3d RelativeAccelerationInBody = default, Vector3d RelativeAngularVelocityInBody = default,
    Vector3d RelativeAngularAccelerationInBody = default);

/// <summary>Instantaneous kinematics and specific force at a seat, attachment, or other sampled frame.</summary>
/// <param name="Location">Chronological and optional station coordinates.</param>
/// <param name="WorldPose">Point origin (m) and orientation mapping local directions into world directions.</param>
/// <param name="WorldVelocity">Velocity in m/s.</param>
/// <param name="WorldCoordinateAcceleration">Coordinate acceleration in m/s².</param>
/// <param name="WorldAngularVelocity">Angular velocity in rad/s.</param>
/// <param name="WorldAngularAcceleration">Angular acceleration in rad/s².</param>
/// <param name="LocalSpecificForce">Coordinate acceleration minus gravity, in the point frame's axes, m/s².</param>
public readonly record struct PointTelemetrySample(TelemetryLocation Location, RigidPose3d WorldPose,
    Vector3d WorldVelocity, Vector3d WorldCoordinateAcceleration, Vector3d WorldAngularVelocity,
    Vector3d WorldAngularAcceleration, Vector3d LocalSpecificForce)
{
    /// <summary>Projects the time derivative of specific force into the rotating point frame.</summary>
    /// <param name="worldJerk">Time derivative of world coordinate acceleration in m/s³.</param>
    /// <param name="worldGravityRate">Time derivative of world gravity along the sample path, in m/s³.</param>
    /// <returns>Derivative of point-local specific-force components, in m/s³.</returns>
    public Vector3d LocalSpecificForceRate(Vector3d worldJerk, Vector3d worldGravityRate = default) =>
        WorldPose.InverseTransformDirection(worldJerk - worldGravityRate)
        - Vector3d.Cross(WorldPose.InverseTransformDirection(WorldAngularVelocity), LocalSpecificForce);
}

/// <summary>Evaluates point motion without maintaining trajectory history or assuming point axes equal track axes.</summary>
public static class PointTelemetry
{
    /// <summary>Samples a caller-specified seat or attachment from a constrained step's accepted endpoint.</summary>
    /// <param name="step">Accepted constrained step and its endpoint dynamics.</param>
    /// <param name="bodyIndex">Owning body index in this step's body order.</param>
    /// <param name="point">Motion relative to that body at the endpoint.</param>
    /// <param name="worldGravity">World gravity in m/s².</param>
    /// <param name="location">Location at the same accepted endpoint.</param>
    /// <returns>Instantaneous point kinematics and local specific force.</returns>
    public static PointTelemetrySample FromAcceptedStep(ConstrainedStepResult step, int bodyIndex,
        PointMotionInBody point, Vector3d worldGravity, TelemetryLocation location)
    {
        ArgumentNullException.ThrowIfNull(step);
        ArgumentOutOfRangeException.ThrowIfNegative(bodyIndex);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(bodyIndex, step.State.Bodies.Count);
        return Evaluate(step.State.Bodies[bodyIndex], step.AcceptedDynamics.Derivatives[bodyIndex],
            point, worldGravity, location);
    }

    /// <summary>Samples a point from a body state and its matching instantaneous derivatives.</summary>
    /// <param name="body">Accepted body state.</param>
    /// <param name="derivative">Instantaneous derivative at that state. Impact impulses cannot substitute for it.</param>
    /// <param name="point">Relative point motion in body coordinates.</param>
    /// <param name="worldGravity">World gravity in m/s².</param>
    /// <param name="location">Chronological location of the accepted state.</param>
    /// <returns>Instantaneous point kinematics and local specific force.</returns>
    public static PointTelemetrySample Evaluate(RigidBodyState body, RigidBodyDerivative derivative,
        PointMotionInBody point, Vector3d worldGravity, TelemetryLocation location)
    {
        body.Validate(nameof(body));
        point.PoseInBody.Validate(nameof(point));
        Validate(location);

        Vector3d arm = body.Pose.TransformDirection(point.PoseInBody.Position);
        Vector3d omega = body.WorldAngularVelocity;
        Vector3d alpha = body.Pose.TransformDirection(derivative.BodyAngularAcceleration);
        Vector3d relativeVelocity = body.Pose.TransformDirection(point.RelativeVelocityInBody);
        Vector3d relativeOmega = body.Pose.TransformDirection(point.RelativeAngularVelocityInBody);
        Vector3d acceleration = derivative.LinearAcceleration + Vector3d.Cross(alpha, arm)
            + Vector3d.Cross(omega, Vector3d.Cross(omega, arm))
            + 2 * Vector3d.Cross(omega, relativeVelocity)
            + body.Pose.TransformDirection(point.RelativeAccelerationInBody);
        RigidPose3d pose = new(body.Pose.Position + arm, body.Pose.Orientation * point.PoseInBody.Orientation);
        return new(location, pose, body.LinearVelocity + Vector3d.Cross(omega, arm) + relativeVelocity,
            acceleration, omega + relativeOmega, alpha + Vector3d.Cross(omega, relativeOmega)
            + body.Pose.TransformDirection(point.RelativeAngularAccelerationInBody),
            pose.InverseTransformDirection(acceleration - worldGravity));
    }

    private static void Validate(TelemetryLocation location)
    {
        if (!double.IsFinite(location.TimeSeconds) || location.StationMetres is double station && !double.IsFinite(station)
            || location.PassIndex < 0 || !Enum.IsDefined(location.Direction))
        {
            throw new ArgumentOutOfRangeException(nameof(location), "Supply a finite time and station with a valid traversal.");
        }
    }
}

/// <summary>A caller-defined scalar criterion measured at one accepted time.</summary>
/// <param name="TimeSeconds">Chronological sample time in seconds.</param>
/// <param name="Value">Signed scalar criterion in caller-chosen consistent units.</param>
public readonly record struct TelemetryCriterionSample(double TimeSeconds, double Value);

/// <summary>Interpolation between consecutive chronological scalar samples.</summary>
public enum TelemetryInterpolation
{
    /// <summary>Interpolate the supplied scalar linearly in time.</summary>
    Linear,
    /// <summary>Hold the earlier value until the next sample.</summary>
    HoldPrevious
}

/// <summary>Extrema and exposure estimated within the supplied finite observation interval.</summary>
/// <param name="Minimum">Smallest supplied value.</param>
/// <param name="Maximum">Largest supplied value.</param>
/// <param name="DurationAtOrAboveSeconds">Time at or above the given threshold, in seconds.</param>
/// <param name="ThresholdCrossingsSeconds">Times where the interpolated state changes from above to below or vice versa.</param>
public readonly record struct TelemetryExposure(double Minimum, double Maximum, double DurationAtOrAboveSeconds,
    IReadOnlyList<double> ThresholdCrossingsSeconds);

/// <summary>Estimates exposure under an explicit scalar interpolation policy.</summary>
public static class TelemetryExposureAnalysis
{
    /// <summary>Measures exposure from strictly time-ordered samples in one covered observation interval.</summary>
    /// <param name="samples">At least one sample. For combined axes, supply the scalar criterion evaluated at each sample.</param>
    /// <param name="threshold">Included boundary, in the same units as the supplied values.</param>
    /// <param name="interpolation">Interpolation of the scalar criterion between samples.</param>
    /// <returns>Extrema, estimated exposure duration, and crossing times within the supplied data interval.</returns>
    /// <remarks>Split gaps or discontinuities into separate observation intervals as appropriate. The estimates
    /// describe the supplied interpolation. They do not bound unobserved extrema between samples.</remarks>
    public static TelemetryExposure Measure(ReadOnlySpan<TelemetryCriterionSample> samples, double threshold,
        TelemetryInterpolation interpolation = TelemetryInterpolation.Linear)
    {
        ArgumentOutOfRangeException.ThrowIfZero(samples.Length);
        if (!double.IsFinite(threshold) || !Enum.IsDefined(interpolation))
        {
            throw new ArgumentException("Supply a finite threshold and a supported interpolation.");
        }

        double min = samples[0].Value, max = min, duration = 0;
        var crossings = new List<double>();
        for (int i = 0; i < samples.Length; i++)
        {
            TelemetryCriterionSample current = samples[i];
            if (!double.IsFinite(current.TimeSeconds) || !double.IsFinite(current.Value))
            {
                throw new ArgumentException("Samples must be finite.", nameof(samples));
            }
            min = System.Math.Min(min, current.Value);
            max = System.Math.Max(max, current.Value);
            if (i == 0) { continue; }

            TelemetryCriterionSample previous = samples[i - 1];
            double dt = current.TimeSeconds - previous.TimeSeconds;
            if (!(dt > 0) || !double.IsFinite(dt))
            {
                throw new ArgumentException("Sample times must be strictly increasing with finite intervals.", nameof(samples));
            }
            bool wasAbove = previous.Value >= threshold;
            bool isAbove = current.Value >= threshold;
            if (wasAbove == isAbove)
            {
                if (wasAbove) { duration += dt; }
                continue;
            }
            double fraction = interpolation == TelemetryInterpolation.Linear
                ? CrossingFraction(previous.Value, current.Value, threshold) : 1;
            crossings.Add(previous.TimeSeconds + fraction * dt);
            duration += (wasAbove ? fraction : 1 - fraction) * dt;
        }
        if (!double.IsFinite(duration))
        {
            throw new ArithmeticException("Exposure duration exceeds finite range.");
        }
        return new(min, max, duration, crossings.AsReadOnly());
    }

    private static double CrossingFraction(double a, double b, double threshold)
    {
        double difference = b - a;
        if (double.IsFinite(difference)) { return (threshold - a) / difference; }
        return (0.5 * threshold - 0.5 * a) / (0.5 * b - 0.5 * a);
    }
}
