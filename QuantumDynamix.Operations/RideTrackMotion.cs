using QuantumDynamix.Geometry;
using QuantumDynamix.Math;

namespace QuantumDynamix.Operations;

/// <summary>Rigid pose and time derivatives expressed in a stated containing frame.</summary>
/// <param name="Pose">Origin in containing-frame metres and orientation from body into that frame.</param>
/// <param name="LinearVelocityMetresPerSecond">Origin velocity in containing-frame coordinates.</param>
/// <param name="LinearAccelerationMetresPerSecondSquared">Origin coordinate acceleration in containing-frame coordinates.</param>
/// <param name="AngularVelocityRadiansPerSecond">Angular velocity in containing-frame coordinates.</param>
/// <param name="AngularAccelerationRadiansPerSecondSquared">Angular velocity derivative in containing-frame coordinates.</param>
public readonly record struct RideBodyKinematics(RigidPose3d Pose, Vector3d LinearVelocityMetresPerSecond = default,
    Vector3d LinearAccelerationMetresPerSecondSquared = default, Vector3d AngularVelocityRadiansPerSecond = default,
    Vector3d AngularAccelerationRadiansPerSecondSquared = default);

/// <summary>Accepted moving assembly pose and prescribed world-motion derivatives at one instant.</summary>
/// <param name="State">Assembly pose and simulated dock state.</param>
/// <param name="OriginLinearVelocityMetresPerSecond">World velocity of the assembly origin.</param>
/// <param name="OriginLinearAccelerationMetresPerSecondSquared">World coordinate acceleration of the assembly origin.</param>
/// <param name="AngularVelocityRadiansPerSecond">Assembly angular velocity in world axes.</param>
/// <param name="AngularAccelerationRadiansPerSecondSquared">Assembly angular acceleration in world axes.</param>
public readonly record struct RideTrackMotion(RideTrackPose State, Vector3d OriginLinearVelocityMetresPerSecond = default,
    Vector3d OriginLinearAccelerationMetresPerSecondSquared = default, Vector3d AngularVelocityRadiansPerSecond = default,
    Vector3d AngularAccelerationRadiansPerSecondSquared = default)
{
    /// <summary>Transforms prescribed vehicle kinematics relative to the assembly into world coordinates.</summary>
    /// <param name="vehicle">Vehicle state and relative time derivatives in moving assembly axes.</param>
    /// <returns>World pose, angular rates, and linear kinematics for the same vehicle state.</returns>
    /// <remarks>Use a stationary pose with zero motion derivatives at a settled dock. During travel, provide pose and derivatives from the same prescribed assembly state and time. This is a kinematic composition for Levels A and B.</remarks>
    /// <exception cref="System.ArgumentOutOfRangeException">A pose is invalid or the combined kinematics exceed finite double range.</exception>
    public RideBodyKinematics Carry(RideBodyKinematics vehicle)
    {
        RigidPose3d carriedPose = State.Carry(vehicle.Pose);
        Vector3d arm = State.Pose.TransformDirection(vehicle.Pose.Position);
        Vector3d relativeVelocity = State.Pose.TransformDirection(vehicle.LinearVelocityMetresPerSecond);
        Vector3d relativeAcceleration = State.Pose.TransformDirection(vehicle.LinearAccelerationMetresPerSecondSquared);
        Vector3d relativeAngularVelocity = State.Pose.TransformDirection(vehicle.AngularVelocityRadiansPerSecond);
        Vector3d relativeAngularAcceleration = State.Pose.TransformDirection(vehicle.AngularAccelerationRadiansPerSecondSquared);

        Vector3d spin = AngularVelocityRadiansPerSecond;
        Vector3d spinAcceleration = AngularAccelerationRadiansPerSecondSquared;
        Vector3d offsetVelocity = Vector3d.Cross(spin, arm);
        Vector3d linearVelocity = OriginLinearVelocityMetresPerSecond + offsetVelocity + relativeVelocity;
        Vector3d linearAcceleration = OriginLinearAccelerationMetresPerSecondSquared + Vector3d.Cross(spinAcceleration, arm)
            + Vector3d.Cross(spin, offsetVelocity) + 2 * Vector3d.Cross(spin, relativeVelocity) + relativeAcceleration;
        Vector3d angularVelocity = spin + relativeAngularVelocity;
        Vector3d angularAcceleration = spinAcceleration + Vector3d.Cross(spin, relativeAngularVelocity) + relativeAngularAcceleration;
        return new(carriedPose, linearVelocity, linearAcceleration, angularVelocity, angularAcceleration);
    }
}
