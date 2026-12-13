using QuantumDynamix.Geometry;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

/// <summary>Center-of-mass pose, world linear velocity (m/s), and body-frame angular velocity (rad/s).</summary>
/// <remarks>Angular velocity is expressed in the rotating body frame. Default state has an invalid orientation.</remarks>
public readonly record struct RigidBodyState
{
    /// <summary>World pose of the centre-of-mass frame.</summary>
    public RigidPose3d Pose { get; }
    /// <summary>World velocity of the centre of mass in m/s.</summary>
    public Vector3d LinearVelocity { get; }
    /// <summary>Angular velocity in body axes, rad/s.</summary>
    public Vector3d BodyAngularVelocity { get; }

    /// <summary>Combines a world pose, world velocity in m/s and body angular rate in rad/s.</summary>
    public RigidBodyState(RigidPose3d pose, Vector3d linearVelocity, Vector3d bodyAngularVelocity)
    {
        pose.Validate(nameof(pose));
        Pose = pose;
        LinearVelocity = linearVelocity;
        BodyAngularVelocity = bodyAngularVelocity;
    }

    /// <summary>Angular velocity rotated to world axes, rad/s.</summary>
    public Vector3d WorldAngularVelocity => Pose.TransformDirection(BodyAngularVelocity);

    internal void Validate(string parameterName) => Pose.Validate(parameterName);
}
