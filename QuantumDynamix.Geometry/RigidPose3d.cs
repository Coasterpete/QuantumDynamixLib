using System;
using QuantumDynamix.Math;

namespace QuantumDynamix.Geometry;

/// <summary>World position in metres and a unit quaternion mapping body directions into world directions.</summary>
/// <remarks>Construction normalizes a nonzero orientation. The default struct value is not a valid pose.</remarks>
public readonly record struct RigidPose3d
{
    /// <summary>Point in the coordinate frame of the geometry.</summary>
    public Vector3d Position { get; }
    /// <summary>Unit rotation from local to world axes.</summary>
    public Quaterniond Orientation { get; }

    /// <summary>Stores the world origin in metres and normalizes the nonzero orientation.</summary>
    public RigidPose3d(Vector3d position, Quaterniond orientation)
    {
        Position = position;
        Orientation = orientation.Normalized();
    }

    /// <summary>Zero translation and identity orientation.</summary>
    public static RigidPose3d Identity => new(Vector3d.Zero, Quaterniond.Identity);

    /// <summary>Rotates a local point and adds the world translation in metres.</summary>
    public Vector3d TransformPoint(Vector3d bodyPoint) => Position + TransformDirection(bodyPoint);

    /// <summary>Rotates a local vector into world axes without translation.</summary>
    public Vector3d TransformDirection(Vector3d bodyDirection)
    {
        Validate(nameof(Orientation));
        return Orientation.Rotate(bodyDirection);
    }

    /// <summary>Subtracts the world translation and rotates into local coordinates.</summary>
    public Vector3d InverseTransformPoint(Vector3d worldPoint) =>
        InverseTransformDirection(worldPoint - Position);

    /// <summary>Rotates a world direction into local axes.</summary>
    public Vector3d InverseTransformDirection(Vector3d worldDirection)
    {
        Validate(nameof(Orientation));
        return Orientation.Conjugated().Rotate(worldDirection);
    }

    internal void Validate(string parameterName)
    {
        // All explicit constructors normalize; default(T) bypasses struct constructors.
        if (Orientation == default)
        {
            throw new ArgumentException("Pose must have a nonzero orientation; use RigidPose3d.Identity for identity.",
                parameterName);
        }
    }
}
