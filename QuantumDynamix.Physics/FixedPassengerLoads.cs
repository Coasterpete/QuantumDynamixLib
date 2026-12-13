using System;
using System.Collections.Generic;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

/// <summary>A fixed passenger mass and its center pose in the car authoring datum, in kg and metres.</summary>
/// <param name="MassKilograms">Positive finite mass.</param>
/// <param name="CenterInCar">Pose of the passenger center and inertia axes in the car datum.</param>
/// <param name="CentroidalInertia">Physical inertia tensor about the passenger center in passenger axes, in kg*m^2.
/// The zero tensor specifies a point mass.</param>
public readonly record struct FixedPassengerLoad(double MassKilograms, RigidPose3d CenterInCar,
    Matrix3x3d CentroidalInertia = default);

/// <summary>Loaded mass properties in car axes, and the loaded center in the original car datum.</summary>
public readonly record struct FixedPassengerMassProperties(RigidBodyMassProperties Body, Vector3d CenterInCar)
{
    /// <summary>Expresses an existing car-datum point relative to the new COM, without changing its orientation.</summary>
    public Vector3d ToCenterRelative(Vector3d pointInCar) => pointInCar - CenterInCar;
}

/// <summary>Rigid aggregation of fixed individual passenger masses.</summary>
public static class FixedPassengerLoads
{
    /// <summary>Combines the empty body and fixed loads using the parallel-axis theorem.</summary>
    /// <remarks>All offsets are in metres. Empty-body inertia is in car axes about the empty COM.
    /// Inputs should use a local car datum. Throws if a physical input is invalid or the result exceeds finite range.</remarks>
    public static FixedPassengerMassProperties Combine(RigidBodyMassProperties emptyBody, Vector3d emptyCenterInCar,
        IReadOnlyList<FixedPassengerLoad> passengers)
    {
        ArgumentNullException.ThrowIfNull(emptyBody);
        ArgumentNullException.ThrowIfNull(passengers);
        if (passengers.Count == 0) { return new(emptyBody, emptyCenterInCar); }

        var loads = new FixedPassengerLoad[passengers.Count];
        double mass = emptyBody.Mass;
        Vector3d centerOffset = default;
        for (int i = 0; i < loads.Length; i++)
        {
            FixedPassengerLoad load = loads[i] = passengers[i];
            if (!double.IsFinite(load.MassKilograms) || load.MassKilograms <= 0)
            { throw new ArgumentOutOfRangeException(nameof(passengers), "Passenger masses must be finite and positive."); }
            load.CenterInCar.Validate(nameof(passengers));
            mass += load.MassKilograms;
            if (!double.IsFinite(mass)) { throw new ArithmeticException("Loaded mass exceeds finite range."); }
            Vector3d offset = load.CenterInCar.Position - emptyCenterInCar;
            centerOffset += (offset - centerOffset) * (load.MassKilograms / mass);
        }

        Vector3d diagonal = default;
        Vector3d offDiagonal = default;
        Accumulate(emptyBody.Mass, -centerOffset, emptyBody.BodyInertia);
        foreach (FixedPassengerLoad load in loads)
        {
            Matrix3x3d rotated = default;
            if (load.CentroidalInertia != default)
            {
                _ = new Cholesky3x3(load.CentroidalInertia);
                Vector3d x = load.CenterInCar.TransformDirection(Vector3d.UnitX);
                Vector3d y = load.CenterInCar.TransformDirection(Vector3d.UnitY);
                Vector3d z = load.CenterInCar.TransformDirection(Vector3d.UnitZ);
                var rotation = new Matrix3x3d(x.X, y.X, z.X, x.Y, y.Y, z.Y, x.Z, y.Z, z.Z);
                rotated = rotation * load.CentroidalInertia * rotation.Transposed();
            }
            Accumulate(load.MassKilograms, (load.CenterInCar.Position - emptyCenterInCar) - centerOffset, rotated);
        }

        return new(new(mass, new(diagonal.X, offDiagonal.X, offDiagonal.Y,
            offDiagonal.X, diagonal.Y, offDiagonal.Z, offDiagonal.Y, offDiagonal.Z, diagonal.Z)),
            emptyCenterInCar + centerOffset);

        void Accumulate(double componentMass, Vector3d displacement, Matrix3x3d inertia)
        {
            // Scaling by sqrt(m) before forming products avoids losing m*d*d through an intermediate overflow.
            Vector3d d = displacement * System.Math.Sqrt(componentMass);
            diagonal += new Vector3d(inertia.M11 + d.Y * d.Y + d.Z * d.Z,
                inertia.M22 + d.X * d.X + d.Z * d.Z, inertia.M33 + d.X * d.X + d.Y * d.Y);
            offDiagonal += new Vector3d(inertia.M12 * 0.5 + inertia.M21 * 0.5 - d.X * d.Y,
                inertia.M13 * 0.5 + inertia.M31 * 0.5 - d.X * d.Z,
                inertia.M23 * 0.5 + inertia.M32 * 0.5 - d.Y * d.Z);
        }
    }
}
