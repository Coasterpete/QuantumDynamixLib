using System;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

/// <summary>Instantaneous response of a two-ended suspension element in world axes.</summary>
/// <param name="LengthMetres">Current attachment separation in metres.</param>
/// <param name="ExtensionRateMetresPerSecond">Positive when the attachments move apart.</param>
/// <param name="LoadOnA">Force and COM torque at body A.</param>
/// <param name="LoadOnB">Force and COM torque at body B.</param>
/// <param name="ElasticEnergyJoules">Recoverable spring energy in joules.</param>
/// <param name="DissipatedPowerWatts">Nonnegative rate of viscous energy loss, in watts.</param>
public readonly record struct AxialSuspensionSample(double LengthMetres, double ExtensionRateMetresPerSecond,
    RigidBodyLoads LoadOnA, RigidBodyLoads LoadOnB, double ElasticEnergyJoules, double DissipatedPowerWatts);

/// <summary>A two-way linear spring and axial viscous damper between named body-local points.</summary>
/// <remarks>Supply its evaluated loads to the chosen time integrator at its requested states. The
/// law has a finite validated length range. It models an axial force, without lateral stiffness, travel
/// stop impacts or preload beyond the specified spring reference length.</remarks>
public sealed class AxialSuspension
{
    /// <summary>Gets attachment A's COM-relative offset in body A axes, in metres.</summary>
    public Vector3d AttachmentAInBody { get; }
    /// <summary>Gets attachment B's COM-relative offset in body B axes, in metres.</summary>
    public Vector3d AttachmentBInBody { get; }
    /// <summary>Gets the unloaded length in metres.</summary>
    public double RestLengthMetres { get; }
    /// <summary>Gets the axial stiffness in N/m.</summary>
    public double StiffnessNewtonsPerMetre { get; }
    /// <summary>Gets the damping coefficient in N·s/m.</summary>
    public double DampingNewtonSecondsPerMetre { get; }
    /// <summary>Gets the minimum supported positive travel length in metres.</summary>
    public double MinimumLengthMetres { get; }
    /// <summary>Gets the maximum supported travel length in metres.</summary>
    public double MaximumLengthMetres { get; }

    /// <summary>Defines an axial suspension element with explicit travel range.</summary>
    /// <param name="attachmentAInBody">COM-relative offset from body A, in body axes and metres.</param>
    /// <param name="attachmentBInBody">COM-relative offset from body B, in body axes and metres.</param>
    /// <param name="restLengthMetres">Positive finite unloaded length within the travel range.</param>
    /// <param name="stiffnessNewtonsPerMetre">Finite nonnegative linear stiffness.</param>
    /// <param name="dampingNewtonSecondsPerMetre">Finite nonnegative viscous coefficient.</param>
    /// <param name="minimumLengthMetres">Positive finite lower travel limit.</param>
    /// <param name="maximumLengthMetres">Finite upper travel limit above the lower limit.</param>
    public AxialSuspension(Vector3d attachmentAInBody, Vector3d attachmentBInBody, double restLengthMetres,
        double stiffnessNewtonsPerMetre, double dampingNewtonSecondsPerMetre, double minimumLengthMetres,
        double maximumLengthMetres)
    {
        if (!(minimumLengthMetres > 0) || !(maximumLengthMetres > minimumLengthMetres)
            || !(restLengthMetres >= minimumLengthMetres && restLengthMetres <= maximumLengthMetres)
            || !double.IsFinite(maximumLengthMetres) || !double.IsFinite(stiffnessNewtonsPerMetre)
            || !double.IsFinite(dampingNewtonSecondsPerMetre) || stiffnessNewtonsPerMetre < 0 || dampingNewtonSecondsPerMetre < 0)
        {
            throw new ArgumentException("Supply a positive travel range, a rest length within it, and nonnegative finite coefficients.");
        }
        AttachmentAInBody = attachmentAInBody;
        AttachmentBInBody = attachmentBInBody;
        RestLengthMetres = restLengthMetres;
        StiffnessNewtonsPerMetre = stiffnessNewtonsPerMetre;
        DampingNewtonSecondsPerMetre = dampingNewtonSecondsPerMetre;
        MinimumLengthMetres = minimumLengthMetres;
        MaximumLengthMetres = maximumLengthMetres;
    }

    /// <summary>Evaluates equal and opposite attachment forces and their COM torques.</summary>
    /// <param name="bodyA">Body A's pose and velocities.</param>
    /// <param name="bodyB">Body B's simultaneous pose and velocities.</param>
    /// <returns>Instantaneous loads and energy quantities.</returns>
    /// <exception cref="InvalidOperationException">The suspension length is outside the supported range.</exception>
    /// <exception cref="ArithmeticException">The spring or damper energy exceeds finite range.</exception>
    public AxialSuspensionSample Evaluate(RigidBodyState bodyA, RigidBodyState bodyB)
    {
        Vector3d armA = bodyA.Pose.TransformDirection(AttachmentAInBody);
        Vector3d armB = bodyB.Pose.TransformDirection(AttachmentBInBody);
        Vector3d separation = (bodyB.Pose.Position - bodyA.Pose.Position) + (armB - armA);
        double length = separation.Length;
        if (length < MinimumLengthMetres || length > MaximumLengthMetres)
        {
            throw new InvalidOperationException("Suspension length is outside the configured axial travel range.");
        }
        Vector3d axis = separation / length;
        Vector3d relative = (bodyB.LinearVelocity - bodyA.LinearVelocity)
            + (Vector3d.Cross(bodyB.WorldAngularVelocity, armB) - Vector3d.Cross(bodyA.WorldAngularVelocity, armA));
        double rate = Vector3d.Dot(relative, axis);
        double extension = length - RestLengthMetres;
        double elasticForce = StiffnessNewtonsPerMetre * extension;
        double viscousForce = DampingNewtonSecondsPerMetre * rate;
        double energy = 0.5 * elasticForce * extension;
        double loss = viscousForce * rate;
        if (!double.IsFinite(energy) || !double.IsFinite(loss))
        {
            throw new ArithmeticException("Suspension energy or dissipated power exceeds finite range.");
        }
        Vector3d force = axis * (elasticForce + viscousForce);
        return new(length, rate, new(force, Vector3d.Cross(armA, force)),
            new(-force, Vector3d.Cross(armB, -force)), energy, loss);
    }
}
