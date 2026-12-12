using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

public enum ContactSolveFailure
{
    UnsupportedFeature, AmbiguousContact, GeometryUnresolved, InvalidPatch, MaterialSideMismatch,
    InconsistentInitialState, IndeterminateReactions, LinearSolve, ActiveSetLimit, PositionProjection,
    StepResolution, NumericalFailure, CompressionLimit, MixedFormulations
}

/// <summary>A failed query or step never returns separation or an advanced state as a substitute.</summary>
public sealed class ContactSolveException : InvalidOperationException
{
    public ContactSolveFailure Failure { get; }
    public string Stage { get; }
    public string? WheelId { get; }
    public string? PatchId { get; }
    public int Iterations { get; }
    public double Residual { get; }
    /// <summary>Ordered bindings for interpreting contact rows after the joint rows in a failed solve.</summary>
    public ReadOnlyCollection<WheelRailPair> InvolvedPairs { get; }
    internal string Explanation { get; }

    internal ContactSolveException(ContactSolveFailure failure, string stage, string message,
        string? wheelId = null, string? patchId = null, int iterations = 0, double residual = 0, Exception? inner = null,
        IEnumerable<WheelRailPair>? involvedPairs = null)
        : base($"{stage}: {message} Wheel={wheelId}; patch={patchId}; iterations={iterations}; residual={residual:E6}.", inner)
    {
        Failure = failure;
        Stage = stage;
        WheelId = wheelId;
        PatchId = patchId;
        Iterations = iterations;
        Residual = residual;
        Explanation = message;
        InvolvedPairs = Array.AsReadOnly(involvedPairs?.ToArray() ?? Array.Empty<WheelRailPair>());
    }
}

/// <summary>A local smooth contact branch. Normal points out of rail material toward the wheel.
/// Gap is signed metres; velocity is wheel material-point velocity (rail stationary), m/s.</summary>
public readonly record struct WheelRailContactSample(string WheelId, string PatchId, string RailId, int BodyIndex,
    double HeartlineStation, double ProfileParameter, Vector3d RailPoint, Vector3d WheelPoint,
    Vector3d Normal, double Gap, Vector3d RelativeVelocity, double NormalVelocity,
    double TangencyResidual, int Evaluations);

public sealed class WheelRailGeometryResult
{
    public ReadOnlyCollection<WheelRailContactSample> Contacts { get; }
    internal WheelRailGeometryResult(WheelRailContactSample[] contacts) => Contacts = Array.AsReadOnly(contacts);
}

/// <summary>Physical discrete impulse on the wheel body in N*s and its world angular impulse about its COM.
/// AverageForce is impulse/step in N, not an instantaneous impact force.</summary>
public readonly record struct WheelRailContactImpulse(WheelRailContactSample Geometry, double NormalImpulse,
    Vector3d WorldImpulse, Vector3d WorldAngularImpulse, Vector3d AverageForce, Vector3d AverageTorque);

/// <summary>Discrete world impulse on joint body A (N*s), with world COM angular impulses (N*m*s).</summary>
public readonly record struct SphericalJointImpulse(Vector3d ImpulseOnA, Vector3d AngularImpulseOnA, Vector3d AngularImpulseOnB)
{
    public Vector3d ImpulseOnB => -ImpulseOnA;
}

/// <summary>Residuals: gap m, joint slip and discrete feasibility m/s, negative impulse N*s;
/// complementarity is scaled, as is the linear backward error. Pivot is dimensionless.</summary>
public readonly record struct ContactStepDiagnostics(int ActiveSetIterations, int PositionProjectionIterations,
    double MinimumGap, double MaximumJointGap, double MaximumJointSlip,
    double MaximumVelocityViolation, double MaximumNegativeImpulse, double ScaledComplementarityResidual,
    double LinearSolveRelativeResidual, double MomentumRelativeResidual, double MinimumScaledPivot)
{
    /// <summary>Maximum accepted directed-axle misalignment (rad).</summary>
    public double MaximumJointAngularGap { get; internal init; }
    /// <summary>Maximum accepted hinge alignment-row rate norm (1/s).</summary>
    public double MaximumJointAngularSlip { get; internal init; }
    /// <summary>Largest scalar angular equality residual in the physical impulse solve (1/s).
    /// MaximumVelocityViolation continues to contain only metre-per-second rows.</summary>
    public double MaximumAngularVelocityViolation { get; internal init; }
    /// <summary>Maximum physical-solve row violation divided by its own dimensional tolerance.</summary>
    public double ScaledVelocityViolation { get; internal init; }
}

/// <summary>Changes introduced by numerical endpoint projection about the specified world datum.</summary>
/// <param name="WorldMomentDatum">World point used for angular momentum, in metres.</param>
/// <param name="WorldLinearMomentumChange">Accepted minus predicted linear momentum, in N·s.</param>
/// <param name="WorldAngularMomentumChange">Accepted minus predicted angular momentum about the datum, in N·m·s.</param>
/// <param name="KineticEnergyChange">Accepted minus predicted kinetic energy, in joules.</param>
public readonly record struct ContactProjectionBalance(Vector3d WorldMomentDatum, Vector3d WorldLinearMomentumChange,
    Vector3d WorldAngularMomentumChange, double KineticEnergyChange);

public sealed class ContactStepResult
{
    private readonly MultibodySystem dynamics;
    internal bool ReactionRankResolved { get; }
    public MultibodyState State { get; }
    /// <summary>Predicted endpoint after the physical impulse and pose advance, before endpoint projection.</summary>
    public MultibodyState UnprojectedState { get; }
    /// <summary>Geometry at the impulse solve (start configuration), not relocated endpoint impulses.</summary>
    public ReadOnlyCollection<WheelRailContactImpulse> ContactImpulses { get; }
    public ReadOnlyCollection<WheelRailContactSample> AcceptedContacts { get; }
    public ReadOnlyCollection<SphericalJointImpulse> JointImpulses { get; }
    public ReadOnlyCollection<RevoluteJointImpulse> RevoluteJointImpulses { get; }
    public ReadOnlyCollection<RigidBodyLoads> AverageConstraintLoads { get; }
    /// <summary>Purely numerical endpoint position/orientation/velocity corrections; never physical loads.</summary>
    public ReadOnlyCollection<BodyProjectionCorrection> NumericalCorrections { get; }
    public ContactStepDiagnostics Diagnostics { get; }

    internal ContactStepResult(MultibodySystem dynamics, MultibodyState state, MultibodyState unprojectedState,
        WheelRailContactImpulse[] contacts,
        WheelRailContactSample[] accepted, SphericalJointImpulse[] joints, RevoluteJointImpulse[] revoluteJoints, RigidBodyLoads[] averageLoads,
        BodyProjectionCorrection[] corrections, ContactStepDiagnostics diagnostics, bool reactionRankResolved = true)
    {
        this.dynamics = dynamics;
        State = state;
        UnprojectedState = unprojectedState;
        ContactImpulses = Array.AsReadOnly(contacts);
        AcceptedContacts = Array.AsReadOnly(accepted);
        JointImpulses = Array.AsReadOnly(joints);
        RevoluteJointImpulses = Array.AsReadOnly(revoluteJoints);
        AverageConstraintLoads = Array.AsReadOnly(averageLoads);
        NumericalCorrections = Array.AsReadOnly(corrections);
        Diagnostics = diagnostics;
        ReactionRankResolved = reactionRankResolved;
    }

    /// <summary>Measures the momentum and kinetic energy changes due to endpoint pose and velocity correction.</summary>
    /// <remarks>Uses the same masses and body inertias as the step. Choose a datum near the modeled bodies
    /// to limit cancellation in world moment arms. The energy change accounts for kinetic energy only.</remarks>
    public ContactProjectionBalance MeasureNumericalProjection(Vector3d worldMomentDatum)
    {
        Vector3d linear = default, angular = default;
        double energy = 0;
        for (int i = 0; i < dynamics.Bodies.Count; i++)
        {
            RigidBodyMassProperties mass = dynamics.Bodies[i];
            RigidBodyState before = UnprojectedState.Bodies[i], after = State.Bodies[i];
            Vector3d deltaP = mass.Mass * (after.LinearVelocity - before.LinearVelocity);
            linear += deltaP;
            angular += RigidBodyDynamics.AngularMomentum(mass, after) - RigidBodyDynamics.AngularMomentum(mass, before)
                + Vector3d.Cross(before.Pose.Position - worldMomentDatum, deltaP)
                + Vector3d.Cross(after.Pose.Position - before.Pose.Position, mass.Mass * after.LinearVelocity);
            energy += 0.5 * (Vector3d.Dot(after.LinearVelocity + before.LinearVelocity, deltaP)
                + Vector3d.Dot(after.BodyAngularVelocity + before.BodyAngularVelocity,
                    mass.BodyInertia * (after.BodyAngularVelocity - before.BodyAngularVelocity)));
        }
        if (!double.IsFinite(energy)) { throw new ArithmeticException("Projection energy exceeds the finite double range."); }
        return new(worldMomentDatum, linear, angular, energy);
    }
}

/// <summary>Frictionless motion and invariant whole-system contact impulse from a discrete step.</summary>
/// <remarks>The mass-metric velocity projection is strictly convex when the feasible set is nonempty.
/// The joint and wheel reactions that produce it can be nonunique. Individual results are available only
/// when their tight-row rank resolves. The reported total excludes numerical endpoint corrections.</remarks>
public sealed class FrictionlessContactMotionStep
{
    private readonly ContactStepResult step;

    internal FrictionlessContactMotionStep(ContactStepResult step, Vector3d worldMomentDatum)
    {
        this.step = step;
        WorldMomentDatum = worldMomentDatum;
        Vector3d total = default;
        Vector3d moment = default;
        foreach (var impulse in step.ContactImpulses)
        {
            total += impulse.WorldImpulse;
            moment += Vector3d.Cross(impulse.Geometry.WheelPoint - worldMomentDatum, impulse.WorldImpulse);
        }
        WorldContactImpulse = total;
        WorldContactAngularImpulse = moment;
    }

    public MultibodyState State => step.State;
    /// <inheritdoc cref="ContactStepResult.UnprojectedState"/>
    public MultibodyState UnprojectedState => step.UnprojectedState;
    /// <inheritdoc cref="ContactStepResult.MeasureNumericalProjection"/>
    public ContactProjectionBalance MeasureNumericalProjection(Vector3d worldMomentDatum) => step.MeasureNumericalProjection(worldMomentDatum);
    public ReadOnlyCollection<WheelRailContactSample> AcceptedContacts => step.AcceptedContacts;
    public ReadOnlyCollection<BodyProjectionCorrection> NumericalCorrections => step.NumericalCorrections;
    public ContactStepDiagnostics Diagnostics => step.Diagnostics;
    /// <summary>Individual contact and joint reactions, or null when redundant or unresolved.</summary>
    public ContactStepResult? ResolvedReactions => step.ReactionRankResolved ? step : null;
    /// <summary>Whole-system world contact impulse in N*s.</summary>
    public Vector3d WorldContactImpulse { get; }
    /// <summary>Whole-system contact angular impulse about the world datum, in N*m*s.</summary>
    public Vector3d WorldContactAngularImpulse { get; }
    public Vector3d WorldMomentDatum { get; }
}

/// <summary>Outcome of an all-solutions check for a frozen rigid Coulomb impulse problem.</summary>
public enum CoulombImpulseStatus { ProvenUniqueMotion, BoundedMotion, UnresolvedMotion, UnresolvedCoverage, NumericalFailure, MateriallyNonuniqueMotion }

/// <summary>Evidence about individual contact reactions. A valid resultant does not imply individual identifiability.</summary>
public enum CoulombReactionEvidence { Unresolved, Indeterminate }

/// <summary>Certified frozen-row velocity and whole-system linear contact impulse, where resolved.</summary>
/// <remarks>An impulse certificate has fixed poses. Continuous travel, event order, and global candidate
/// completeness require separate evidence before advancing simulation. No per-wheel impulse is selected.</remarks>
public sealed class CoulombImpulseCertificate
{
    public CoulombImpulseStatus Status { get; }
    public MultibodyState? PostImpulseVelocityState { get; }
    public Vector3d? WorldContactImpulse { get; }
    /// <summary>Maximum position-independent velocity deviation in m/s, including binary64 publication error.</summary>
    public double? MaximumLinearVelocityDeviation { get; }
    /// <summary>Maximum body angular velocity deviation in rad/s, including binary64 publication error.</summary>
    public double? MaximumAngularVelocityDeviation { get; }
    /// <summary>Whole-system impulse radius about the published vector, in N*s, when identified.</summary>
    public double? WorldContactImpulseUncertainty { get; }
    public CoulombReactionEvidence ReactionEvidence { get; }
    public int VerificationWorkUsed { get; }
    public string? Diagnostic { get; }

    internal CoulombImpulseCertificate(CoulombImpulseStatus status, int work, string? diagnostic = null,
        MultibodyState? state = null, Vector3d? resultant = null, CoulombReactionEvidence reactions = CoulombReactionEvidence.Unresolved,
        double? linearDeviation = null, double? angularDeviation = null, double? impulseUncertainty = null)
    {
        (Status, VerificationWorkUsed, Diagnostic, PostImpulseVelocityState, WorldContactImpulse, ReactionEvidence) =
            (status, work, diagnostic, state, resultant, reactions);
        (MaximumLinearVelocityDeviation, MaximumAngularVelocityDeviation, WorldContactImpulseUncertainty) =
            (linearDeviation, angularDeviation, impulseUncertainty);
    }
}
