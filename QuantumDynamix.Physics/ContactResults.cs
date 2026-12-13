using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

/// <summary>Reason the requested contact result could not be established.</summary>
public enum ContactSolveFailure
{
    /// <summary>Contact lies outside the supported smooth feature domain.</summary>
    UnsupportedFeature,
    /// <summary>More than one candidate could represent the interaction.</summary>
    AmbiguousContact,
    /// <summary>The geometry search could establish neither a usable witness nor separation.</summary>
    GeometryUnresolved,
    /// <summary>Patch geometry failed its domain checks.</summary>
    InvalidPatch,
    /// <summary>The witness conflicts with the authored material orientation.</summary>
    MaterialSideMismatch,
    /// <summary>Initial data violate the required constraints.</summary>
    InconsistentInitialState,
    /// <summary>An individual reaction split cannot be identified.</summary>
    IndeterminateReactions,
    /// <summary>The linear system failed its numerical acceptance checks.</summary>
    LinearSolve,
    /// <summary>The active-set iteration budget was exhausted.</summary>
    ActiveSetLimit,
    /// <summary>Pose correction failed to satisfy the constraints.</summary>
    PositionProjection,
    /// <summary>Motion exceeds the discrete step controls.</summary>
    StepResolution,
    /// <summary>A numerical check failed. No successful result can be inferred.</summary>
    NumericalFailure,
    /// <summary>Compression exceeds the declared physical range.</summary>
    CompressionLimit,
    /// <summary>Incompatible contact laws were requested together.</summary>
    MixedFormulations
}

/// <summary>A failed query or step never returns separation or an advanced state as a substitute.</summary>
public sealed class ContactSolveException : InvalidOperationException
{
    /// <summary>Failure classification or detail for the attempted operation.</summary>
    public ContactSolveFailure Failure { get; }
    /// <summary>Calculation stage at which the failure was detected.</summary>
    public string Stage { get; }
    /// <summary>Affected wheel identifier when available.</summary>
    public string? WheelId { get; }
    /// <summary>Affected search patch identifier when available.</summary>
    public string? PatchId { get; }
    /// <summary>Iterations completed at the failed stage.</summary>
    public int Iterations { get; }
    /// <summary>Stage-specific numerical discrepancy in the units of the failed check.</summary>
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

/// <summary>Local geometry witnesses for the explicitly bound pairs.</summary>
public sealed class WheelRailGeometryResult
{
    /// <summary>Results for the evaluated contacts in binding order.</summary>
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
    /// <summary>World impulse on body B in NÂ·s.</summary>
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

/// <summary>Accepted discrete rigid step with physical impulses and separate numerical corrections.</summary>
public sealed class ContactStepResult
{
    private readonly MultibodySystem dynamics;
    internal bool ReactionRankResolved { get; }
    /// <summary>Accepted endpoint with constraints restored.</summary>
    public MultibodyState State { get; }
    /// <summary>Predicted endpoint after the physical impulse and pose advance, before endpoint projection.</summary>
    public MultibodyState UnprojectedState { get; }
    /// <summary>Geometry at the impulse solve (start configuration), not relocated endpoint impulses.</summary>
    public ReadOnlyCollection<WheelRailContactImpulse> ContactImpulses { get; }
    /// <summary>Contacts reevaluated at the corrected endpoint.</summary>
    public ReadOnlyCollection<WheelRailContactSample> AcceptedContacts { get; }
    /// <summary>Spherical joint impulses in system joint order.</summary>
    public ReadOnlyCollection<SphericalJointImpulse> JointImpulses { get; }
    /// <summary>Hinge impulses in system revolute joint order.</summary>
    public ReadOnlyCollection<RevoluteJointImpulse> RevoluteJointImpulses { get; }
    /// <summary>Physical impulse divided by step duration, in N and NÂ·m. Excludes projection.</summary>
    public ReadOnlyCollection<RigidBodyLoads> AverageConstraintLoads { get; }
    /// <summary>Purely numerical endpoint position/orientation/velocity corrections; never physical loads.</summary>
    public ReadOnlyCollection<BodyProjectionCorrection> NumericalCorrections { get; }
    /// <summary>Numerical evidence for the returned result and any unresolved checks.</summary>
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

    /// <summary>Accepted endpoint with constraints restored.</summary>
    public MultibodyState State => step.State;
    /// <inheritdoc cref="ContactStepResult.UnprojectedState"/>
    public MultibodyState UnprojectedState => step.UnprojectedState;
    /// <inheritdoc cref="ContactStepResult.MeasureNumericalProjection"/>
    public ContactProjectionBalance MeasureNumericalProjection(Vector3d worldMomentDatum) => step.MeasureNumericalProjection(worldMomentDatum);
    /// <summary>Contacts reevaluated at the corrected endpoint.</summary>
    public ReadOnlyCollection<WheelRailContactSample> AcceptedContacts => step.AcceptedContacts;
    /// <summary>Per-body changes from numerical projection, excluded from physical loads.</summary>
    public ReadOnlyCollection<BodyProjectionCorrection> NumericalCorrections => step.NumericalCorrections;
    /// <summary>Numerical evidence for the returned result and any unresolved checks.</summary>
    public ContactStepDiagnostics Diagnostics => step.Diagnostics;
    /// <summary>Individual contact and joint reactions, or null when redundant or unresolved.</summary>
    public ContactStepResult? ResolvedReactions => step.ReactionRankResolved ? step : null;
    /// <summary>Whole-system world contact impulse in N*s.</summary>
    public Vector3d WorldContactImpulse { get; }
    /// <summary>Whole-system contact angular impulse about the world datum, in N*m*s.</summary>
    public Vector3d WorldContactAngularImpulse { get; }
    /// <summary>World reference point for angular impulse in metres.</summary>
    public Vector3d WorldMomentDatum { get; }
}

/// <summary>Outcome of an all-solutions check for a frozen rigid Coulomb impulse problem.</summary>
public enum CoulombImpulseStatus
{
    /// <summary>The frozen problem has a uniquely established motion.</summary>
    ProvenUniqueMotion,
    /// <summary>All admissible frozen motions fit the published bounds. Individual reactions may remain unknown.</summary>
    BoundedMotion,
    /// <summary>The all-solutions motion bound could not be certified.</summary>
    UnresolvedMotion,
    /// <summary>The required contact candidates could not be established.</summary>
    UnresolvedCoverage,
    /// <summary>A numerical check failed. No successful result can be inferred.</summary>
    NumericalFailure,
    /// <summary>Distinct admissible motions have been established outside the allowed spread.</summary>
    MateriallyNonuniqueMotion
}

/// <summary>Evidence about individual contact reactions. A valid resultant does not imply individual identifiability.</summary>
public enum CoulombReactionEvidence
{
    /// <summary>Evidence is insufficient to determine the requested quantity.</summary>
    Unresolved,
    /// <summary>The available constraints do not determine a single value.</summary>
    Indeterminate
}

/// <summary>Certified frozen-row velocity and whole-system linear contact impulse, where resolved.</summary>
/// <remarks>An impulse certificate has fixed poses. Continuous travel, event order, and global candidate
/// completeness require separate evidence before advancing simulation. No per-wheel impulse is selected.</remarks>
public sealed class CoulombImpulseCertificate
{
    /// <summary>Outcome of the operation. Check before consuming optional results.</summary>
    public CoulombImpulseStatus Status { get; }
    /// <summary>Velocity enclosure centres at the original poses, or null on refusal. No time advance.</summary>
    public MultibodyState? PostImpulseVelocityState { get; }
    /// <summary>Centre of the whole-system linear contact impulse enclosure in world axes, NÂ·s, when available.</summary>
    public Vector3d? WorldContactImpulse { get; }
    /// <summary>Maximum position-independent velocity deviation in m/s, including binary64 publication error.</summary>
    public double? MaximumLinearVelocityDeviation { get; }
    /// <summary>Maximum body angular velocity deviation in rad/s, including binary64 publication error.</summary>
    public double? MaximumAngularVelocityDeviation { get; }
    /// <summary>Whole-system impulse radius about the published vector, in N*s, when identified.</summary>
    public double? WorldContactImpulseUncertainty { get; }
    /// <summary>Separate identifiability assessment for individual impulses.</summary>
    public CoulombReactionEvidence ReactionEvidence { get; }
    /// <summary>Charged proof work including unsuccessful attempts.</summary>
    public int VerificationWorkUsed { get; }
    /// <summary>Explanation of a failed check when available.</summary>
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
