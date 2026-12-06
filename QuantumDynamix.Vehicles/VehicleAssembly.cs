using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using QuantumDynamix.Track;

namespace QuantumDynamix.Vehicles;

/// <summary>Location of a connector in one of the dynamics system's joint collections.</summary>
/// <param name="Kind">Selects spherical <see cref="MultibodySystem.Joints"/> or
/// <see cref="MultibodySystem.RevoluteJoints"/>.</param>
/// <param name="Index">Zero-based index within the selected joint collection.</param>
public readonly record struct VehicleConnectorIndex(VehicleConnectorKind Kind, int Index);

/// <summary>World-space pose and velocities of one named attachment at a supplied body snapshot.</summary>
/// <param name="WorldPose">Attachment origin (m) and rotation mapping its directions into world coordinates.</param>
/// <param name="WorldLinearVelocity">Velocity of the attachment origin (m/s).</param>
/// <param name="WorldAngularVelocity">Angular velocity of the owning body in world coordinates (rad/s).</param>
public readonly record struct VehicleAttachmentSample(RigidPose3d WorldPose, Vector3d WorldLinearVelocity,
    Vector3d WorldAngularVelocity);

/// <summary>A train definition resolved into the existing multibody model, initial state, and contact geometry.</summary>
/// <remarks>Body indices and indices within each joint kind are assigned in ordinal ID order. They are
/// specific to this layout. Use IDs across layouts. The assembly supplies no external loads, track placement,
/// equilibrium solve, time integration policy, or contact law selection.</remarks>
public sealed class VehicleAssembly
{
    private readonly Dictionary<string, int> bodyIndices;
    private readonly Dictionary<string, VehicleConnectorIndex> connectorIndices;

    /// <summary>Immutable definitions from which this assembly was made.</summary>
    public TrainDefinition Definition { get; }

    /// <summary>Physical body and joint definitions for the existing dynamics solvers.</summary>
    public MultibodySystem Dynamics { get; }

    /// <summary>Initial COM poses, world linear velocities (m/s), and body angular velocities (rad/s).</summary>
    public MultibodyState InitialState { get; }

    /// <summary>Mounted tread geometry in ordinal wheel ID order, with indices into <see cref="Dynamics"/>.</summary>
    public IReadOnlyList<WheelDefinition> Wheels { get; }

    private VehicleAssembly(TrainDefinition definition, MultibodySystem dynamics, MultibodyState initialState,
        Dictionary<string, int> bodyIndices, Dictionary<string, VehicleConnectorIndex> connectorIndices)
    {
        Definition = definition;
        Dynamics = dynamics;
        InitialState = initialState;
        this.bodyIndices = bodyIndices;
        this.connectorIndices = connectorIndices;
        Wheels = Array.AsReadOnly(definition.WheelMounts.OrderBy(wheel => wheel.WheelId, StringComparer.Ordinal)
            .Select(wheel =>
            {
                VehicleAttachmentDefinition attachment = definition.GetAttachment(wheel.AttachmentId);
                return new WheelDefinition(wheel.WheelId, bodyIndices[attachment.BodyId], attachment.LocalPose, wheel.Tread);
            }).ToArray());
    }

    /// <summary>Initializes a connected, acyclic graph of finite-mass bodies from an explicit root state.</summary>
    /// <param name="definition">Train definition containing the body and connector graph.</param>
    /// <param name="rootBodyId">ID of any body whose absolute initial state is supplied.</param>
    /// <param name="rootState">Root COM pose in the world (m), world linear velocity (m/s), and
    /// angular velocity in root body coordinates (rad/s).</param>
    /// <param name="connectorStates">Exactly one initial kinematic definition per connector.
    /// A and B retain their authored directions for either choice of traversal direction.</param>
    /// <param name="settings">Existing joint tolerances and scaled pivot floor. Null uses
    /// <see cref="ConstrainedSolverSettings.Default"/>.</param>
    /// <returns>An assembly with a state consistent with the bilateral joint tolerances.</returns>
    /// <remarks>The initializer traverses the physical graph in ordinal connector ID order and matches
    /// attachment origins and velocities. Closed loops require a different initializer. A successful result
    /// establishes bilateral consistency and checks that attachment separation and authored relative angular
    /// velocity survive storage in the returned states. Use a local world datum when absolute coordinates
    /// cannot resolve the required separation. Angular-rate residuals are checked against the angular velocity tolerance.</remarks>
    /// <exception cref="ArgumentException">An input is null or invalid, a connector state is missing or
    /// duplicated, or a body is disconnected from the root.</exception>
    /// <exception cref="NotSupportedException">Traversal encounters a closed physical connector loop.</exception>
    /// <exception cref="ConstrainedSolveException">The resulting poses, velocities, or constraint factors
    /// cannot be resolved at the supplied numerical scales and tolerances.</exception>
    public static VehicleAssembly Initialize(TrainDefinition definition, string rootBodyId, RigidBodyState rootState,
        IEnumerable<VehicleConnectorInitialState> connectorStates, ConstrainedSolverSettings? settings = null)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentException.ThrowIfNullOrWhiteSpace(rootBodyId);
        ArgumentNullException.ThrowIfNull(connectorStates);
        rootState.Validate(nameof(rootState));
        settings ??= ConstrainedSolverSettings.Default;

        VehicleBodyDefinition[] bodies = definition.Bodies.OrderBy(body => body.Id, StringComparer.Ordinal).ToArray();
        var bodyIndices = new Dictionary<string, int>(bodies.Length, StringComparer.Ordinal);
        for (int i = 0; i < bodies.Length; i++) { bodyIndices.Add(bodies[i].Id, i); }
        if (!bodyIndices.TryGetValue(rootBodyId, out int rootIndex))
        { throw new ArgumentException($"Root body '{rootBodyId}' is undefined.", nameof(rootBodyId)); }

        var spherical = new List<SphericalJoint>();
        var revolute = new List<RevoluteJoint>();
        var links = new List<Link>();
        var connectorIndices = new Dictionary<string, VehicleConnectorIndex>(StringComparer.Ordinal);
        var adjacent = bodies.Select(_ => new List<int>()).ToArray();
        foreach (VehicleConnectorDefinition connector in definition.Connectors.OrderBy(item => item.Id, StringComparer.Ordinal))
        {
            VehicleAttachmentDefinition a = definition.GetAttachment(connector.AttachmentAId);
            VehicleAttachmentDefinition b = definition.GetAttachment(connector.AttachmentBId);
            int bodyA = bodyIndices[a.BodyId];
            int bodyB = bodyIndices[b.BodyId];
            adjacent[bodyA].Add(links.Count);
            adjacent[bodyB].Add(links.Count);
            links.Add(new(connector.Id, bodyA, bodyB, a.LocalPose, b.LocalPose));

            if (connector.Kind == VehicleConnectorKind.Spherical)
            {
                connectorIndices.Add(connector.Id, new(connector.Kind, spherical.Count));
                spherical.Add(new(bodyA, bodyB, a.LocalPose.Position, b.LocalPose.Position));
            }
            else
            {
                connectorIndices.Add(connector.Id, new(connector.Kind, revolute.Count));
                revolute.Add(new(bodyA, bodyB, a.LocalPose, b.LocalPose));
            }
        }

        var supplied = new Dictionary<string, VehicleConnectorInitialState>(StringComparer.Ordinal);
        foreach (VehicleConnectorInitialState state in connectorStates)
        {
            ArgumentNullException.ThrowIfNull(state, nameof(connectorStates));
            if (!connectorIndices.TryGetValue(state.ConnectorId, out var match) || match.Kind != state.Kind
                || !supplied.TryAdd(state.ConnectorId, state))
            { throw new ArgumentException($"Initial state for connector '{state.ConnectorId}' is unknown, mismatched, or duplicated.", nameof(connectorStates)); }
        }
        foreach (Link link in links)
        {
            if (!supplied.ContainsKey(link.Id))
            { throw new ArgumentException($"Missing initial state for connector '{link.Id}'.", nameof(connectorStates)); }
        }

        var states = new RigidBodyState[bodies.Length];
        var worldStates = new RigidBodyState[bodies.Length];
        var visitedBodies = new bool[bodies.Length];
        var visitedLinks = new bool[links.Count];
        var pending = new Queue<int>();
        Vector3d worldOrigin = rootState.Pose.Position;
        states[rootIndex] = new(new(Vector3d.Zero, rootState.Pose.Orientation),
            rootState.LinearVelocity, rootState.BodyAngularVelocity);
        worldStates[rootIndex] = rootState;
        visitedBodies[rootIndex] = true;
        pending.Enqueue(rootIndex);
        while (pending.TryDequeue(out int parent))
        {
            foreach (int linkIndex in adjacent[parent])
            {
                if (visitedLinks[linkIndex]) { continue; }
                visitedLinks[linkIndex] = true;
                Link link = links[linkIndex];
                bool forward = parent == link.BodyA;
                int child = forward ? link.BodyB : link.BodyA;
                if (visitedBodies[child])
                { throw new NotSupportedException($"Connector '{link.Id}' closes a physical loop in train '{definition.Id}'."); }

                states[child] = AttachBody(states[parent], link, supplied[link.Id], forward);
                worldStates[child] = StoreWorldPosition(states[child], worldOrigin, link.Id);
                visitedBodies[child] = true;
                pending.Enqueue(child);
            }
        }

        int disconnected = Array.IndexOf(visitedBodies, false);
        if (disconnected >= 0)
        { throw new ArgumentException($"Body '{bodies[disconnected].Id}' is disconnected from root '{rootBodyId}'.", nameof(definition)); }

        var dynamics = new MultibodySystem(bodies.Select(body => body.MassProperties), spherical, revolute);
        var initial = new MultibodyState(worldStates);
        ValidateJoints(definition.Id, dynamics, initial, connectorIndices, settings);
        foreach (Link link in links)
        {
            ValidateRepresentability(initial, link, supplied[link.Id], settings);
        }
        return new(definition, dynamics, initial, bodyIndices, connectorIndices);
    }

    /// <summary>Resolves a physical body ID to its index in <see cref="Dynamics"/> and its state snapshots.</summary>
    /// <param name="bodyId">Nonblank body ID.</param>
    /// <returns>Zero-based body index for this assembly.</returns>
    /// <exception cref="ArgumentException">The ID is blank.</exception>
    /// <exception cref="KeyNotFoundException">The body ID is unknown.</exception>
    public int GetBodyIndex(string bodyId)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(bodyId);
        return bodyIndices[bodyId];
    }

    /// <summary>Resolves a connector ID to its joint collection and index.</summary>
    /// <param name="connectorId">Nonblank connector ID.</param>
    /// <returns>The index and joint collection for this assembly.</returns>
    /// <exception cref="ArgumentException">The ID is blank.</exception>
    /// <exception cref="KeyNotFoundException">The connector ID is unknown.</exception>
    public VehicleConnectorIndex GetConnectorIndex(string connectorId)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(connectorId);
        return connectorIndices[connectorId];
    }

    /// <summary>Samples a named attachment using an initial or simulated body snapshot.</summary>
    /// <param name="state">A snapshot using the body order of this assembly. The SDK can check the
    /// body count. The caller supplies the correct body order.</param>
    /// <param name="attachmentId">Nonblank attachment ID.</param>
    /// <returns>World pose and velocities at the attachment origin.</returns>
    /// <exception cref="ArgumentException">The state is null, has a mismatched body count, or the ID is blank.</exception>
    /// <exception cref="KeyNotFoundException">The attachment ID is unknown.</exception>
    /// <exception cref="ArgumentOutOfRangeException">Derived kinematics exceed finite double range.</exception>
    public VehicleAttachmentSample SampleAttachment(MultibodyState state, string attachmentId)
    {
        Dynamics.ValidateState(state);
        VehicleAttachmentDefinition attachment = Definition.GetAttachment(attachmentId);
        RigidBodyState body = state.Bodies[bodyIndices[attachment.BodyId]];
        Vector3d arm = body.Pose.TransformDirection(attachment.LocalPose.Position);
        Vector3d omega = body.WorldAngularVelocity;
        return new(new(body.Pose.Position + arm, body.Pose.Orientation * attachment.LocalPose.Orientation),
            body.LinearVelocity + Vector3d.Cross(omega, arm), omega);
    }

    /// <summary>Binds the assembly's mounted wheels to caller-designated stationary rail patches.</summary>
    /// <param name="rails">Existing stationary rail geometry.</param>
    /// <param name="patches">Declared smooth patches, with stations in heartline metres.</param>
    /// <param name="pairs">Explicit wheel-component ID and rail-patch ID pairs.</param>
    /// <returns>The existing contact model's geometry input, sharing this assembly's dynamics model.</returns>
    /// <remarks>Existing contact restrictions apply. Choose rigid or compliant contact separately and
    /// supply initial wheel clearance or compression appropriate to that path.</remarks>
    /// <exception cref="ArgumentException">An input is null or an existing contact definition is invalid.</exception>
    /// <exception cref="KeyNotFoundException">A patch refers to an unknown rail.</exception>
    public WheelRailContactSystem CreateWheelRailContactSystem(RailGeometry rails,
        IEnumerable<RailContactPatch> patches, IEnumerable<WheelRailPair> pairs) => new(Dynamics, rails, Wheels, patches, pairs);

    private static RigidBodyState AttachBody(RigidBodyState parent, Link link, VehicleConnectorInitialState relative, bool forward)
    {
        try
        {
            RigidPose3d parentLocal = forward ? link.FrameA : link.FrameB;
            RigidPose3d childLocal = forward ? link.FrameB : link.FrameA;
            Quaterniond parentFrame = parent.Pose.Orientation * parentLocal.Orientation;
            Quaterniond childFrame = parentFrame * (forward ? relative.OrientationBInA : relative.OrientationBInA.Conjugated());
            Quaterniond frameA = forward ? parentFrame : childFrame;
            Quaterniond childRotation = childFrame * childLocal.Orientation.Conjugated();

            Vector3d parentOmega = parent.WorldAngularVelocity;
            Vector3d deltaOmega = frameA.Rotate(relative.RelativeAngularVelocityInA);
            Vector3d childOmega = forward ? parentOmega + deltaOmega : parentOmega - deltaOmega;
            Vector3d parentArm = parent.Pose.TransformDirection(parentLocal.Position);
            Vector3d childArm = childRotation.Rotate(childLocal.Position);

            // Match the attachment origins and their point velocities, then store angular velocity in body axes.
            RigidPose3d childPose = new(parent.Pose.Position + (parentArm - childArm), childRotation);
            Vector3d childVelocity = parent.LinearVelocity + Vector3d.Cross(parentOmega, parentArm)
                - Vector3d.Cross(childOmega, childArm);
            return new(childPose, childVelocity, childPose.InverseTransformDirection(childOmega));
        }
        catch (Exception error) when (error is ArgumentOutOfRangeException or ArithmeticException)
        {
            throw new ConstrainedSolveException(ConstrainedSolveFailure.NumericalFailure, "Vehicle initialization", 0,
                double.PositiveInfinity, $"Initial kinematics at connector '{link.Id}' exceed finite range.", error);
        }
    }

    private static RigidBodyState StoreWorldPosition(RigidBodyState local, Vector3d worldOrigin, string connectorId)
    {
        try
        {
            return new(new(worldOrigin + local.Pose.Position, local.Pose.Orientation),
                local.LinearVelocity, local.BodyAngularVelocity);
        }
        catch (ArgumentOutOfRangeException error)
        {
            throw Unrepresentable(connectorId, "world COM position (m)", double.PositiveInfinity, error);
        }
    }

    private static void ValidateRepresentability(MultibodyState initial, Link link,
        VehicleConnectorInitialState requested, ConstrainedSolverSettings settings)
    {
        RigidBodyState a = initial.Bodies[link.BodyA];
        RigidBodyState b = initial.Bodies[link.BodyB];
        double separationError;
        try
        {
            Vector3d armA = a.Pose.TransformDirection(link.FrameA.Position);
            Vector3d armB = b.Pose.TransformDirection(link.FrameB.Position);
            Vector3d expectedSeparation = armA - armB;
            Vector3d storedSeparation = b.Pose.Position - a.Pose.Position;
            separationError = (storedSeparation - expectedSeparation).Length;
        }
        catch (Exception error) when (error is ArgumentOutOfRangeException or ArithmeticException)
        {
            throw Unrepresentable(link.Id, "COM separation (m)", double.PositiveInfinity, error);
        }
        if (separationError > settings.PositionTolerance)
        {
            throw Unrepresentable(link.Id, "COM separation (m)", separationError);
        }

        double rateError;
        bool rateLost;
        try
        {
            Quaterniond frameA = a.Pose.Orientation * link.FrameA.Orientation;
            Vector3d storedRate = frameA.Conjugated().Rotate(b.WorldAngularVelocity - a.WorldAngularVelocity);
            Vector3d authoredRate = requested.RelativeAngularVelocityInA;
            if (requested.Kind == VehicleConnectorKind.Revolute)
            {
                rateError = System.Math.Abs(storedRate.X - authoredRate.X);
                rateLost = authoredRate.X != 0 && storedRate.X == 0;
            }
            else
            {
                rateError = (storedRate - authoredRate).Length;
                rateLost = authoredRate != Vector3d.Zero && storedRate == Vector3d.Zero;
            }
        }
        catch (Exception error) when (error is ArgumentOutOfRangeException or ArithmeticException)
        {
            throw Unrepresentable(link.Id, "relative angular rate (rad/s)", double.PositiveInfinity, error);
        }
        if (rateLost || rateError > settings.AngularConstraints.AngularVelocityTolerance)
        {
            throw Unrepresentable(link.Id, "relative angular rate (rad/s)", rateError);
        }
    }

    private static ConstrainedSolveException Unrepresentable(string connectorId, string quantity, double error,
        Exception? inner = null) => new(ConstrainedSolveFailure.NumericalFailure, "Vehicle initialization", 0, error,
        $"Connector '{connectorId}' cannot represent the requested {quantity} in the stored world state.", inner);

    private static void ValidateJoints(string trainId, MultibodySystem dynamics, MultibodyState initial,
        Dictionary<string, VehicleConnectorIndex> indices, ConstrainedSolverSettings settings)
    {
        string stage = $"Initial constraints for train '{trainId}'";
        try
        {
            var assembly = new ConstraintAssembly(dynamics, initial, settings, stage);
            foreach (var (id, location) in indices)
            {
                bool hinge = location.Kind == VehicleConnectorKind.Revolute;
                int row = hinge ? assembly.RevoluteRow(location.Index) : 3 * location.Index;
                double gap = ConstraintAssembly.Get(assembly.PositionError, row).Length;
                double slip = ConstraintAssembly.Get(assembly.VelocityError, row).Length;
                double residual = System.Math.Max(gap / settings.PositionTolerance, slip / settings.VelocityTolerance);
                if (hinge)
                {
                    var frames = new RevoluteFrames(dynamics.RevoluteJoints[location.Index], initial, stage);
                    double angularSlip = new Vector3d(assembly.VelocityError[row + 3], assembly.VelocityError[row + 4], 0).Length;
                    residual = System.Math.Max(residual, System.Math.Max(
                        frames.AlignmentError / settings.AngularConstraints.OrientationTolerance,
                        angularSlip / settings.AngularConstraints.AngularVelocityTolerance));
                }

                if (residual > 1)
                {
                    throw new ConstrainedSolveException(ConstrainedSolveFailure.InconsistentInitialState, stage, 0, residual,
                        $"Connector '{id}' exceeds a gap or velocity tolerance. The residual is tolerance-scaled.");
                }
            }
        }
        catch (Exception error) when (error is ArgumentOutOfRangeException or ArithmeticException)
        {
            throw new ConstrainedSolveException(ConstrainedSolveFailure.NumericalFailure, stage, 0,
                double.PositiveInfinity, "Initial constraints exceed finite range.", error);
        }
    }

    private readonly record struct Link(string Id, int BodyA, int BodyB, RigidPose3d FrameA, RigidPose3d FrameB);
}
