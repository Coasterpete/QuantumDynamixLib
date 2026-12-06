using System;
using System.Collections.Generic;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using QuantumDynamix.Vehicles;
using static QuantumDynamix.Tests.RailTestFixtures;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class VehicleAssemblyTests
{
    private static readonly Quaterniond QuarterTurnZ = Quaterniond.FromAxisAngle(Vector3d.UnitZ, System.Math.PI / 2);

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void SphericalAssemblyMatchesHandCalculatedPoseAndPointVelocityFromEitherRoot(bool rootAtB)
    {
        TrainDefinition definition = new("two cars",
            [new("car-a", VehicleComponentKind.Car, "a"), new("car-b", VehicleComponentKind.Car, "b")],
            [Body("b", 3), Body("a", 2)],
            [new("a-connector", "a", new(new(2, 0, 0), QuarterTurnZ)),
             new("b-connector", "b", new(Vector3d.UnitX, QuarterTurnZ))],
            [new("coupler", VehicleConnectorKind.Spherical, "a-connector", "b-connector")]);

        // R_A in world is Rz(90°), and connector A adds Rz(90°).
        // Connector B's Rx(90°) relative orientation gives world axes (-X,+Z,+Y).
        // Removing B's local Rz(90°) gives its body axes (-Z,-X,+Y).
        RigidBodyState rootA = new(new(new(10, 20, 30), QuarterTurnZ), new(3, 4, 5), new(1, 2, 3));
        RigidBodyState rootB = new(new(new(10, 22, 31), new(0.5, -0.5, 0.5, 0.5)), new(-1, 8, 1), new(-7, 4, 2));
        var seed = VehicleConnectorInitialState.Spherical("coupler",
            Quaterniond.FromAxisAngle(Vector3d.UnitX, System.Math.PI / 2), new(2, -1, 4));
        VehicleAssembly assembly = VehicleAssembly.Initialize(definition, rootAtB ? "b" : "a", rootAtB ? rootB : rootA, [seed]);
        var a = assembly.InitialState.Bodies[assembly.GetBodyIndex("a")];
        var b = assembly.InitialState.Bodies[assembly.GetBodyIndex("b")];

        // Roundoff margins for unit rotations, metre-scale offsets and single-digit speeds.
        const double tolerance = 2e-13;
        TestMath.Near(new(10, 20, 30), a.Pose.Position, tolerance);
        TestMath.Near(new(3, 4, 5), a.LinearVelocity, tolerance);
        TestMath.Near(new(1, 2, 3), a.BodyAngularVelocity, tolerance);
        TestMath.SameRotation(QuarterTurnZ, a.Pose.Orientation, tolerance);
        TestMath.Near(new(10, 22, 31), b.Pose.Position, tolerance);
        TestMath.Near(new(-1, 8, 1), b.LinearVelocity, tolerance);
        TestMath.Near(new(-7, 4, 2), b.BodyAngularVelocity, tolerance);
        TestMath.Near(-Vector3d.UnitZ, b.Pose.TransformDirection(Vector3d.UnitX), tolerance);
        TestMath.Near(-Vector3d.UnitX, b.Pose.TransformDirection(Vector3d.UnitY), tolerance);
        TestMath.Near(Vector3d.UnitY, b.Pose.TransformDirection(Vector3d.UnitZ), tolerance);

        VehicleAttachmentDefinition local = assembly.Definition.GetAttachment("a-connector");
        Assert.AreEqual("a", local.BodyId);
        TestMath.Near(new(2, 0, 0), local.LocalPose.Position, 0);
        VehicleAttachmentSample mountA = assembly.SampleAttachment(assembly.InitialState, "a-connector");
        VehicleAttachmentSample mountB = assembly.SampleAttachment(assembly.InitialState, "b-connector");
        TestMath.Near(new(10, 22, 30), mountA.WorldPose.Position, tolerance);
        TestMath.Near(new(10, 22, 30), mountB.WorldPose.Position, tolerance);
        TestMath.Near(new(-3, 4, 1), mountA.WorldLinearVelocity, tolerance);
        TestMath.Near(new(-3, 4, 1), mountB.WorldLinearVelocity, tolerance);
        TestMath.Near(new(-2, 1, 3), mountA.WorldAngularVelocity, tolerance);
        TestMath.Near(new(-4, 2, 7), mountB.WorldAngularVelocity, tolerance);
        TestMath.Near(Vector3d.UnitZ, mountB.WorldPose.TransformDirection(Vector3d.UnitY), tolerance);
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void SharedBogieContributesOneBodyMassAndState(bool reverseInputOrder)
    {
        VehicleComponentDefinition[] components =
        [
            new("front-car", VehicleComponentKind.Car, "front", ["bogie"]),
            new("rear-car", VehicleComponentKind.Car, "rear", ["bogie"]),
            new("bogie", VehicleComponentKind.Bogie, "carrier", ["axle"]),
            new("axle", VehicleComponentKind.Axle, "carrier")
        ];
        VehicleBodyDefinition[] bodies = [Body("rear", 3), Body("front", 2), Body("carrier", 5)];
        VehicleConnectorDefinition[] connectors =
        [
            new("rear-pivot", VehicleConnectorKind.Spherical, "carrier-rear", "rear-pin"),
            new("front-pivot", VehicleConnectorKind.Spherical, "front-pin", "carrier-front")
        ];
        if (reverseInputOrder) { Array.Reverse(bodies); Array.Reverse(connectors); }
        TrainDefinition definition = new("shared", components, bodies,
            [new("carrier-front", "carrier", new(Vector3d.UnitX, Quaterniond.Identity)),
             new("carrier-rear", "carrier", new(-Vector3d.UnitX, Quaterniond.Identity)),
             new("front-pin", "front", new(-Vector3d.UnitX, Quaterniond.Identity)),
             new("rear-pin", "rear", new(Vector3d.UnitX, Quaterniond.Identity))], connectors);

        var root = new RigidBodyState(RigidPose3d.Identity, new(3, -1, 2), Vector3d.Zero);
        VehicleAssembly assembly = VehicleAssembly.Initialize(definition, "carrier", root,
            [VehicleConnectorInitialState.Spherical("rear-pivot", Quaterniond.Identity, Vector3d.Zero),
             VehicleConnectorInitialState.Spherical("front-pivot", Quaterniond.Identity, Vector3d.Zero)]);
        Assert.HasCount(4, assembly.Definition.Components);
        Assert.HasCount(3, assembly.Dynamics.Bodies);
        Assert.HasCount(3, assembly.InitialState.Bodies);
        Assert.AreEqual(10, assembly.Dynamics.Bodies.Sum(body => body.Mass));
        Assert.AreEqual(0, assembly.GetBodyIndex("carrier"));
        Assert.AreEqual(1, assembly.GetBodyIndex("front"));
        Assert.AreEqual(2, assembly.GetBodyIndex("rear"));
        Assert.AreEqual(new VehicleConnectorIndex(VehicleConnectorKind.Spherical, 0), assembly.GetConnectorIndex("front-pivot"));
        Assert.AreEqual(new VehicleConnectorIndex(VehicleConnectorKind.Spherical, 1), assembly.GetConnectorIndex("rear-pivot"));

        // The force passes through all centers and pin origins. With no relative motion or moments,
        // the three centers share a = 10 N / (2+3+5) kg = 1 m/s² along X.
        const double h = 0.2;
        RigidBodyLoads[] loads = new RigidBodyLoads[3];
        loads[assembly.GetBodyIndex("front")] = new(new(10, 0, 0), Vector3d.Zero);
        ConstrainedStepResult step = ConstrainedMultibodyIntegrator.Step(assembly.Dynamics, assembly.InitialState,
            0, h, (_, _) => loads);
        Vector3d displacement = new(3 * h + 0.5 * h * h, -h, 2 * h);
        TestMath.Near(displacement + new Vector3d(2, 0, 0), step.State.Bodies[1].Pose.Position, 2e-12);
        TestMath.Near(displacement + new Vector3d(-2, 0, 0), step.State.Bodies[2].Pose.Position, 2e-12);
        TestMath.Near(new(1, 0, 0), step.AcceptedDynamics.Derivatives[0].LinearAcceleration, 2e-12);
        TestMath.Near(displacement + Vector3d.UnitX, assembly.SampleAttachment(step.State, "carrier-front").WorldPose.Position, 2e-12);
        TestMath.Near(Vector3d.Zero, assembly.InitialState.Bodies[0].Pose.Position, 0);
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void RevoluteAssemblyPreservesSignedPhaseAndRateFromEitherRoot(bool rootAtWheel)
    {
        TrainDefinition definition = WheelTrain();
        RigidBodyState carrier = new(new(new(5, 0, 0.2), Quaterniond.Identity), Vector3d.UnitX, new(1, 2, 3));
        // At phase -90°, the wheel body axes are (+Y,-Z,-X). Project world omega (1,-2,3) onto them.
        RigidBodyState wheel = new(new(carrier.Pose.Position, new(0.5, -0.5, -0.5, 0.5)), Vector3d.UnitX, new(-2, -3, -1));
        VehicleAssembly assembly = VehicleAssembly.Initialize(definition, rootAtWheel ? "wheel" : "carrier",
            rootAtWheel ? wheel : carrier, [VehicleConnectorInitialState.Revolute("bearing", -System.Math.PI / 2, -4)]);
        VehicleConnectorIndex bearing = assembly.GetConnectorIndex("bearing");
        RevoluteJointSample joint = RevoluteJointKinematics.Evaluate(assembly.Dynamics, assembly.InitialState, bearing.Index);

        Assert.AreEqual(VehicleConnectorKind.Revolute, bearing.Kind);
        Assert.AreEqual(-System.Math.PI / 2, joint.Angle, 1e-14);
        Assert.AreEqual(-4, joint.AngularRate, 1e-14);
        TestMath.Near(Vector3d.UnitY, joint.WorldAxis, 1e-14);
        VehicleAttachmentSample tread = assembly.SampleAttachment(assembly.InitialState, "tread");
        TestMath.Near(carrier.Pose.Position, tread.WorldPose.Position, 1e-14);
        TestMath.Near(Vector3d.UnitX, tread.WorldLinearVelocity, 1e-14);
        TestMath.Near(new(1, -2, 3), tread.WorldAngularVelocity, 1e-14);
        TestMath.Near(-Vector3d.UnitZ, tread.WorldPose.TransformDirection(Vector3d.UnitY), 1e-14);
        TestMath.Near(new(1, 2, 3), assembly.InitialState.Bodies[assembly.GetBodyIndex("carrier")].WorldAngularVelocity, 1e-14);
    }

    [TestMethod]
    public void OffRailWheelPhaseRefinesAgainstConstantPrincipalAxisSpin()
    {
        const double spin = 40;
        const double duration = 0.04;
        var root = new RigidBodyState(RigidPose3d.Identity, Vector3d.Zero, Vector3d.Zero);
        VehicleAssembly assembly = VehicleAssembly.Initialize(WheelTrain(), "carrier", root,
            [VehicleConnectorInitialState.Revolute("bearing", 0, spin)]);
        RigidBodyLoads[] loads = new RigidBodyLoads[2];

        // The wheel spins about its principal axis. Without external loads, its
        // exact phase is spin * duration and the zero-spin carrier stays still.
        double coarseError = PhaseError(2);
        double mediumError = PhaseError(4);
        double fineError = PhaseError(8);
        Assert.IsTrue(coarseError / mediumError is > 3.8 and < 4.2);
        Assert.IsTrue(mediumError / fineError is > 3.8 and < 4.2);

        double PhaseError(int steps)
        {
            double h = duration / steps;
            MultibodyState state = assembly.InitialState;
            for (int i = 0; i < steps; i++)
            {
                state = ConstrainedMultibodyIntegrator.Step(assembly.Dynamics, state, i * h, h, (_, _) => loads).State;
            }

            RevoluteJointSample sample = RevoluteJointKinematics.Evaluate(assembly.Dynamics, state,
                assembly.GetConnectorIndex("bearing").Index);
            Assert.AreEqual(spin, sample.AngularRate, 2e-12);
            TestMath.Near(Vector3d.Zero, state.Bodies[assembly.GetBodyIndex("carrier")].WorldAngularVelocity, 2e-12);
            return System.Math.Abs(sample.Angle - spin * duration);
        }
    }

    [TestMethod]
    public void TwoTreadsOnOneAxleUseTheSamePhysicalState()
    {
        TrainDefinition definition = new("axle",
            [new("axle", VehicleComponentKind.Axle, "axle"),
             new("wheelset", VehicleComponentKind.WheelAssembly, memberIds: ["left", "right"]),
             new("left", VehicleComponentKind.Wheel, "axle"), new("right", VehicleComponentKind.Wheel, "axle")],
            [Body("axle", 4)],
            [new("left-mount", "axle", new(Vector3d.UnitX, Quaterniond.Identity)),
             new("right-mount", "axle", new(-Vector3d.UnitX, Quaterniond.Identity))], [],
            [new("right", "right-mount", new(0.2, 0.05, 0.5)), new("left", "left-mount", new(0.2, 0.05, 0.5))]);

        var root = new RigidBodyState(new(new(5, 2, 0), QuarterTurnZ), new(1, 0, 0), new(6, 0, 0));
        VehicleAssembly assembly = VehicleAssembly.Initialize(definition, "axle", root, []);
        Assert.HasCount(1, assembly.Dynamics.Bodies);
        Assert.HasCount(1, assembly.InitialState.Bodies);
        Assert.HasCount(2, assembly.Wheels);
        Assert.AreEqual("left", assembly.Wheels[0].Id);
        Assert.AreEqual("right", assembly.Wheels[1].Id);
        Assert.AreEqual(assembly.GetBodyIndex("axle"), assembly.Wheels[0].BodyIndex);
        Assert.AreEqual(assembly.GetBodyIndex("axle"), assembly.Wheels[1].BodyIndex);
        TestMath.Near(new(5, 3, 0), assembly.SampleAttachment(assembly.InitialState, "left-mount").WorldPose.Position, 1e-14);
        TestMath.Near(new(5, 1, 0), assembly.SampleAttachment(assembly.InitialState, "right-mount").WorldPose.Position, 1e-14);
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void AssembledWheelBalancesAnalyticalSupportOnFlatStationaryRail(bool compliant)
    {
        const double gravity = 10;
        const double wheelRadius = 0.2;
        const double downwardLoad = (2 + 0.5) * gravity;
        const double stiffness = 2500;
        const double h = 0.001;
        const double spin = 3;
        // Through-COM hinge and vertical contact through the wheel COM eliminate overturning
        // moments. The initial normal velocity is zero. Linear undamped compliance is in
        // equilibrium at delta = total weight / stiffness. Rigid contact starts at zero gap.
        double compression = compliant ? downwardLoad / stiffness : 0;
        var root = new RigidBodyState(new(new(5, 0, wheelRadius - compression), Quaterniond.Identity),
            Vector3d.UnitX, Vector3d.Zero);
        VehicleAssembly assembly = VehicleAssembly.Initialize(WheelTrain(), "carrier", root,
            [VehicleConnectorInitialState.Revolute("bearing", 0, spin)]);
        WheelRailPair pair = new("tread-wheel", "flat");
        WheelRailContactSystem contact = assembly.CreateWheelRailContactSystem(
            Straight(Rail("rail", Vector3d.Zero, 10)),
            [new("flat", "rail", 0, 2, 8, 0, 1, RailMaterialSide.PositiveAreaVector)], [pair]);
        Assert.AreSame(assembly.Dynamics, contact.Dynamics);
        Assert.AreEqual(assembly.GetBodyIndex("wheel"), contact.Wheels[0].BodyIndex);
        Assert.AreEqual(pair, contact.Pairs[0]);

        RigidBodyLoads[] loads = assembly.Dynamics.Bodies
            .Select(body => new RigidBodyLoads(new(0, 0, -gravity * body.Mass), Vector3d.Zero)).ToArray();
        MultibodyState next;
        VehicleConnectorIndex bearing = assembly.GetConnectorIndex("bearing");
        if (compliant)
        {
            var model = new CompliantWheelRailContactModel(contact,
                [new(pair, new(stiffness, 1, 0, 0.04))]);
            var result = CompliantContactMultibodyIntegrator.Step(model, assembly.InitialState, 0, h, (_, _) => loads,
                new(0.05, 0.05, 0.01, 0.01));
            Assert.AreEqual(-compression, result.AcceptedContacts.Contacts[0].Geometry.Gap, 2e-10);
            Assert.AreEqual(downwardLoad, result.AcceptedContacts.Contacts[0].Response.NormalForce, 2e-7);
            TestMath.Near(new(0, 0, 20), result.JointStep.AcceptedDynamics.RevoluteJointReactions[bearing.Index].ForceOnA, 2e-7);
            next = result.State;
        }
        else
        {
            var result = ContactMultibodyIntegrator.Step(contact, assembly.InitialState, 0, h, (_, _) => loads,
                new(0.05, 0.05, 0.01, 0.01));
            Assert.AreEqual(downwardLoad * h, result.ContactImpulses[0].NormalImpulse, 2e-10);
            TestMath.Near(new(0, 0, 20 * h), result.RevoluteJointImpulses[bearing.Index].ImpulseOnA, 2e-10);
            next = result.State;
        }

        // Contact tolerances account for witness resolution and do not represent operating limits.
        var sample = WheelRailContactGeometry.Query(contact, next).Contacts[0];
        TestMath.Near(new(1 - wheelRadius * spin, 0, 0), sample.RelativeVelocity, 2e-7);
        Assert.AreEqual(spin, RevoluteJointKinematics.Evaluate(assembly.Dynamics, next, bearing.Index).AngularRate, 2e-9);
        TestMath.Near(new(5 + h, 0, wheelRadius - compression), next.Bodies[assembly.GetBodyIndex("wheel")].Pose.Position, 2e-10);
    }

    [TestMethod]
    public void DefinitionsCopyInputsAndRejectInvalidReferences()
    {
        string[] members = ["Axle"];
        var car = new VehicleComponentDefinition("car", VehicleComponentKind.Car, "body", members);
        VehicleComponentDefinition[] components = [car, new("Axle", VehicleComponentKind.Axle)];
        var definition = new TrainDefinition("copy", components, [Body("body", 1)], [], []);
        members[0] = "changed";
        components[1] = new("different", VehicleComponentKind.Axle);
        Assert.AreEqual("Axle", definition.Components[0].MemberIds[0]);
        Assert.AreEqual("Axle", definition.Components[1].Id);

        Assert.ThrowsExactly<ArgumentException>(() => new TrainDefinition("duplicate", [],
            [Body("body", 1), Body("body", 2)], [], []));
        Assert.ThrowsExactly<ArgumentException>(() => new TrainDefinition("bad member",
            [new("car", VehicleComponentKind.Car, "body", ["axle"]), definition.Components[1]], [Body("body", 1)], [], []));
        Assert.ThrowsExactly<ArgumentException>(() => new TrainDefinition("bad mount", [], [Body("body", 1)],
            [new("seat", "body", default)], []));
        Assert.ThrowsExactly<ArgumentException>(() => new TrainDefinition("bad connector", [], [Body("body", 1)],
            [new("seat", "body", RigidPose3d.Identity)], [new("self", VehicleConnectorKind.Spherical, "seat", "seat")]));
        Assert.ThrowsExactly<ArgumentException>(() => new TrainDefinition("bad tread",
            [new("tread", VehicleComponentKind.Wheel, "body")], [Body("body", 1), Body("axle", 1)],
            [new("mount", "axle", RigidPose3d.Identity)], [],
            [new("tread", "mount", new(0.2, 0.05, 0.5))]));
    }

    [TestMethod]
    public void InitializerRejectsInvalidStateSetsAndReportsUnsupportedTopology()
    {
        TrainDefinition wheel = WheelTrain();
        RigidBodyState root = new(RigidPose3d.Identity, Vector3d.Zero, Vector3d.Zero);
        var spin = VehicleConnectorInitialState.Revolute("bearing", 0, 0);
        Assert.ThrowsExactly<ArgumentException>(() => VehicleAssembly.Initialize(wheel, "carrier", default, [spin]));
        Assert.ThrowsExactly<ArgumentException>(() => VehicleAssembly.Initialize(wheel, "Carrier", root, [spin]));
        Assert.ThrowsExactly<ArgumentException>(() => VehicleAssembly.Initialize(wheel, "carrier", root, []));
        Assert.ThrowsExactly<ArgumentException>(() => VehicleAssembly.Initialize(wheel, "carrier", root, [spin, spin]));
        Assert.ThrowsExactly<ArgumentException>(() => VehicleAssembly.Initialize(wheel, "carrier", root,
            [VehicleConnectorInitialState.Spherical("bearing", Quaterniond.Identity, Vector3d.Zero)]));

        VehicleBodyDefinition[] bodies = [Body("a", 1), Body("b", 1), Body("c", 1)];
        VehicleAttachmentDefinition[] attachments = bodies.Select(body => new VehicleAttachmentDefinition(
            body.Id, body.Id, RigidPose3d.Identity)).ToArray();
        VehicleConnectorDefinition[] connectors =
        [
            new("a-b", VehicleConnectorKind.Spherical, "a", "b"),
            new("a-c", VehicleConnectorKind.Spherical, "a", "c"),
            new("b-c", VehicleConnectorKind.Spherical, "b", "c")
        ];
        var loop = new TrainDefinition("loop", [], bodies, attachments, connectors);
        VehicleConnectorInitialState[] seeds = connectors.Select(connector => VehicleConnectorInitialState.Spherical(
            connector.Id, Quaterniond.Identity, Vector3d.Zero)).ToArray();
        StringAssert.Contains(Assert.ThrowsExactly<NotSupportedException>(() => VehicleAssembly.Initialize(loop, "a", root, seeds)).Message,
            "b-c");
        var disconnected = new TrainDefinition("gap", [], bodies, attachments, [connectors[0]]);
        StringAssert.Contains(Assert.ThrowsExactly<ArgumentException>(() => VehicleAssembly.Initialize(
            disconnected, "a", root, [seeds[0]])).Message, "'c'");

        VehicleAssembly assembly = VehicleAssembly.Initialize(wheel, "carrier", root, [spin]);
        Assert.ThrowsExactly<KeyNotFoundException>(() => assembly.GetBodyIndex("Carrier"));
        Assert.ThrowsExactly<KeyNotFoundException>(() => assembly.GetConnectorIndex("Bearing"));
        Assert.ThrowsExactly<KeyNotFoundException>(() => assembly.Definition.GetAttachment("Tread"));
        Assert.ThrowsExactly<ArgumentException>(() => assembly.SampleAttachment(new([root]), "tread"));
    }

    [TestMethod]
    public void UnresolvableInitialGapIdentifiesTheConnector()
    {
        TrainDefinition definition = new("far origin", [], [Body("a", 1), Body("b", 1)],
            [new("a-frame", "a", new(new(1.1, 0, 0), Quaterniond.Identity)),
             new("b-frame", "b", new(new(-1.1, 0, 0), Quaterniond.Identity))],
            [new("pin", VehicleConnectorKind.Spherical, "a-frame", "b-frame")]);
        // The ULP at 1e16 m is 2 m. The two independently evaluated attachment origins
        // round to different coordinates, much more than the default 1e-10 m tolerance.
        RigidBodyState root = new(new(new(1e16, 0, 0), Quaterniond.Identity), Vector3d.Zero, Vector3d.Zero);
        var seed = VehicleConnectorInitialState.Spherical("pin", Quaterniond.Identity, Vector3d.Zero);
        var error = Assert.ThrowsExactly<ConstrainedSolveException>(() => VehicleAssembly.Initialize(definition, "a", root, [seed]));
        Assert.AreEqual(ConstrainedSolveFailure.InconsistentInitialState, error.Failure);
        StringAssert.Contains(error.Message, "'pin'");
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void MetreSeparationMustSurviveTheWorldState(bool rootAtB)
    {
        var rotated = new Quaterniond(0.5, 0.5, 0.5, 0.5);
        var seed = VehicleConnectorInitialState.Spherical("pin", Quaterniond.Identity, Vector3d.Zero);
        string rootId = rootAtB ? "b" : "a";
        // Body +Z maps to world +X under this rotation, without trigonometric rounding.
        TrainDefinition Definition(double arm) => new("precision", [], [Body("a", 1), Body("b", 1)],
            [new("a-frame", "a", new(new(0, 0, arm), Quaterniond.Identity)),
             new("b-frame", "b", new(new(0, 0, -arm), Quaterniond.Identity))],
            [new("pin", VehicleConnectorKind.Spherical, "a-frame", "b-frame")]);

        RigidBodyState Root(double x) => new(new(new(x, 0, 0), rotated), Vector3d.Zero, Vector3d.Zero);
        var error = Assert.ThrowsExactly<ConstrainedSolveException>(() =>
            VehicleAssembly.Initialize(Definition(0.5), rootId, Root(1e16), [seed]));
        Assert.AreEqual(ConstrainedSolveFailure.NumericalFailure, error.Failure);
        StringAssert.Contains(error.Message, "'pin'");
        Assert.AreEqual(1, error.Residual);

        CheckSeparation(VehicleAssembly.Initialize(Definition(1), rootId, Root(1e16), [seed]), 2);
        CheckSeparation(VehicleAssembly.Initialize(Definition(0.5), rootId, Root(0), [seed]), 1);

        static void CheckSeparation(VehicleAssembly result, double expected)
        {
            Vector3d a = result.InitialState.Bodies[result.GetBodyIndex("a")].Pose.Position;
            Vector3d b = result.InitialState.Bodies[result.GetBodyIndex("b")].Pose.Position;
            Assert.AreEqual(new Vector3d(expected, 0, 0), b - a);
        }
    }

    [TestMethod]
    [DataRow(false, 1.0)]
    [DataRow(false, -1.0)]
    [DataRow(true, 1.0)]
    [DataRow(true, -1.0)]
    public void SignedHingeRateMustSurviveTheWorldState(bool rootAtB, double rate)
    {
        var turn = new Quaterniond(0.5, 0.5, 0.5, 0.5);
        var definition = new TrainDefinition("rate precision", [], [Body("a", 1), Body("b", 1)],
            [new("a-frame", "a", new(Vector3d.Zero, turn)), new("b-frame", "b", new(Vector3d.Zero, turn))],
            [new("bearing", VehicleConnectorKind.Revolute, "a-frame", "b-frame")]);
        string rootId = rootAtB ? "b" : "a";
        var root = new RigidBodyState(RigidPose3d.Identity, Vector3d.Zero, new(0, System.Math.ScaleB(1, 54), 0));
        var error = Assert.ThrowsExactly<ConstrainedSolveException>(() => VehicleAssembly.Initialize(
            definition, rootId, root, [VehicleConnectorInitialState.Revolute("bearing", 0, rate)]));
        Assert.AreEqual(ConstrainedSolveFailure.NumericalFailure, error.Failure);
        StringAssert.Contains(error.Message, "'bearing'");
        Assert.AreEqual(1, error.Residual);

        VehicleAssembly resolved = VehicleAssembly.Initialize(definition, rootId, root,
            [VehicleConnectorInitialState.Revolute("bearing", 0, 4 * rate)]);
        RevoluteJointSample sample = RevoluteJointKinematics.Evaluate(resolved.Dynamics, resolved.InitialState, 0);
        Assert.AreEqual(4 * rate, sample.AngularRate, 1e-10);
    }

    private static VehicleBodyDefinition Body(string id, double mass) => new(id,
        new(mass, Matrix3x3d.Diagonal(2, 3, 4)));

    private static TrainDefinition WheelTrain() => new("carrier and wheel",
        [new("car", VehicleComponentKind.Car, "carrier", ["wheelset"]),
         new("wheelset", VehicleComponentKind.WheelAssembly, memberIds: ["tread-wheel"]),
         new("tread-wheel", VehicleComponentKind.Wheel, "wheel")],
        [Body("wheel", 0.5), Body("carrier", 2)],
        [new("carrier-bearing", "carrier", new(Vector3d.Zero, QuarterTurnZ)), new("tread", "wheel", RigidPose3d.Identity)],
        [new("bearing", VehicleConnectorKind.Revolute, "carrier-bearing", "tread")],
        [new("tread-wheel", "tread", new(0.2, 0.05, 0.5))]);
}
