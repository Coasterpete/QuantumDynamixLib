using System;
using System.Collections.Generic;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class BetaContactEntranceTests
{
    public TestContext TestContext { get; set; } = null!;
    private static readonly Quaterniond AxleY = new(0.5, 0.5, 0.5, 0.5);
    private static readonly Quaterniond AxleZ = new(0.5, -0.5, -0.5, -0.5);
    private static readonly Vector3d Speed = new(4, 0, 0);

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void ApprovedTrainAssemblesOnStraightEntranceAndExplicitSolverReportsRedundancy(bool eccentric)
    {
        var (system, state) = Entrance(eccentric);
        Assert.AreEqual(26, system.Dynamics.Bodies.Count);
        Assert.AreEqual(1, system.Dynamics.Joints.Count);
        Assert.AreEqual(24, system.Dynamics.RevoluteJoints.Count);
        Assert.AreEqual(123, system.Dynamics.BilateralConstraintCount);

        SphericalJoint coupler = system.Dynamics.Joints[0];
        TestMath.Near(state.Bodies[coupler.BodyA].Pose.TransformPoint(coupler.LocalAnchorA),
            state.Bodies[coupler.BodyB].Pose.TransformPoint(coupler.LocalAnchorB), 1e-14);
        foreach (RevoluteJoint joint in system.Dynamics.RevoluteJoints)
        {
            TestMath.Near(state.Bodies[joint.BodyA].Pose.TransformPoint(joint.LocalFrameA.Position),
                state.Bodies[joint.BodyB].Pose.TransformPoint(joint.LocalFrameB.Position), 1e-14);
            TestMath.Near(state.Bodies[joint.BodyA].Pose.TransformDirection(joint.LocalFrameA.TransformDirection(Vector3d.UnitX)),
                state.Bodies[joint.BodyB].Pose.TransformDirection(joint.LocalFrameB.TransformDirection(Vector3d.UnitX)), 1e-14);
        }

        var settings = new ContactSolverSettings(0.02, 0.1, 1e-5, 1e-5, geometry: new(positionTolerance: 1e-10));
        var contacts = WheelRailContactGeometry.Query(system, state, settings.Geometry).Contacts;
        Assert.AreEqual(24, contacts.Count);
        foreach (WheelRailContactSample contact in contacts)
        {
            bool running = contact.WheelId.EndsWith("running", StringComparison.Ordinal);
            bool guide = contact.WheelId.EndsWith("guide", StringComparison.Ordinal);
            double gap = running ? 0 : guide ? 0.002 : 0.003;
            Assert.AreEqual(gap, contact.Gap, 1e-9, contact.WheelId);
            Assert.AreEqual(0, contact.NormalVelocity, 1e-8, contact.WheelId);
            if (running) { TestMath.Near(default, contact.RelativeVelocity, 1e-8); }
        }

        RigidBodyLoads[] gravity = system.Dynamics.Bodies.Select(body => new RigidBodyLoads(new(0, 0, -9.81 * body.Mass), default)).ToArray();
        // A full-rank tree of bearings and coupler solves on its own. Each set of four running normals
        // contains the exact diagonal dependency on a plane, even before imposing the coupler.
        _ = ConstrainedMultibodyDynamics.Evaluate(system.Dynamics, state, gravity, ConstrainedSolverSettings.Default);
        Assert.AreEqual(16794.72, -gravity.Sum(load => load.Force.Z), 1e-8);
        var error = Assert.ThrowsExactly<ContactSolveException>(() =>
            ContactMultibodyIntegrator.Step(system, state, 0, 0.001, (_, _) => gravity, settings));
        Assert.AreEqual(ContactSolveFailure.IndeterminateReactions, error.Failure);
        var coulomb = Assert.ThrowsExactly<ContactSolveException>(() =>
            ContactMultibodyIntegrator.StepWithFriction(system, state, 0, 0.001, (_, _) => gravity, settings, new(0.20)));
        Assert.AreEqual(ContactSolveFailure.IndeterminateReactions, coulomb.Failure);

        var motion = ContactMultibodyIntegrator.StepFrictionlessMotion(system, state, 0, 0.001, (_, _) => gravity,
            settings, worldMomentDatum: new(state.Bodies[0].Pose.Position.X, 0, 0));
        Assert.IsNull(motion.ResolvedReactions);
        TestMath.Near(new(0, 0, 16.79472), motion.WorldContactImpulse, 1e-7);
        // The eccentric payload's first moment is 28 kg*m left of the rail-center datum.
        Assert.AreEqual(eccentric ? 28 * 9.81 * 0.001 : 0, motion.WorldContactAngularImpulse.X, 1e-7);
        Assert.AreEqual(24, motion.AcceptedContacts.Count);
        foreach (var body in motion.State.Bodies) { TestMath.Near(Speed, body.LinearVelocity, 1e-7); }
    }

    [TestMethod]
    public void SharedBogieEntranceAllowsFreeCarRollWhileMaintainingBothPinVelocities()
    {
        var (system, state) = Entrance(eccentric: true, shared: true);
        Assert.AreEqual(41, state.Bodies.Count);
        Assert.AreEqual(4, system.Dynamics.Joints.Count);
        Assert.AreEqual(36, system.Dynamics.RevoluteJoints.Count);
        Assert.AreEqual(192, system.Dynamics.BilateralConstraintCount);
        var rolling = state.Bodies.ToArray();
        Vector3d omega = new(1, 0, 0);
        RigidBodyState chassis = rolling[0];
        Vector3d referencePin = chassis.Pose.TransformPoint(system.Dynamics.Joints[0].LocalAnchorA);
        rolling[0] = new(chassis.Pose, Speed + Vector3d.Cross(omega, chassis.Pose.Position - referencePin), omega);
        foreach (SphericalJoint joint in system.Dynamics.Joints)
        {
            TestMath.Near(rolling[joint.BodyA].Pose.TransformPoint(joint.LocalAnchorA),
                rolling[joint.BodyB].Pose.TransformPoint(joint.LocalAnchorB), 1e-12);
            TestMath.Near(PointVelocity(rolling[joint.BodyA], joint.LocalAnchorA),
                PointVelocity(rolling[joint.BodyB], joint.LocalAnchorB), 1e-12);
        }
        var witness = WheelRailContactGeometry.Query(system, new(rolling), new(positionTolerance: 1e-10));
        Assert.AreEqual(36, witness.Contacts.Count);
        RigidBodyLoads[] gravity = system.Dynamics.Bodies.Select(body => new RigidBodyLoads(new(0, 0, -9.81 * body.Mass), default)).ToArray();
        _ = ConstrainedMultibodyDynamics.Evaluate(system.Dynamics, new(rolling), gravity, ConstrainedSolverSettings.Default);
        Assert.AreEqual(2228 * 9.81, -gravity.Sum(load => load.Force.Z), 1e-8);

        static Vector3d PointVelocity(RigidBodyState state, Vector3d local) => state.LinearVelocity
            + Vector3d.Cross(state.WorldAngularVelocity, state.Pose.TransformDirection(local));
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void ProductionCoulombCertificateDoesNotPublishUnprovedEntranceReactions(bool eccentric)
    {
        var (system, state) = Entrance(eccentric);
        var settings = new ContactSolverSettings(0.02, 0.1, 1e-5, 1e-5, geometry: new(positionTolerance: 1e-10));
        RigidBodyLoads[] gravity = system.Dynamics.Bodies.Select(body => new RigidBodyLoads(new(0, 0, -9.81 * body.Mass), default)).ToArray();
        Func<double, MultibodyState, IReadOnlyList<RigidBodyLoads>> loads = (_, _) => gravity;
        var friction = new CoulombFrictionSettings(0.20);
        long allocated = GC.GetAllocatedBytesForCurrentThread();
        int gen0 = GC.CollectionCount(0), gen1 = GC.CollectionCount(1), gen2 = GC.CollectionCount(2);
        long start = System.Diagnostics.Stopwatch.GetTimestamp();
        var result = ContactMultibodyIntegrator.CertifyCoulombImpulse(system, state, 0, 0.001, loads, settings, friction, 5_000_000);
        double elapsed = System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        allocated = GC.GetAllocatedBytesForCurrentThread() - allocated;
        TestContext.WriteLine(FormattableString.Invariant($"Certificate ms={elapsed:F3}, bytes={allocated}, GC={GC.CollectionCount(0) - gen0}/{GC.CollectionCount(1) - gen1}/{GC.CollectionCount(2) - gen2}"));
        TestContext.WriteLine($"Entrance eccentric={eccentric}: {result.Status}, work {result.VerificationWorkUsed}, {result.Diagnostic}");
        TestContext.WriteLine($"Radii {result.MaximumLinearVelocityDeviation:R}, {result.MaximumAngularVelocityDeviation:R}, {result.WorldContactImpulseUncertainty:R}, peak={System.Diagnostics.Process.GetCurrentProcess().PeakWorkingSet64}");
        Assert.AreEqual(CoulombImpulseStatus.BoundedMotion, result.Status, result.Diagnostic);
        Assert.AreEqual(CoulombReactionEvidence.Unresolved, result.ReactionEvidence);
        Assert.IsTrue(2 * result.WorldContactImpulseUncertainty <= settings.ImpulseTolerance);
        Assert.IsTrue(2 * result.MaximumLinearVelocityDeviation <= settings.VelocityTolerance);
        Assert.IsTrue(2 * result.MaximumAngularVelocityDeviation <= settings.Joints.AngularConstraints.AngularVelocityTolerance);
        TestMath.Near(new(0, 0, 16.79472), result.WorldContactImpulse!.Value, 1e-7);
        foreach (var body in result.PostImpulseVelocityState!.Bodies) { TestMath.Near(Speed, body.LinearVelocity, 1e-7); }
        if (Environment.GetEnvironmentVariable("QD_ENTRANCE_SWEEP") is "1" or "shared")
        { MeasureAdditionalEntrances(eccentric); }
    }

    private void MeasureAdditionalEntrances(bool eccentric)
    {
        foreach (bool shared in new[] { false, true })
        foreach (double h in shared ? eccentric ? new[] { .001 } : new[] { .001, .0005, .00025 } : new[] { .0005, .00025 })
        {
            if (!shared && Environment.GetEnvironmentVariable("QD_ENTRANCE_SWEEP") == "shared") { continue; }
            var (system, state) = Entrance(eccentric, shared);
            var settings = new ContactSolverSettings(0.02, 0.1, 1e-5, 1e-5, geometry: new(positionTolerance: 1e-10));
            var gravity = system.Dynamics.Bodies.Select(b => new RigidBodyLoads(new(0, 0, -9.81 * b.Mass), default)).ToArray();
            long start = System.Diagnostics.Stopwatch.GetTimestamp(), bytes = GC.GetAllocatedBytesForCurrentThread();
            int g0 = GC.CollectionCount(0), g1 = GC.CollectionCount(1), g2 = GC.CollectionCount(2);
            var result = ContactMultibodyIntegrator.CertifyCoulombImpulse(system, state, 0, h, (_, _) => gravity,
                settings, new(.20), 5_000_000);
            TestContext.WriteLine($"eccentric={eccentric} shared={shared} h={h} {result.Status} work={result.VerificationWorkUsed} radii={result.MaximumLinearVelocityDeviation:R}/{result.MaximumAngularVelocityDeviation:R}/{result.WorldContactImpulseUncertainty:R} ms={System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds} bytes={GC.GetAllocatedBytesForCurrentThread()-bytes} gc={GC.CollectionCount(0)-g0}/{GC.CollectionCount(1)-g1}/{GC.CollectionCount(2)-g2} peak={System.Diagnostics.Process.GetCurrentProcess().PeakWorkingSet64} {result.Diagnostic}");
            if (shared && eccentric && result.Status == CoulombImpulseStatus.UnresolvedMotion)
            {
                StringAssert.Contains(result.Diagnostic!, "zero impulse on 24 of 36 contacts");
                StringAssert.Contains(result.Diagnostic!, "220 comparison bases");
                Assert.IsNull(result.PostImpulseVelocityState);
                Assert.IsNull(result.WorldContactImpulse);
                continue;
            }
            Assert.AreEqual(CoulombImpulseStatus.BoundedMotion, result.Status, result.Diagnostic);
            Assert.AreEqual(CoulombReactionEvidence.Unresolved, result.ReactionEvidence);
            Assert.IsTrue(2 * result.MaximumLinearVelocityDeviation <= settings.VelocityTolerance);
            Assert.IsTrue(2 * result.MaximumAngularVelocityDeviation <= settings.Joints.AngularConstraints.AngularVelocityTolerance);
            Assert.IsTrue(2 * result.WorldContactImpulseUncertainty <= settings.ImpulseTolerance);
            Assert.IsTrue(result.VerificationWorkUsed <= 5_000_000);
            if (!shared || !eccentric)
            {
                foreach (var body in result.PostImpulseVelocityState!.Bodies) { TestMath.Near(Speed, body.LinearVelocity, 1e-7); }
            }
            TestMath.Near(new(0, 0, gravity.Sum(x => -x.Force.Z) * h), result.WorldContactImpulse!.Value, 1e-7);
        }
    }

    [TestMethod]
    [DataRow(.001)]
    [DataRow(.0005)]
    [DataRow(.00025)]
    public void SharedBogieFreeRollBalancesMomentum(double h)
    {
        var (system, state) = Entrance(true, shared: true);
        var settings = new ContactSolverSettings(0.02, 0.1, 1e-5, 1e-5, geometry: new(positionTolerance: 1e-10));
        var gravity = system.Dynamics.Bodies.Select(b => new RigidBodyLoads(new(0, 0, -9.81 * b.Mass), default)).ToArray();
        var result = ContactMultibodyIntegrator.CertifyCoulombImpulse(system, state, 0, h, (_, _) => gravity,
            settings, new(.20), 5_000_000);
        TestContext.WriteLine($"Free roll h={h} work={result.VerificationWorkUsed} radii={result.MaximumLinearVelocityDeviation:R}/{result.MaximumAngularVelocityDeviation:R}/{result.WorldContactImpulseUncertainty:R} impulse={result.WorldContactImpulse}");
        Assert.AreEqual(CoulombImpulseStatus.BoundedMotion, result.Status, result.Diagnostic);
        Assert.AreEqual(CoulombReactionEvidence.Unresolved, result.ReactionEvidence);
        Assert.IsTrue(2 * result.MaximumLinearVelocityDeviation <= settings.VelocityTolerance);
        Assert.IsTrue(2 * result.MaximumAngularVelocityDeviation <= settings.Joints.AngularConstraints.AngularVelocityTolerance);
        Assert.IsTrue(2 * result.WorldContactImpulseUncertainty <= settings.ImpulseTolerance);
        // Independent parallel-axis sum about the two pins. The passengers
        // are at pin height, the empty car COM is 0.25 m below the axis.
        double inertia = 100 + 460 * .25 * .25 + 300 * .4 * .4;
        double omega = -28 * 9.81 * h / inertia;
        var bodies = result.PostImpulseVelocityState!.Bodies;
        TestMath.Near(new(omega, 0, 0), bodies[0].WorldAngularVelocity, 1e-7);
        TestMath.Near(Speed + new Vector3d(0, 115, 28) * (omega / 760), bodies[0].LinearVelocity, 1e-7);
        for (int i = 1; i < bodies.Count; i++) { TestMath.Near(Speed, bodies[i].LinearVelocity, 1e-7); }
        TestMath.Near(new(0, 115 * omega, 2228 * 9.81 * h + 28 * omega), result.WorldContactImpulse!.Value, 1e-7);
    }

    internal static (WheelRailContactSystem System, MultibodyState State) Entrance(bool eccentric, bool shared = false)
    {
        const double length = 36;
        const double railRadius = 0.08;
        var track = new HeartlineTrack(SplineCurve3d.Clamped([default, new(length, 0, 0)], 1),
            Vector3d.UnitZ, TrackOffsetProfile.Constant(default, length));
        var profiles = new RailCrossSection([Arc(Vector3d.UnitZ), Arc(Vector3d.UnitY), Arc(-Vector3d.UnitY), Arc(-Vector3d.UnitZ)]);
        RailDefinition Rail(string id, double y) => new(id, TrackOffsetProfile.Constant(new(0, y, 0), length), profiles,
            ScalarFunctions.Constant(0, length, 0));
        var rails = new RailGeometry(track, new([Rail("left", 0.6), Rail("right", -0.6)]),
            new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));

        var empty = new RigidBodyMassProperties(460, Matrix3x3d.Diagonal(100, 270, 320));
        var masses = new List<RigidBodyMassProperties>();
        var states = new List<RigidBodyState>();
        var bearings = new List<RevoluteJoint>();
        var wheels = new List<WheelDefinition>();
        var patches = new List<RailContactPatch>();
        var pairs = new List<WheelRailPair>();
        var carCenter = new FixedPassengerMassProperties[2];
        for (int car = 0; car < 2; car++)
        {
            bool offset = eccentric && car == 0;
            carCenter[car] = FixedPassengerLoads.Combine(empty, new(0, 0, 0.4),
                [Passenger(offset ? 95 : 75, 0.45, 0.4), Passenger(offset ? 55 : 75, 0.45, -0.4),
                 Passenger(offset ? 90 : 75, -0.45, 0.4), Passenger(offset ? 60 : 75, -0.45, -0.4)]);
            masses.Add(carCenter[car].Body);
            states.Add(new(new(CarDatum(car) + carCenter[car].CenterInCar, Quaterniond.Identity), Speed, default));
        }
        var joints = new List<SphericalJoint>();
        if (shared)
        {
            var bogieMass = new RigidBodyMassProperties(140, Matrix3x3d.Diagonal(35, 45, 65));
            for (int bogie = 0; bogie < 3; bogie++)
            {
                masses.Add(bogieMass);
                states.Add(new(new(BogieDatum(bogie) + new Vector3d(0, 0, 0.15), Quaterniond.Identity), Speed, default));
            }
            for (int car = 0; car < 2; car++)
            {
                joints.Add(new(car, car + 2, carCenter[car].ToCenterRelative(new(-1.8, 0, 0.65)), new(0, 0, 0.5)));
                joints.Add(new(car, car + 3, carCenter[car].ToCenterRelative(new(1.8, 0, 0.65)), new(0, 0, 0.5)));
            }
        }
        else
        {
            joints.Add(new(0, 1, carCenter[0].ToCenterRelative(new(1.80, 0, 0.65)),
                carCenter[1].ToCenterRelative(new(-1.80, 0, 0.65))));
        }
        int carriers = shared ? 3 : 2;
        for (int carrier = 0; carrier < carriers; carrier++)
        {
            foreach (int axle in new[] { -1, 1 })
            {
                foreach (int side in new[] { -1, 1 })
                {
                    AddWheel(carrier, axle, side, "running", 0, 0.180, 0.024, 0.100, 12, 0.60, 0.260, AxleY, 4 / 0.180);
                    AddWheel(carrier, axle, side, "guide", side > 0 ? 1 : 2, 0.100, 0.020, 0.060, 5, 0.782, 0, AxleZ, 0);
                    AddWheel(carrier, axle, side, "upstop", 3, 0.120, 0.022, 0.080, 7, 0.60, -0.203, AxleY, 0);
                }
            }
        }
        return (new(new(masses, joints, bearings), rails, wheels, patches, pairs), new(states));

        void AddWheel(int carrier, int axle, int side, string role, int face, double radius, double halfWidth, double crown,
            double mass, double y, double z, Quaterniond frame, double spin)
        {
            string id = $"{(shared ? "bogie" : "car")}-{carrier}/axle-{axle}/side-{side}/{role}";
            int body = shared ? carrier + 2 : carrier;
            Vector3d point = new(axle * (shared ? 0.45 : 0.90), side * y, z);
            Vector3d world = (shared ? BogieDatum(carrier) : CarDatum(carrier)) + point;
            int index = masses.Count;
            double transversal = mass * (3 * radius * radius + 4 * halfWidth * halfWidth) / 12;
            masses.Add(new(mass, Matrix3x3d.Diagonal(0.5 * mass * radius * radius, transversal, transversal)));
            states.Add(new(new(world, frame), Speed, new(spin, 0, 0)));
            bearings.Add(new(body, index, new(states[body].Pose.InverseTransformPoint(world), frame), RigidPose3d.Identity));
            wheels.Add(new(id, index, RigidPose3d.Identity, new(radius, halfWidth, crown)));
            patches.Add(new(id, side > 0 ? "left" : "right", face, world.X - 0.25, world.X + 0.25,
                0.35, 0.65, RailMaterialSide.PositiveAreaVector));
            pairs.Add(new(id, id));
        }

        Vector3d CarDatum(int car) => shared ? new(2.8 + 3.6 * car, 0, 0) : new(car == 0 ? 2.5 : 6.1, 0, 0);
        static Vector3d BogieDatum(int bogie) => new(1 + 3.6 * bogie, 0, 0);
        static FixedPassengerLoad Passenger(double m, double x, double y) => new(m, new(new(x, y, 0.65), Quaterniond.Identity));
        static SplineCurve3d Arc(Vector3d normal)
        {
            double w = System.Math.Sqrt(0.5);
            Vector3d tangent = Vector3d.Cross(Vector3d.UnitX, normal);
            return SplineCurve3d.Clamped([(normal + tangent) * (w * railRadius), normal * (railRadius / w),
                (normal - tangent) * (w * railRadius)], 2, [1, w, 1]);
        }
    }
}
