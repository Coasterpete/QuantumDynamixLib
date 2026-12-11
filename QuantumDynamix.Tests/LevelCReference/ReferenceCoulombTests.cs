using System;
using System.Collections.Generic;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using Bcl = System.Math;

namespace QuantumDynamix.Tests.LevelCReference;

[TestClass]
public sealed class ReferenceCoulombTests
{
    [TestMethod]
    public void DiskProjectionRecoversAnalyticStickingAndSlidingWithRedundantBilateralRows()
    {
        ReferenceBilateral[] bilateral = [new([0, 0, 0, 2], 0.5), new([0, 0, 0, -1], -0.25)];
        ReferenceContact[] contact = [new([1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], 0, 0.25)];
        var sliding = ReferenceCoulomb.Solve([-2, 3, 4, 0], bilateral, contact);
        Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, sliding.Status);
        Assert.AreEqual(1, sliding.BilateralRank);
        Near([0, 2.7, 3.6, 0.25], sliding.Velocity!);
        Near([2, -0.3, -0.4], sliding.Impulses!);
        Assert.IsTrue(sliding.PhysicalResidual < 1e-10);

        var sticking = ReferenceCoulomb.Solve([-2, 0.3, 0.1, 0], bilateral, contact);
        Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, sticking.Status);
        Near([0, 0, 0, 0.25], sticking.Velocity!);
        Near([2, -0.3, -0.1], sticking.Impulses!);
        var inconsistent = ReferenceCoulomb.Solve([-2, 3, 4, 0], [bilateral[0], bilateral[1] with { TargetSpeed = 0 }], contact);
        Assert.AreEqual(ReferenceSolveStatus.UnresolvedBilateralConstraints, inconsistent.Status);
        Assert.IsNull(inconsistent.Velocity);
    }

    [TestMethod]
    public void IdenticalReducedNormalsCanHaveTwoAdmissibleYawRatesAtIdenticalNetNormalImpulse()
    {
        // Two supports on opposite sides of a yawing assembly. Their roll motion is eliminated.
        // The tangent speed at each support is vx +/- omega, and the unused second tangent is locked.
        ReferenceContact[] contacts = [new([1, 0, 0], [0, 1, 1], [0, 0, 0], 0, 0.2),
            new([1, 0, 0], [0, 1, -1], [0, 0, 0], 0, 0.2)];
        var left = ReferenceCoulomb.Solve([-1, 2, 0], [], contacts, [0.8, -0.15, 0, 0, 0, 0]);
        var right = ReferenceCoulomb.Solve([-1, 2, 0], [], contacts, [0, 0, 0, 0.8, -0.15, 0]);
        Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, left.Status);
        Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, right.Status);
        Near([0, 1.8, -0.2], left.Velocity!);
        Near([0, 1.8, 0.2], right.Velocity!);
        Near([1, -0.2, 0, 0, 0, 0], left.Impulses!);
        Near([0, 0, 0, 1, -0.2, 0], right.Impulses!);
        Assert.IsTrue(left.Iterations > 0 && right.Iterations > 0);
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void IndependentEntranceFindsPhysicalCoulombCandidatesWithoutAssumingUniqueWheelLoads(bool eccentric)
    {
        const double step = 0.001;
        var (system, initial) = BetaContactEntranceTests.Entrance(eccentric);
        var mass = new ReferenceEntranceMass(system.Dynamics, initial);
        ReferenceBilateral[] bilateral = Bilaterals(system.Dynamics, initial, mass);

        var contacts = new List<ReferenceContact>();
        var seeds = new List<double>();
        var alternate = new List<double>();
        for (int i = 0; i < system.Wheels.Count; i++)
        {
            var wheel = system.Wheels[i];
            RigidBodyState body = initial.Bodies[wheel.BodyIndex];
            bool running = wheel.Id.EndsWith("running", StringComparison.Ordinal);
            bool guide = wheel.Id.EndsWith("guide", StringComparison.Ordinal);
            double side = Bcl.Sign(body.Pose.Position.Y);
            Vector3d normal = running ? Vector3d.UnitZ : guide ? side * Vector3d.UnitY : -Vector3d.UnitZ;
            Vector3d along = Vector3d.UnitX;
            Vector3d across = Vector3d.Cross(normal, along);
            Vector3d arm = body.Pose.InverseTransformDirection(-normal * wheel.Tread.Radius);
            double gap = running ? 0 : guide ? 0.002 : 0.003;
            contacts.Add(new(mass.PointRow(wheel.BodyIndex, arm, normal), mass.PointRow(wheel.BodyIndex, arm, along),
                mass.PointRow(wheel.BodyIndex, arm, across), -gap / step, 0.20));
            double carResultant = 856 * 9.81 * step;
            bool loadedCar = wheel.Id.StartsWith("car-0/", StringComparison.Ordinal) && eccentric;
            double leftRightOffset = loadedCar ? side * 28 * 9.81 * step / 0.6 / 4 : 0;
            double reaction = running ? carResultant / 4 + leftRightOffset : 0;
            double diagonalDirection = side * (wheel.Id.Contains("/axle-1/", StringComparison.Ordinal) ? 1 : -1);
            seeds.AddRange([reaction, 0, 0]);
            alternate.AddRange([reaction + (running ? 0.5 * diagonalDirection : 0), 0, 0]);
        }

        double[] free = mass.Velocity(new(0, 0, -9.81 * step));
        double[] steady = mass.Velocity(default);
        var unseeded = ReferenceCoulomb.Solve(free, bilateral, contacts.ToArray(), tolerance: 1e-8);
        var first = ReferenceCoulomb.Solve(free, bilateral, contacts.ToArray(), seeds.ToArray(), tolerance: 1e-8);
        var second = ReferenceCoulomb.Solve(free, bilateral, contacts.ToArray(), alternate.ToArray(), tolerance: 1e-8);
        foreach (var result in new[] { unseeded, first, second })
        {
            Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, result.Status,
                $"projection {result.ProjectionResidual:R}, physical {result.PhysicalResidual:R}");
            Assert.AreEqual(123, result.BilateralRank);
            Near(steady, result.Velocity!, 1e-8);
            double total = 0;
            for (int i = 0; i < contacts.Count; i++) { total += result.Impulses![i * 3]; }
            Assert.AreEqual(16.79472, total, 1e-8);
        }

        double separation = first.Impulses!.Zip(second.Impulses!, (a, b) => Bcl.Abs(a - b)).Max();
        Assert.AreEqual(0.5, separation, 1e-8);
        // The analytical steady solution has zero tangential impulse. The bound used in the
        // fixed-configuration uniqueness proof remains satisfied even at the open guide/upstop rows.
        foreach (ReferenceContact contact in contacts)
        {
            double slack = ReferenceOrthogonalBasis.Dot(contact.Normal, steady) - contact.MinimumNormalSpeed;
            double slip = double.Hypot(ReferenceOrthogonalBasis.Dot(contact.Tangent1, steady),
                ReferenceOrthogonalBasis.Dot(contact.Tangent2, steady));
            Assert.IsTrue(slack + 1e-12 >= contact.Coefficient * slip);
        }

    }

    [TestMethod]
    [DataRow(0.001)]
    [DataRow(0.0005)]
    [DataRow(0.00025)]
    public void WholeTrainStraightFlightLocalizesBothTransfersAndChecksInelasticImpulse(double nominalStep)
    {
        const double gap = 0.003, gravity = 9.81;
        double expectedTime = Bcl.Sqrt(2 * gap / gravity);
        double expectedImpactSpeed = gravity * expectedTime;
        var (system, initial) = BetaContactEntranceTests.Entrance(eccentric: false);
        double totalMass = system.Dynamics.Bodies.Sum(body => body.Mass);
        foreach (double direction in new[] { 1.0, -1.0 })
        {
            // Translation with uniform applied acceleration is an exact unforced-angular phase of this fixture.
            // Locate each end of the 3 mm free gap by bracketing the independently evolved displacement.
            double low = 0, high = nominalStep;
            while (0.5 * gravity * high * high < gap) { low = high; high += nominalStep; }
            while (high - low > 12.5e-6)
            {
                double mid = low + (high - low) / 2;
                if (0.5 * gravity * mid * mid < gap) { low = mid; } else { high = mid; }
            }
            Assert.IsTrue(low <= expectedTime && high >= expectedTime);
            double impact = low + (high - low) / 2;
            Vector3d lift = (direction > 0 ? gap : 0) * Vector3d.UnitZ;
            var atContact = new MultibodyState(initial.Bodies.Select(body => new RigidBodyState(
                new(body.Pose.Position + lift, body.Pose.Orientation), body.LinearVelocity, body.BodyAngularVelocity)));
            var mass = new ReferenceEntranceMass(system.Dynamics, atContact);
            var contacts = new List<ReferenceContact>();
            var active = new List<bool>();
            foreach (WheelDefinition wheel in system.Wheels)
            {
                var body = atContact.Bodies[wheel.BodyIndex];
                bool upstop = wheel.Id.EndsWith("upstop", StringComparison.Ordinal);
                bool guide = wheel.Id.EndsWith("guide", StringComparison.Ordinal);
                bool engaged = !guide && (direction > 0 ? upstop : !upstop);
                active.Add(engaged);
                Vector3d normal = guide ? Bcl.Sign(body.Pose.Position.Y) * Vector3d.UnitY : upstop ? -Vector3d.UnitZ : Vector3d.UnitZ;
                Vector3d arm = body.Pose.InverseTransformDirection(-normal * wheel.Tread.Radius);
                double openGap = guide ? 0.002 : engaged ? 0 : gap;
                contacts.Add(new(mass.PointRow(wheel.BodyIndex, arm, normal), mass.PointRow(wheel.BodyIndex, arm, Vector3d.UnitX),
                    mass.PointRow(wheel.BodyIndex, arm, Vector3d.Cross(normal, Vector3d.UnitX)), -openGap / nominalStep, 0));
            }
            double[] free = mass.Velocity(direction * gravity * impact * Vector3d.UnitZ);
            double[] steady = mass.Velocity(default);
            var result = ReferenceCoulomb.Solve(free, Bilaterals(system.Dynamics, atContact, mass), contacts.ToArray(), tolerance: 1e-8);
            Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, result.Status, $"{direction}, {result.PhysicalResidual:R}");
            Near(steady, result.Velocity!, 1e-8);
            double impulse = 0;
            for (int i = 0; i < contacts.Count; i++)
            {
                double normal = result.Impulses![i * 3];
                if (active[i]) { impulse += normal; }
                else { Assert.AreEqual(0, normal, 1e-9); }
            }
            Assert.AreEqual(totalMass * expectedImpactSpeed, impulse, totalMass * gravity * 6.25e-6 + 1e-8);
            double loss = (ReferenceOrthogonalBasis.Dot(free, free) - ReferenceOrthogonalBasis.Dot(result.Velocity!, result.Velocity!)) / 2;
            Assert.AreEqual(totalMass * Bcl.Pow(gravity * impact, 2) / 2, loss, 1e-7);
        }
    }

    internal static ReferenceBilateral[] Bilaterals(MultibodySystem dynamics, MultibodyState state, ReferenceEntranceMass mass)
    {
        Vector3d[] worldAxes = [Vector3d.UnitX, Vector3d.UnitY, Vector3d.UnitZ];
        var rows = new List<ReferenceBilateral>();
        foreach (var joint in dynamics.Joints)
        {
            foreach (Vector3d axis in worldAxes)
            { rows.Add(new(mass.RelativePointRow(joint.BodyA, joint.LocalAnchorA, joint.BodyB, joint.LocalAnchorB, axis), 0)); }
        }
        foreach (var joint in dynamics.RevoluteJoints)
        {
            foreach (Vector3d axis in worldAxes)
            { rows.Add(new(mass.RelativePointRow(joint.BodyA, joint.LocalFrameA.Position, joint.BodyB, joint.LocalFrameB.Position, axis), 0)); }
            foreach (Vector3d axis in new[] { Vector3d.UnitY, Vector3d.UnitZ })
            {
                Vector3d world = state.Bodies[joint.BodyA].Pose.TransformDirection(joint.LocalFrameA.TransformDirection(axis));
                rows.Add(new(mass.RelativeAngularRow(joint.BodyA, joint.BodyB, world), 0));
            }
        }
        return rows.ToArray();
    }

    private static void Near(double[] expected, double[] actual, double tolerance = 1e-10)
    {
        Assert.AreEqual(expected.Length, actual.Length);
        for (int i = 0; i < expected.Length; i++) { Assert.AreEqual(expected[i], actual[i], tolerance, $"component {i}"); }
    }
}

// Independent square-root mass scaling and wheel/bearing virtual-work rows for the aligned entrance.
internal sealed class ReferenceEntranceMass
{
    private readonly MultibodyState state;
    private readonly (double LinearScale, double[,] Lower)[] factors;

    internal ReferenceEntranceMass(MultibodySystem dynamics, MultibodyState state)
    {
        this.state = state;
        factors = dynamics.Bodies.Select(body => (Bcl.Sqrt(body.Mass), Lower(body.BodyInertia))).ToArray();
    }

    internal double[] Velocity(Vector3d linearChange)
    {
        var result = new double[6 * factors.Length];
        for (int i = 0; i < factors.Length; i++)
        {
            var (scale, lower) = factors[i];
            Vector3d v = (state.Bodies[i].LinearVelocity + linearChange) * scale;
            Vector3d w = state.Bodies[i].BodyAngularVelocity;
            int k = 6 * i;
            (result[k], result[k + 1], result[k + 2]) = (v.X, v.Y, v.Z);
            result[k + 3] = lower[0, 0] * w.X + lower[1, 0] * w.Y + lower[2, 0] * w.Z;
            result[k + 4] = lower[1, 1] * w.Y + lower[2, 1] * w.Z;
            result[k + 5] = lower[2, 2] * w.Z;
        }
        return result;
    }

    internal double[] PointRow(int body, Vector3d local, Vector3d worldDirection)
    {
        var row = new double[6 * factors.Length];
        AddPoint(row, body, local, worldDirection);
        return row;
    }

    internal double[] ScaleRawVelocity(ReadOnlySpan<double> raw)
    {
        var scaled = new double[raw.Length];
        for (int i = 0; i < factors.Length; i++)
        {
            var (mass, l) = factors[i];
            int k = 6 * i;
            for (int axis = 0; axis < 3; axis++) { scaled[k + axis] = raw[k + axis] * mass; }
            scaled[k + 3] = l[0, 0] * raw[k + 3] + l[1, 0] * raw[k + 4] + l[2, 0] * raw[k + 5];
            scaled[k + 4] = l[1, 1] * raw[k + 4] + l[2, 1] * raw[k + 5];
            scaled[k + 5] = l[2, 2] * raw[k + 5];
        }
        return scaled;
    }

    internal double[] ScaleRawRow(double[,] raw, int index)
    {
        var row = new double[raw.GetLength(1)];
        for (int i = 0; i < factors.Length; i++)
        {
            int k = 6 * i;
            for (int axis = 0; axis < 3; axis++) { row[k + axis] = raw[index, k + axis] / factors[i].LinearScale; }
            SetAngular(row, i, new(raw[index, k + 3], raw[index, k + 4], raw[index, k + 5]));
        }
        return row;
    }

    internal double[] RelativePointRow(int a, Vector3d localA, int b, Vector3d localB, Vector3d direction)
    {
        var row = new double[6 * factors.Length];
        AddPoint(row, a, localA, -direction);
        AddPoint(row, b, localB, direction);
        return row;
    }

    internal double[] RelativeAngularRow(int a, int b, Vector3d direction)
    {
        var row = new double[6 * factors.Length];
        SetAngular(row, a, state.Bodies[a].Pose.InverseTransformDirection(-direction));
        SetAngular(row, b, state.Bodies[b].Pose.InverseTransformDirection(direction));
        return row;
    }

    private void AddPoint(double[] row, int body, Vector3d local, Vector3d worldDirection)
    {
        Vector3d scaled = worldDirection / factors[body].LinearScale;
        int k = 6 * body;
        (row[k], row[k + 1], row[k + 2]) = (scaled.X, scaled.Y, scaled.Z);
        SetAngular(row, body, Vector3d.Cross(local, state.Bodies[body].Pose.InverseTransformDirection(worldDirection)));
    }

    private void SetAngular(double[] row, int body, Vector3d angular)
    {
        int k = 6 * body + 3;
        double[,] lower = factors[body].Lower;
        row[k] = angular.X / lower[0, 0];
        row[k + 1] = (angular.Y - lower[1, 0] * row[k]) / lower[1, 1];
        row[k + 2] = (angular.Z - lower[2, 0] * row[k] - lower[2, 1] * row[k + 1]) / lower[2, 2];
    }

    private static double[,] Lower(Matrix3x3d inertia)
    {
        double l11 = Bcl.Sqrt(inertia.M11);
        double l21 = inertia.M21 / l11, l31 = inertia.M31 / l11;
        double l22 = Bcl.Sqrt(inertia.M22 - l21 * l21);
        double l32 = (inertia.M32 - l31 * l21) / l22;
        double l33 = Bcl.Sqrt(inertia.M33 - l31 * l31 - l32 * l32);
        return new[,] { { l11, 0, 0 }, { l21, l22, 0 }, { l31, l32, l33 } };
    }
}
