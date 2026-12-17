using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Operations;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;
using Bcl = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class KinematicMechanicsTests
{
    [TestMethod]
    public void SharedPinClosesBothCarsWithIndependentRollAndRejectsSpacingError()
    {
        var turn = Quaterniond.FromAxisAngle(Vector3d.UnitZ, .4);
        var shared = new Vector3d(3, 2, 1);
        var local = new RigidPose3d(new(-1.8, 0, .25), Quaterniond.Identity);
        var other = new Vector3d(1.8, 0, .25);
        foreach (int side in new[] { -1, 1 })
        {
            var axis = turn.Rotate(Vector3d.UnitX);
            var world = new RigidPose3d(side < 0 ? shared - 3.6 * axis : shared, turn);
            var pin = new KinematicGuideTarget(other, side < 0 ? shared : shared + 3.6 * axis);
            const double tilt = .2;
            var guide = new KinematicGuideTarget(local.Position + Vector3d.UnitY,
                world.TransformPoint(new(0, Bcl.Cos(tilt), side * Bcl.Sin(tilt))));
            KinematicHingeResult Place(KinematicGuideTarget second, CancellationToken token = default) =>
                KinematicHingePlacement.FitBetweenPins(world, local, second, [guide], -.5, .5, 0, 1e-8, token);
            var result = Place(pin);
            Assert.AreEqual(ArticulatedPlacementStatus.Complete, result.Status);
            var pose = result.ChildWorldPose!.Value;
            TestMath.Near(world.Position, pose.TransformPoint(local.Position), 1e-12);
            TestMath.Near(pin.WorldPoint, pose.TransformPoint(other), 1e-12);
            Assert.AreEqual(side * tilt, result.AngleRadians!.Value, 1e-8);
            Assert.IsNull(Place(pin with { WorldPoint = pin.WorldPoint + axis * .001 }).ChildWorldPose);
            Assert.AreEqual(ArticulatedPlacementStatus.Cancelled, Place(pin, new(true)).Status);
            Assert.AreEqual(ArticulatedPlacementStatus.Ambiguous, Place(new(local.Position, shared)).Status);
        }
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void OffCentreSaddleHingePreservesPivotAxisAndDimensions(bool rear)
    {
        double sign = rear ? -1 : 1;
        var pivot = new Vector3d(3, 1, -2);
        // +X of the parent joint is world +Z, so this is a yaw hinge.
        var parent = new RigidPose3d(pivot, Quaterniond.FromAxisAngle(Vector3d.UnitY, -Bcl.PI / 2));
        var child = new RigidPose3d(new(sign, 0, 0.2), parent.Orientation);
        const double angle = 0.4;
        var target = pivot + new Vector3d(sign * 2 * Bcl.Cos(angle), sign * 2 * Bcl.Sin(angle), 0);
        var guide = new KinematicGuideTarget(new(3 * sign, 0, 0.2), target);
        var fit = KinematicHingePlacement.Fit(parent, child, [guide], -1, 1, 0, 1e-8);
        Assert.AreEqual(ArticulatedPlacementStatus.Complete, fit.Status);
        Assert.AreEqual(angle, fit.AngleRadians!.Value, 1e-8);
        var fitted = fit.ChildWorldPose!.Value;
        TestMath.Near(pivot, fitted.TransformPoint(child.Position), 1e-12);
        TestMath.Near(Vector3d.UnitZ, fitted.TransformDirection(child.TransformDirection(Vector3d.UnitX)), 1e-12);
        Assert.AreEqual(2, (fitted.TransformPoint(guide.ChildLocalPoint) - pivot).Length, 1e-12);
        TestMath.Near(target, fitted.TransformPoint(guide.ChildLocalPoint), 1e-8);

        var atLimit = KinematicHingePlacement.Fit(parent, child, [guide], -0.2, 0.2, 0, 1e-8);
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved, atLimit.Status);
        Assert.IsNull(atLimit.ChildWorldPose);
        Assert.AreEqual(ArticulatedPlacementStatus.Ambiguous,
            KinematicHingePlacement.Fit(parent, child, [new(child.Position, pivot)], -1, 1, 0, 1e-8).Status);
        Assert.AreEqual(ArticulatedPlacementStatus.Cancelled, KinematicHingePlacement.Fit(parent, child, [guide],
            -1, 1, 0, 1e-8, cancellationToken: new CancellationToken(true)).Status);

        // The first fit carries an off-guide hitch into world space. A second
        // hinge rotates about the trailer's longitudinal axis through that hitch.
        var hitch = new RigidPose3d(fitted.TransformPoint(new(2 * sign, 0.3, 0.2)), fitted.Orientation);
        var trailerPoint = Vector3d.UnitY;
        var trailerTarget = hitch.TransformPoint(new(0, Bcl.Cos(angle), Bcl.Sin(angle)));
        var trailer = KinematicHingePlacement.Fit(hitch, RigidPose3d.Identity, [new(trailerPoint, trailerTarget)],
            -1, 1, 0, 1e-8);
        Assert.AreEqual(ArticulatedPlacementStatus.Complete, trailer.Status);
        TestMath.Near(hitch.Position, trailer.ChildWorldPose!.Value.Position, 1e-12);
        var conflicting = KinematicHingePlacement.Fit(hitch, RigidPose3d.Identity,
            [new(trailerPoint, trailerTarget), new(-trailerPoint, trailerTarget)], -1, 1, 0, 1e-8);
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved, conflicting.Status);
        Assert.IsNull(conflicting.ChildWorldPose);
    }

    [TestMethod]
    public void CircleWheelsHaveIndependentPhaseThroughSeamStopAndReversal()
    {
        const double radius = 10, rollingRadius = 0.2;
        var quadrature = new QuadratureSettings(1e-12, 1e-13);
        var track = new HeartlineTrack(SplineFoundationTests.QuarterCircle(radius), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 16), lengthSettings: quadrature);
        double length = track.HeartlineStations.Length;
        double seam = length / 2;
        var rails = new RailGeometry(track, new([
            RailTestFixtures.Rail("inner", new(0, 0.5, 0), length),
            RailTestFixtures.Rail("outer", new(0, -0.5, 0), length)
        ]), RailTestFixtures.Settings);
        var a = RouteVehiclePlacementTests.Bind("a", "start", "seam", rails, 0, seam);
        var b = RouteVehiclePlacementTests.Bind("b", "seam", "end", rails, seam, length);
        var route = new GeometryBackedRoute(new("curve", [new("a"), new("b")]), [a, b]);

        foreach (var (id, effectiveGuideRadius, axleSign) in new[] { ("inner", 9.5, 1), ("outer", 10.5, -1) })
        {
            var path = new KinematicWheelPath(route, [id, id], 1e-9, quadrature);
            const double reference = 4, at = 12;
            // Race distinct phase anchors on the same prepared path.
            System.Threading.Tasks.Parallel.For(0, 16, i =>
            {
                double origin = reference + i % 2;
                var reading = At(at, origin, i);
                Assert.AreEqual(i + axleSign * (at - origin) / radius * effectiveGuideRadius / rollingRadius,
                    reading.PhaseRadians, 1e-9);
            });
            var advanced = At(at, reference, 0);
            Assert.AreEqual(1, advanced.Visit.VisitIndex);
            Assert.AreEqual((at - reference) / radius * effectiveGuideRadius, advanced.SignedGuideTravelMetres, 1e-10);
            Assert.AreEqual(axleSign * (at - reference) / radius * effectiveGuideRadius / rollingRadius, advanced.PhaseRadians, 1e-9);
            var stopped = At(at, at, advanced.PhaseRadians);
            Assert.AreEqual(0, stopped.SignedGuideTravelMetres);
            Assert.AreEqual(advanced.PhaseRadians, stopped.PhaseRadians);
            Assert.AreEqual(advanced.WorldPose, stopped.WorldPose);
            var returned = At(reference, at, advanced.PhaseRadians);
            Assert.AreEqual(0, returned.PhaseRadians, 1e-12);
            Assert.IsNull(path.Sample(at, reference, 0, null, -Vector3d.UnitZ, rollingRadius, 1e-9, 1e-9));
            Assert.IsNull(path.Sample(at, reference, 0, RigidPose3d.Identity, -Vector3d.UnitZ, rollingRadius, 1e-9, 1e-9));

            KinematicWheelSample At(double station, double referenceStation, double phase)
            {
                double theta = station / radius;
                var centre = new Vector3d(effectiveGuideRadius * Bcl.Cos(theta), effectiveGuideRadius * Bcl.Sin(theta), rollingRadius);
                double heading = theta + (axleSign > 0 ? Bcl.PI : 0);
                var mount = new RigidPose3d(centre, Quaterniond.FromAxisAngle(Vector3d.UnitZ, heading));
                return path.Sample(station, referenceStation, phase, mount, -Vector3d.UnitZ, rollingRadius, 1e-9, 1e-9)!.Value;
            }
        }
    }
}
