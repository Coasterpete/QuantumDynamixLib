using System;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Operations;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class DirectedTrackGeometryTests
{
    private static readonly RailJunctionTolerances Tol = new(1e-4, 1e-4, 1e-4);
    private static readonly RailJunctionMatch[] Match = [new("left", "left", 1, 1), new("right", "right", 1, 1)];

    [TestMethod]
    public void JunctionChecksGaugeRailIdsAndRepresentabilityWithAuthoredProfiles()
    {
        var rails = Straight(default, new(20, 0, 0), 0.60);
        var a = Bind("a", "start", "seam", rails, 0, 10);
        var b = Bind("b", "seam", "finish", rails, 10, 20);
        var good = RailJunction.Validate(a, TrackTravelDirection.Forward, b, TrackTravelDirection.Forward, Match, Tol);
        Assert.AreEqual(RailJunctionStatus.Aligned, good.Status);
        Assert.IsLessThan(1e-10, good.SectionControlBoundMetres!.Value);
        var backward = RailJunction.Validate(b, TrackTravelDirection.Reverse, a, TrackTravelDirection.Reverse, Match, Tol);
        Assert.AreEqual(RailJunctionStatus.Aligned, backward.Status);
        Assert.AreEqual(RailJunctionStatus.AmbiguousCorrespondence, RailJunction.Validate(a, TrackTravelDirection.Forward,
            b, TrackTravelDirection.Forward, [Match[0], Match[0]], Tol).Status);

        var wrong = Bind("b", "seam", "finish", Straight(new(10, 0, 0), new(20, 0, 0), 0.601), 0, 10);
        var mismatch = RailJunction.Validate(a, TrackTravelDirection.Forward, wrong, TrackTravelDirection.Forward, Match, Tol);
        Assert.AreEqual(RailJunctionStatus.Mismatch, mismatch.Status);
        Assert.AreEqual(0.002, mismatch.GaugeMismatchMetres!.Value, 1e-12);

        var far = Straight(new(1e14, 0, 0), new(1e14 + 20, 0, 0), 0.60);
        Assert.AreEqual(RailJunctionStatus.Unresolved, RailJunction.Validate(Bind("a", "start", "seam", far, 0, 10),
            TrackTravelDirection.Forward, Bind("b", "seam", "finish", far, 10, 20), TrackTravelDirection.Forward, Match, Tol).Status);
    }

    [TestMethod]
    public void DockChecksTheActualLockAndWorldRailSeam()
    {
        var approach = Bind("approach", "start", "edge", Straight(new(10, 0, 0), new(10, 10, 0), 0.60), 0, 10);
        var deck = Bind("deck", "deck-port", "exit", Straight(default, new(10, 0, 0), 0.60), 0, 10);
        // About +Z maps the deck's local +X onto the fixed approach's +Y.
        var pose = new RigidPose3d(new(10, 10, 0), Quaterniond.FromAxisAngle(Vector3d.UnitZ, System.Math.PI / 2));
        var dock = new RideTrackDock("port", pose, 1e-3, 1e-3);
        var state = new RideTrackPose(pose, "port", true);
        var assembly = new RideMovingTrack("deck", [dock], state);
        var link = new RideDockConnection(new("approach"), new("deck"), "deck", "port");
        Assert.AreEqual(RailJunctionStatus.Aligned, RailJunction.ValidateDock(approach, deck, link, assembly, new(state), Match, Tol).Status);
        Assert.AreEqual(RailJunctionStatus.DockNotReady, RailJunction.ValidateDock(approach, deck, link, assembly,
            new(state, new(0.001, 0, 0)), Match, Tol).Status);
        Assert.AreEqual(RailJunctionStatus.DockNotReady, RailJunction.ValidateDock(approach, deck, link, assembly,
            new(state with { Locked = false }), Match, Tol).Status);
        var outsideSeam = new RideTrackPose(new(pose.Position + new Vector3d(0.0005, 0, 0), pose.Orientation), "port", true);
        Assert.AreEqual(RailJunctionStatus.Mismatch, RailJunction.ValidateDock(approach, deck, link, assembly,
            new(outsideSeam), Match, Tol).Status);
    }

    [TestMethod]
    public void FootprintsRetainVisitDirectionAndPhysicalEdgeCoordinates()
    {
        var rails = Straight(default, new(20, 0, 0), 0.6);
        var a = Bind("a", "start", "mid", rails, 0, 10);
        var b = Bind("b", "mid", "end", rails, 10, 20);
        RideTraversal reverseB = new("b", TrackTravelDirection.Reverse);
        var route = new GeometryBackedRoute(new("shuttle", [new("a"), new("b"), reverseB]), [a, b, b]);
        Assert.AreEqual(0, route.Locate(10, EvaluationSide.Left).VisitIndex);
        Assert.AreEqual(1, route.Locate(10).VisitIndex);
        Assert.AreEqual(2, route.Locate(23).VisitIndex);
        Assert.AreEqual(17, route.Locate(23).HeartlineStationMetres);
        var footprint = route.Footprint(18, 23, pass: 4);
        Assert.AreEqual(4, footprint.Pass);
        Assert.AreEqual(new RideEdgeSpan(new("b"), 8, 10), footprint.Spans[0]);
        Assert.AreEqual(new RideEdgeSpan(reverseB, 10, 7), footprint.Spans[1]);
    }

    [TestMethod]
    public void QuarterCircleKeepsHeartlineSpineAndIndividualRailArcLengthsDistinct()
    {
        double angle = System.Math.PI / 2;
        var track = new HeartlineTrack(SplineFoundationTests.QuarterCircle(50), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(new(0, 0.20, 0), 100));
        var arrangement = new RailArrangement([
            new("inner", TrackOffsetProfile.Constant(new(0, 0.40, 0), 100), new([TrackProfiles.Circle(0.08)]),
                ScalarFunctions.Constant(0, 100, 0.03)),
            new("outer", TrackOffsetProfile.Constant(new(0, -0.80, 0), 100), new([TrackProfiles.Circle(0.06)]),
                ScalarFunctions.Constant(0, 100, -0.01))],
            [new("gauge", "inner", "outer", RailSpacingMeasurement.Euclidean, ScalarFunctions.Constant(0, 100, 1.2))]);
        var rails = new RailGeometry(track, arrangement, new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
        Assert.AreEqual(50 * angle, rails.HeartlineLength, 1e-8);
        Assert.AreEqual(49.8 * angle, rails.CreateSpineDistanceMap().Length, 1e-8);
        Assert.AreEqual(49.4 * angle, rails.CreateRailDistanceMap("inner").Length, 1e-8);
        Assert.AreEqual(50.6 * angle, rails.CreateRailDistanceMap("outer").Length, 1e-8);
        Assert.AreEqual(1.20, rails.MeasureSpacing("gauge", rails.HeartlineLength / 2), 1e-10);
    }

    private static DirectedTrackGeometry Bind(string id, string start, string end, RailGeometry rails, double a, double b) =>
        new(new(id, start, end, b - a, [new(id + "-block", 0, b - a)], true), rails, 1, a, b);

    private static RailGeometry Straight(Vector3d a, Vector3d b, double gaugeHalf)
    {
        const double domain = 32;
        var track = new HeartlineTrack(SplineCurve3d.Clamped([a, b], 1), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, domain));
        return new(track, new([Rail("left", gaugeHalf, 0.08, 0.03), Rail("right", -gaugeHalf, 0.06, 0.01)]),
            new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));

        static RailDefinition Rail(string id, double offset, double radius, double roll) => new(id,
            TrackOffsetProfile.Constant(new(0, offset, 0), domain), new([TrackProfiles.Circle(radius)]),
            ScalarFunctions.Constant(0, domain, roll));
    }
}
