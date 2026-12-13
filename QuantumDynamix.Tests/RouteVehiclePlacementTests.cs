using System.Collections.Generic;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Operations;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;
using Bcl = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class RouteVehiclePlacementTests
{
    [TestMethod]
    public void SharedAxleAcrossSeamAndReturnVisitUsesDirectedStationAndBank()
    {
        var track = new HeartlineTrack(RailTestFixtures.Line(20), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 20), RailTestFixtures.Constant(Bcl.PI / 6, 20));
        var rails = Rails(track);
        var a = Bind("a", "start", "seam", rails, 0, 10);
        var b = Bind("b", "seam", "end", rails, 10, 20);
        var route = new GeometryBackedRoute(new("shuttle", [new("a"), new("b"), new("b", TrackTravelDirection.Reverse)]), [a, b, b]);
        var front = ArticulatedPathPlacement.PlaceOnRoute(route, 12, 3, [new(8, 11)], 1e-9).Pose!.Value;
        Assert.AreEqual(9, front.TrailingStationMetres, 1e-9);
        Assert.AreEqual(0, route.Locate(front.TrailingStationMetres).VisitIndex);
        Assert.AreEqual(1, route.Locate(front.LeadingStationMetres).VisitIndex);
        var rear = ArticulatedPathPlacement.PlaceOnRoute(route, front.TrailingStationMetres, 2, [new(6, 8)], 1e-9).Pose!.Value;
        Assert.AreEqual(front.TrailingAxle, rear.LeadingAxle);
        TestMath.Near(new(10.5, 0, 0), front.BodyFrame.Position, 1e-9);
        TestMath.Near(new(0, -0.5, Bcl.Sqrt(3) / 2), front.BodyFrame.Up, 1e-9);

        TrailingAxleBranch[] returnBranch = [new(22, 26)];
        var returnPose = ArticulatedPathPlacement.PlaceOnRoute(route, 27, 3, returnBranch, 1e-9).Pose!.Value;
        Assert.AreEqual(2, route.Locate(returnPose.TrailingStationMetres).VisitIndex);
        TestMath.Near(new(13, 0, 0), returnPose.LeadingAxle, 1e-9);
        TestMath.Near(new(16, 0, 0), returnPose.TrailingAxle, 1e-9);
        TestMath.Near(-Vector3d.UnitX, returnPose.BodyFrame.Forward, 1e-9);
        TestMath.Near(front.BodyFrame.Up, returnPose.BodyFrame.Up, 1e-9);
        var stopped = ArticulatedPathPlacement.PlaceOnRoute(route, 27, 3, returnBranch, 1e-9, preferredBranch: 0);
        Assert.AreEqual(returnPose, stopped.Pose!.Value);
        var reversedAlongRoute = ArticulatedPathPlacement.PlaceOnRoute(route, 26, 3, returnBranch, 1e-9, preferredBranch: 0);
        TestMath.Near(new(14, 0, 0), reversedAlongRoute.Pose!.Value.LeadingAxle, 1e-9);
    }

    [TestMethod]
    public void CircularWheelbaseUsesChordRatherThanArcLength()
    {
        const double radius = 20, wheelbase = 5;
        var circle = SplineFoundationTests.QuarterCircle(radius);
        var lengths = new QuadratureSettings(1e-12, 1e-13);
        var track = new HeartlineTrack(circle, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 32), lengthSettings: lengths);
        double length = track.HeartlineStations.Length;
        var edge = Bind("circle", "a", "b", Rails(track), 0, length);
        var route = new GeometryBackedRoute(new("curve", [new("circle")]), [edge]);
        var onRoute = ArticulatedPathPlacement.PlaceOnRoute(route, 12, wheelbase, [new(6, 8)], 1e-9);
        var onTrack = ArticulatedPathPlacement.Place(track, 12, wheelbase, [new(6, 8)], 1e-9);
        double separation = 2 * radius * Bcl.Asin(wheelbase / (2 * radius));
        Assert.AreEqual(12 - separation, onRoute.Pose!.Value.TrailingStationMetres, 1e-9);
        Assert.AreEqual(onTrack, onRoute);
    }

    [TestMethod]
    public void BankedHelixMatchesIndependentChordAndTransportedUp()
    {
        const double radius = 10, rise = 2, bank = 0.3;
        const double lead = 0.8, trail = 0.5;
        const int spans = 64;
        var controls = new List<Vector3d> { Point(0) };
        var knots = new List<double> { 0, 0, 0, 0 };
        for (int span = 0; span < spans; span++)
        {
            double from = (double)span / spans, to = (double)(span + 1) / spans;
            controls.Add(Point(from) + Slope(from) / (3 * spans));
            controls.Add(Point(to) - Slope(to) / (3 * spans));
            knots.Add(to);
            knots.Add(to);
        }
        controls.Add(Point(1));
        knots.Add(1);
        knots.Add(1);
        var helix = new SplineCurve3d(new SplineDefinition(3, knots), controls);
        var track = new HeartlineTrack(helix, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 11),
            RailTestFixtures.Constant(bank, 11), lengthSettings: new QuadratureSettings(1e-12, 1e-13));
        var edge = Bind("helix", "in", "out", Rails(track), 0, track.HeartlineStations.Length);
        var route = new GeometryBackedRoute(new("helix", [new("helix")]), [edge]);
        double scale = Bcl.Sqrt(radius * radius + rise * rise);
        double spacing = (Point(lead) - Point(trail)).Length;
        var result = ArticulatedPathPlacement.PlaceOnRoute(route, scale * lead, spacing,
            [new(scale * 0.45, scale * 0.55)], 1e-9);
        var pose = result.Pose!.Value;
        Assert.AreEqual(scale * trail, pose.TrailingStationMetres, 2e-7);
        TestMath.Near(Point(lead), pose.LeadingAxle, 2e-7);
        TestMath.Near(Point(trail), pose.TrailingAxle, 2e-7);
        // The analytic Frenet frame twists by rise/scale radians per parameter radian.
        // Undo that twist to obtain the parallel-transported up, then apply bank.
        const double middle = (lead + trail) / 2;
        var normal = new Vector3d(-Bcl.Cos(middle), -Bcl.Sin(middle), 0);
        var binormal = new Vector3d(rise * Bcl.Sin(middle), -rise * Bcl.Cos(middle), radius) / scale;
        double phase = rise / scale * middle - bank;
        Vector3d up = binormal * Bcl.Cos(phase) + normal * Bcl.Sin(phase);
        Vector3d forward = (Point(lead) - Point(trail)).Normalized();
        Vector3d bodyUp = (up - Vector3d.Dot(up, forward) * forward).Normalized();
        TestMath.Near(bodyUp, pose.BodyFrame.Up, 2e-6);

        static Vector3d Point(double t) => new(radius * Bcl.Cos(t), radius * Bcl.Sin(t), rise * t);
        static Vector3d Slope(double t) => new(-radius * Bcl.Sin(t), radius * Bcl.Cos(t), rise);
    }

    [TestMethod]
    public void BranchSelectionAndCoverageFailureDoNotReturnAPose()
    {
        var rails = RailTestFixtures.Straight(RailTestFixtures.Rail("rail", default, 10));
        var a = Bind("a", "start", "end", rails, 0, 10);
        var route = new GeometryBackedRoute(new("return", [new("a"), new("a", TrackTravelDirection.Reverse)]), [a, a]);
        TrailingAxleBranch[] branches = [new(6, 8), new(11, 13)];
        // The higher station is world X=6. Each monotone bracket crosses X=8.
        Assert.AreEqual(ArticulatedPlacementStatus.Ambiguous,
            ArticulatedPathPlacement.PlaceOnRoute(route, 14, 2, branches, 1e-9).Status);
        Assert.AreEqual(12, ArticulatedPathPlacement.PlaceOnRoute(route, 14, 2, branches, 1e-9, preferredBranch: 1)
            .Pose!.Value.TrailingStationMetres, 1e-9);
        Assert.AreEqual(ArticulatedPlacementStatus.NoMatchingBranch,
            ArticulatedPathPlacement.PlaceOnRoute(route, 14, 2, [new(13, 14)], 1e-9).Status);
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved,
            ArticulatedPathPlacement.PlaceOnRoute(route, 14, 2, branches, 1e-9, maximumEvaluations: 1).Status);
        Assert.AreEqual(ArticulatedPlacementStatus.Cancelled,
            ArticulatedPathPlacement.PlaceOnRoute(route, 14, 2, branches, 1e-9, cancellationToken: new CancellationToken(true)).Status);

        var brokenTrack = new HeartlineTrack(RailTestFixtures.Line(10, new(11, 0, 0)), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 10));
        var broken = Bind("b", "end", "exit", Rails(brokenTrack), 0, 10);
        var disconnected = new GeometryBackedRoute(new("broken", [new("a"), new("b")]), [a, broken]);
        var acrossGap = ArticulatedPathPlacement.PlaceOnRoute(disconnected, 11, 3, [new(7, 10)], 1e-9);
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved, acrossGap.Status);
        Assert.IsNull(acrossGap.Pose);
    }

    internal static DirectedTrackGeometry Bind(string id, string start, string end, RailGeometry rails, double a, double b)
    {
        double length = b - a;
        return new(new(id, start, end, length, [new(id, 0, length)], true), rails, 1, a, b);
    }

    private static RailGeometry Rails(HeartlineTrack track) => new(track,
        new([RailTestFixtures.Rail("rail", default, track.HeartlineStations.Length)]), RailTestFixtures.Settings);
}
