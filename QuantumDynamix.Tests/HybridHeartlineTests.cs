using System;
using System.Collections.Generic;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class HybridHeartlineTests
{
    private static readonly HybridHeartlineStart Start = new(RigidPose3d.Identity, 5);

    [TestMethod]
    public void ReusesOnlyUnaffectedPrefixAndRecomputesConstraintFromNewEntrance()
    {
        HybridHeartlineRegion a = Force("a", 1, 0);
        HybridHeartlineRegion b = Force("b", 1, 0);
        int resolutions = 0;
        HybridHeartlineRegion c = HybridHeartlineRegion.ConstraintAuthored("c", (entrance, _) =>
        {
            resolutions++;
            return Geometry("candidate", entrance.RiderPose.Position.X, 3);
        });
        var session = new HybridHeartlineSession();
        var tolerances = new HybridHeartlineTolerances(ForceOnsetMetresPerSecondCubed: 1e-6);

        HybridHeartlineResult first = session.Build(1, [a, b, c], Start, Vector3d.Zero, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.Completed, first.Status, first.Message);
        Assert.AreEqual(13, first.Regions[^1].Exit.StationMetres, 1e-10);
        Assert.AreEqual(2.6, first.Regions[^1].Exit.ElapsedSeconds, 1e-9);
        Assert.AreEqual(1, resolutions);

        HybridHeartlineResult edited = session.Build(2, [a, Force("b", 2, 0), c], Start, Vector3d.Zero, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.Completed, edited.Status, edited.Message);
        Assert.AreEqual(1, edited.ReusedRegions);
        Assert.AreEqual(2, resolutions);
        Assert.AreSame(first.Regions[0], edited.Regions[0]);
        TestMath.Near(new(18, 0, 0), edited.Regions[^1].Exit.RiderPose.Position, 1e-10);
        Assert.AreEqual(18, edited.Regions[^1].Exit.StationMetres, 1e-10);
        Assert.AreSame(edited, session.Current);

        HybridHeartlineResult mismatched = session.Build(3, [a, Geometry("b", 1, 3)], Start, Vector3d.Zero, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.JoinMismatch, mismatched.Status);
        Assert.AreEqual(4, mismatched.FailedJoin!.Value.PositionMetres, 1e-10);
        Assert.AreSame(edited, session.Current);
        Assert.AreEqual(HybridHeartlineStatus.Superseded, session.Build(2, [a], Start, default, tolerances).Status);
    }

    [TestMethod]
    public void ReentrantNewerRevisionSupersedesEarlierPublication()
    {
        var session = new HybridHeartlineSession();
        HybridHeartlineRegion a = Force("a", 1, 0);
        var tolerances = new HybridHeartlineTolerances();
        HybridHeartlineRegion blocked = HybridHeartlineRegion.ConstraintAuthored("constraint", (_, _) =>
        {
            var newer = session.Build(2, [a], Start, Vector3d.Zero, tolerances);
            Assert.AreEqual(HybridHeartlineStatus.Completed, newer.Status);
            return a;
        });
        var old = session.Build(1, [blocked], Start, Vector3d.Zero, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.Superseded, old.Status);
        Assert.AreEqual(2L, session.Current!.Revision);
    }

    [TestMethod]
    public void MeasuresPhysicalCircuitClosureAndRejectsOpenPath()
    {
        const double radius = 10;
        double time = 2 * System.Math.PI * radius / Start.SpeedMetresPerSecond;
        double lateral = Start.SpeedMetresPerSecond * Start.SpeedMetresPerSecond / radius;
        var tolerances = new HybridHeartlineTolerances(ForceOnsetMetresPerSecondCubed: 1e-6);
        var session = new HybridHeartlineSession();
        HybridHeartlineResult loop = session.Build(1, [Force("one", time / 3, lateral), Force("two", time / 3, lateral),
            Force("three", time / 3, lateral)], Start, Vector3d.Zero, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.Completed, loop.Status, loop.Message);
        HybridHeartlineJoin seam = HybridHeartlineSession.CheckClosure(loop, tolerances);
        Assert.IsTrue(seam.Matches);
        Assert.AreEqual(0, seam.PositionMetres, 1e-3);
        Assert.AreEqual(0, seam.OrientationRadians, 1e-4);
        Assert.AreEqual(0, seam.CurvaturePerMetre!.Value, 1e-4);
        Assert.AreEqual(2 * System.Math.PI * radius, loop.Regions[^1].Exit.StationMetres, 1e-6);

        HybridHeartlineResult open = session.Build(2, [Force("one", time / 3, lateral), Force("two", time / 3, lateral)],
            Start, Vector3d.Zero, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.Completed, open.Status, open.Message);
        Assert.IsFalse(HybridHeartlineSession.CheckClosure(open, tolerances).Matches);
    }

    [TestMethod]
    public void OptimizesThreeRegionCircuitAndIndependentlyChecksSeam()
    {
        const double radius = 10;
        double exactDuration = 2 * System.Math.PI * radius / Start.SpeedMetresPerSecond / 3;
        double lateral = Start.SpeedMetresPerSecond * Start.SpeedMetresPerSecond / radius;
        var tolerances = new HybridHeartlineTolerances(ForceOnsetMetresPerSecondCubed: 1e-6);
        var result = HybridHeartlineOptimizer.Optimize((values, _) =>
                [Force("one", values[0], lateral), Force("two", values[0], lateral), Force("three", values[0], lateral)],
            [new OptimizationVariable(0.01, exactDuration - 0.02, exactDuration + 0.02)],
            [[exactDuration - 0.016], [exactDuration + 0.02]], Start, Vector3d.Zero, tolerances,
            options: new NonlinearOptimizationOptions { MaximumEvaluations = 250 });

        Assert.IsTrue(result.IsFeasible, $"{result.Optimization.Status}: {result.Optimization.MaximumConstraintViolation}, {result.Endpoint}");
        Assert.AreEqual(exactDuration, result.Optimization.Variables![0], 1e-4);
        Assert.IsTrue(HybridHeartlineSession.CheckClosure(result.Candidate!, tolerances).Matches);
    }

    [TestMethod]
    public void IndependentlyRejectedConstraintKeepsCandidateInfeasible()
    {
        HybridHeartlineBoundary target = new(1, 5, new(new(5, 0, 0), Quaterniond.Identity), 5, 0, 0,
            Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero);
        var result = HybridHeartlineOptimizer.Optimize((values, _) => [Force("straight", values[0], 0)],
            [new OptimizationVariable(1, 0.5, 1.5)], [[1.0]], Start, Vector3d.Zero, new(), terminalTarget: target,
            inequalityCount: 1, evaluate: (_, _, _, inequalities) => { inequalities[0] = -1; return true; },
            verifyAdditionalConstraints: (_, _) => false);
        Assert.IsTrue(result.Optimization.IsFeasible);
        Assert.IsTrue(result.Endpoint!.Value.Matches);
        Assert.IsFalse(result.IsFeasible);
        Assert.IsNotNull(result.Candidate);
    }

    private static HybridHeartlineRegion Force(string id, double duration, double lateral) =>
        HybridHeartlineRegion.ForceAuthored(id, new(Constant(ProfileDomain.Time, duration, lateral),
            Constant(ProfileDomain.Time, duration, 0), Constant(ProfileDomain.Time, duration, 0)), new() { MaximumStep = 0.2 });

    private static HybridHeartlineRegion Geometry(string id, double origin, double length)
    {
        SplineCurve3d curve = SplineCurve3d.Clamped(new Vector3d[]
            { new(origin, 0, 0), new(origin + 1, 0, 0), new(origin + 2, 0, 0), new(origin + length, 0, 0) }, 3);
        var track = new HeartlineTrack(curve, Vector3d.UnitZ, TrackOffsetProfile.Constant(Vector3d.Zero, 2 * length));
        double station = track.HeartlineStations.Length;
        var zero = new ScalarTimeline(ProfileDomain.Distance,
            [FunctionSegment.Transition(0, station, 0, 0)]);
        var region = new Region(ProfileDomain.Distance, 0, station, new Dictionary<string, ScalarTimeline> { ["a"] = zero });
        var profile = new LongitudinalAccelerationProfile([new LongitudinalAccelerationBinding(region, "a")], 0,
            [1e-12, 1e-12, 1e-12, 1e-12]);
        return HybridHeartlineRegion.GeometryAuthored(id, track, (speed, _) => profile.IntegrateDistance(speed,
            new DistanceTrajectorySettings(1e-9, 1e-9, 20, 100_000)));
    }

    private static ScalarTimeline Constant(ProfileDomain domain, double end, double value) =>
        new(domain, [new CustomFunction(0, end, (_, _) => new(value))]);
}
