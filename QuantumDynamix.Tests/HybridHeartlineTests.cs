using System;
using System.Collections.Generic;
using System.Linq;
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

    [TestMethod]
    public void MixedGeometryDistanceTimeClosureUsesFourIndependentPerturbations()
    {
        const double radius = 50;
        const double speed = 10;
        double quarter = System.Math.PI * radius / 2;
        double halfTime = 2 * quarter / speed;
        var initial = new HybridHeartlineStart(RigidPose3d.Identity, speed);
        Vector3d gravity = new(0, 0, -9.81);
        var tolerances = new HybridHeartlineTolerances();
        var curve = SplineCurve3d.Clamped([default, new(radius, 0, 0), new(radius, radius, 0)], 2,
            [1, System.Math.Sqrt(0.5), 1]);
        var track = new HeartlineTrack(curve, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 2 * quarter));
        HybridHeartlineRegion first = HybridHeartlineRegion.GeometryAuthored("geometry", track, (v, _) =>
        {
            double length = track.HeartlineStations.Length;
            var region = new Region(ProfileDomain.Distance, 0, length,
                new Dictionary<string, ScalarTimeline> { ["a"] = new(ProfileDomain.Distance, [ScalarFunctions.Constant(0, length, 0)]) });
            return new LongitudinalAccelerationProfile([new(region, "a")], 0, [0, 0, 0, 0])
                .IntegrateDistance(v, new(1e-9, 1e-9, 32, 100_000));
        });
        var integration = new InverseHeartlineSettings { MaximumStep = 0.5,
            PositionToleranceMetres = 1e-6, OrientationToleranceRadians = 1e-7 };
        var variables = new OptimizationVariable[] { new(0.1, -0.5, 0.5), new(0.1, -0.5, 0.5),
            new(0.1, -0.5, 0.5), new(0.1, -0.5, 0.5) };
        var nominal = new HybridHeartlineSession().Build(0, Candidate([0, 0, 0, 0]), initial, gravity, tolerances);
        Assert.AreEqual(HybridHeartlineStatus.Completed, nominal.Status, nominal.Message);
        Assert.IsTrue(HybridHeartlineSession.CheckClosure(nominal, tolerances).Matches);
        Assert.AreEqual(2 * System.Math.PI * radius, nominal.Regions[^1].Exit.StationMetres, 1e-6);

        var smoothEndpoint = new NonlinearOptimizationProblem(variables, 4, 0, 0,
            (values, residuals, _, _) =>
            {
                var candidate = new HybridHeartlineSession().Build(0, Candidate(values), initial, gravity, tolerances);
                if (candidate.Status != HybridHeartlineStatus.Completed) { return false; }
                var exit = candidate.Regions[^1].Exit;
                residuals[0] = exit.RiderPose.Position.X;
                residuals[1] = exit.RiderPose.Position.Y;
                residuals[2] = exit.RiderPose.Position.Z;
                residuals[3] = 10 * (exit.SpeedMetresPerSecond - speed);
                return true;
            });
        var start = NonlinearOptimizer.Minimize(smoothEndpoint, [[0.12, -0.10, 0.08, 0.10]],
            new NonlinearOptimizationOptions { MaximumEvaluations = 1_500 });
        var result = HybridHeartlineOptimizer.Optimize((values, _) => Candidate(values), variables,
            [start.Variables!.ToArray()], initial, gravity, tolerances,
            options: new NonlinearOptimizationOptions { MaximumEvaluations = 900 });
        Assert.IsTrue(result.IsFeasible, $"{result.Optimization.Status} {result.Optimization.MaximumConstraintViolation} {result.Endpoint}");
        var fresh = new HybridHeartlineSession().Build(0, Candidate(result.Optimization.Variables!.ToArray()), initial, gravity, tolerances);
        Assert.IsTrue(HybridHeartlineSession.CheckClosure(fresh, tolerances).Matches);
        TestMath.Near(default, fresh.Regions[^1].Exit.RiderPose.Position, 1e-3);
        var timeSamples = nominal.Regions[^1].Reconstruction!.Samples;
        InverseHeartlineSample interior = timeSamples[timeSamples.Count / 2];
        double angle = System.Math.PI + speed * interior.ElapsedSeconds / radius;
        TestMath.Near(new(radius * System.Math.Sin(angle), radius * (1 - System.Math.Cos(angle)), 0),
            interior.RiderPose.Position, 1e-5);
        TestMath.Near(new(0, 2, 9.81), interior.RiderSpecificForce, 1e-9);

        var infeasible = HybridHeartlineOptimizer.Optimize((v, _) => Candidate([0, 0, 0, v[0]]), [new(0.1, 0.35, 0.5)],
            [[0.4]], initial, gravity, tolerances, options: new NonlinearOptimizationOptions { MaximumEvaluations = 50 });
        Assert.IsFalse(infeasible.IsFeasible);
        // Integral of 256*u^4*(1-u)^4 on [0,1] equals 256/630.
        Assert.IsGreaterThan(tolerances.SpeedMetresPerSecond, 0.35 * halfTime * 256 / 630);

        IReadOnlyList<HybridHeartlineRegion> Candidate(ReadOnlySpan<double> v) =>
            [first, ForceRegion("distance", ProfileDomain.Distance, quarter, v[0], v[2], 0),
             ForceRegion("time", ProfileDomain.Time, halfTime, v[1], 0, v[3])];

        HybridHeartlineRegion ForceRegion(string id, ProfileDomain domain, double end, double lateral, double vertical, double tangential) =>
            HybridHeartlineRegion.ForceAuthored(id, new(Bump(domain, end, 2, lateral), Bump(domain, end, 9.81, vertical),
                tangentialCoordinateAcceleration: Bump(domain, end, 0, tangential)), integration);

        static ScalarTimeline Bump(ProfileDomain domain, double end, double baseline, double amplitude)
        {
            var polynomial = ScalarFunctions.Polynomial(0, 1, [baseline, 0, 0, 0, amplitude * 256, -amplitude * 1024,
                amplitude * 1536, -amplitude * 1024, amplitude * 256]);
            return new(domain, [ScalarFunctions.Remap(polynomial, 0, end)]);
        }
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
