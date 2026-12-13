using System;
using System.Collections.Generic;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.IO;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Operations;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;
using Bcl = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class ReliabilityTests
{
    private static HeartlineTrack Flat() => new(RailTestFixtures.Line(), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 10));

    [TestMethod]
    [DataRow(1)]
    [DataRow(-1)]
    public void CoincidentStop(int sign)
    {
        var simulation = new PrescribedPathSimulation(Flat(), [new(0, 1)], default);
        var start = new PrescribedPathState(0, sign > 0 ? 7 : 3, sign * 6, (TrackTravelDirection)sign);
        var result = simulation.Step(start, 1, -6 * sign);
        Assert.AreEqual(PrescribedPathStepStatus.PathBoundary, result.Status);
        Assert.AreEqual(new PrescribedPathState(1, sign > 0 ? 10 : 0, 0, start.Direction), result.State);
        Assert.AreEqual(result, simulation.Step(start, 2, -6 * sign));
    }

    [TestMethod]
    public void AnalyticalHingeSweep()
    {
        var parent = new RigidPose3d(new(3, 1, -2), Quaterniond.FromAxisAngle(Vector3d.UnitY, -Bcl.PI / 2));
        var child = new RigidPose3d(new(1, 0, 0.2), parent.Orientation);
        var failed = new List<int>();
        var stringent = new NonlinearOptimizationOptions { GradientTolerance = 1e-10 };
        int work = 0;
        double maxAccepted = 0, maxTrial = 0;
        for (int i = 0; i < 384; i++)
        {
            double angle = 0.1 + i * 0.001;
            KinematicGuideTarget guide = new(new(3, 0, 0.2),
                parent.Position + new Vector3d(2 * Bcl.Cos(angle), 2 * Bcl.Sin(angle), 0));
            var fit = KinematicHingePlacement.Fit(parent, child, [guide], -1, 1, 0, 1e-8);
            var check = KinematicHingePlacement.Fit(parent, child, [guide], -1, 1, 0, 1e-8, stringent);
            Assert.AreEqual(ArticulatedPlacementStatus.Complete, check.Status);
            if (i == 170) { Console.WriteLine($"Default {fit}, tighter {check}"); }
            work += fit.Evaluations;
            maxTrial = Bcl.Max(maxTrial, fit.MaximumGuideResidualMetres!.Value);
            if (fit.Status != ArticulatedPlacementStatus.Complete) { failed.Add(i); continue; }
            var pose = fit.ChildWorldPose!.Value;
            var point = pose.TransformPoint(guide.ChildLocalPoint);
            double error = (point - guide.WorldPoint).Length;
            maxAccepted = Bcl.Max(maxAccepted, error);
            Assert.IsTrue(error <= 1e-8);
            Assert.AreEqual(angle, fit.AngleRadians!.Value, 1e-8);
            Assert.IsTrue(fit.AngleRadians is >= -1 and <= 1);
            TestMath.Near(parent.Position, pose.TransformPoint(child.Position), 1e-12);
            TestMath.Near(Vector3d.UnitZ, pose.TransformDirection(child.TransformDirection(Vector3d.UnitX)), 1e-12);
            Assert.AreEqual(2, (point - parent.Position).Length, 1e-12);
        }
        Console.WriteLine($"Work {work}, accepted max {maxAccepted:R}, trial max {maxTrial:R}");
        Assert.IsEmpty(failed, string.Join(",", failed));
    }

    private static readonly EngineeringRunHeader Header = new(1, "r", "m", "s", default);

    [TestMethod]
    public void MissingDatum() => Assert.ThrowsExactly<JsonException>(() =>
        EngineeringRecordJson.ReadHeader("""{"schemaVersion":1,"runId":"r","modelRevision":"m","solverConfigurationId":"s"}"""));

    [TestMethod]
    public void MissingStepFields() => Assert.ThrowsExactly<JsonException>(() =>
        EngineeringRecordJson.ReadStep("""{"snapshot":{"timeSeconds":0.01}}""", Header));

    [TestMethod]
    public void SkippedTicks() => Assert.ThrowsExactly<ArgumentException>(() =>
        new EngineeringSimulationClock<int>(new EngineeringClockCheckpoint<int>(0, 0.001, 0, 1000, 0, 0)));
}
