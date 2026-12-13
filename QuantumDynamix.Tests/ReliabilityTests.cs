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

    [TestMethod]
    public void AdjacentStationsRetainDistinctRoots()
    {
        var simulation = new PrescribedPathSimulation(Flat(), [new(0, 1)], default);
        var start = new PrescribedPathState(0, 7, 6, TrackTravelDirection.Forward);
        var early = simulation.Step(start with { StationMetres = Bcl.BitIncrement(7) }, 2, -6);
        Assert.AreEqual(PrescribedPathStepStatus.PathBoundary, early.Status);
        double speed = Bcl.Sqrt(12 * (Bcl.BitIncrement(7) - 7));
        Assert.AreEqual(speed, early.State.VelocityMetresPerSecond, 2e-15);
        Assert.IsTrue(early.State.TimeSeconds < 1);
        var late = simulation.Step(start with { StationMetres = Bcl.BitDecrement(7) }, 2, -6);
        Assert.AreEqual(PrescribedPathStepStatus.Stopped, late.Status);
        Assert.AreEqual(1, late.State.TimeSeconds);
        Assert.AreEqual(0, late.State.VelocityMetresPerSecond);
        var atEnd = start with { StationMetres = 10 };
        Assert.AreEqual(atEnd, simulation.Step(atEnd, 2, -6).State);
        Assert.ThrowsExactly<ArithmeticException>(() =>
            simulation.Step(start with { TimeSeconds = 1e16 }, 4, -6));
    }

    [TestMethod]
    public void SpatialAndTimedTiesPreserveRestAndPrecedence()
    {
        var start = new PrescribedPathState(0, 7, 6, TrackTravelDirection.Forward);
        PrescribedPathStep Timed(double time)
        {
            var timeline = new ScalarTimeline(ProfileDomain.Time,
                [new CustomFunction(0, time, (_, _) => new(0)), new CustomFunction(time, 2, (_, _) => new(0))]);
            var device = new TrackDeviceDefinition("timed", TrackDeviceKind.Launch, 0, 10, TrackDeviceDirections.Forward,
                timeline, TrackDeviceRequest.DeviceAcceleration, 5);
            return new PrescribedPathSimulation(Flat(), [new(0, 1)], default, new([device])).Step(start, 2, -6);
        }
        var tie = Timed(1);
        Assert.AreEqual(PrescribedPathStepStatus.PathBoundary, tie.Status);
        Assert.AreEqual(new PrescribedPathState(1, 10, 0, start.Direction), tie.State);
        var first = Timed(Bcl.BitDecrement(1));
        Assert.AreEqual(PrescribedPathStepStatus.DeviceTransition, first.Status);
        Assert.AreEqual(Bcl.BitDecrement(1), first.State.TimeSeconds);
        Assert.IsTrue(first.State.VelocityMetresPerSecond > 0);

        var profile = new ScalarTimeline(ProfileDomain.Distance, [new CustomFunction(9, 10, (_, _) => new(0))]);
        var entry = new TrackDeviceDefinition("drive", TrackDeviceKind.Launch, 9, 10, TrackDeviceDirections.Forward,
            profile, TrackDeviceRequest.DeviceAcceleration, 5);
        var result = new PrescribedPathSimulation(Flat(), [new(0, 1)], default, new([entry]))
            .Step(start with { StationMetres = 6 }, 2, -6);
        Assert.AreEqual(PrescribedPathStepStatus.DeviceTransition, result.Status);
        Assert.AreEqual(new PrescribedPathState(1, 9, 0, start.Direction), result.State);
    }

    [TestMethod]
    public void HingeRespectsExplicitControlsAndSelectedTurn()
    {
        var guide = new KinematicGuideTarget(Vector3d.UnitY, new(0, Bcl.Cos(0.27), Bcl.Sin(0.27)));
        var fit = KinematicHingePlacement.Fit(RigidPose3d.Identity, RigidPose3d.Identity, [guide], 6, 7, 6.2, 1e-8);
        Assert.AreEqual(2 * Bcl.PI + 0.27, fit.AngleRadians!.Value, 1e-8);
        var limited = KinematicHingePlacement.Fit(RigidPose3d.Identity, RigidPose3d.Identity, [guide], 6, 7, 6.2, 1e-8,
            new() { MaximumEvaluations = 1 });
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved, limited.Status);
        Assert.IsNull(limited.ChildWorldPose);
        var offAxis = guide with { WorldPoint = guide.WorldPoint + Vector3d.UnitX };
        var refused = KinematicHingePlacement.Fit(RigidPose3d.Identity, RigidPose3d.Identity, [offAxis], 6, 7, 6.2, 1e-8);
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved, refused.Status);
        Assert.IsNull(refused.ChildWorldPose);
    }

    [TestMethod]
    public void SchemaOneRequiresEachChannelEvenAtZero()
    {
        string header = EngineeringRecordJson.WriteHeader(Header);
        Assert.AreEqual(Header, EngineeringRecordJson.ReadHeader(header));
        var snapshot = new EngineeringSnapshot(1, 0, EngineeringFidelity.LevelA,
            [new("car", default, Quaterniond.Identity, default, default)],
            [new("wheel", "car", EngineeringValue<double>.FromValue(0), default)],
            [new("contact", "wheel", "rail", default, default, default)],
            [new("drive", default, default, EngineeringValue<bool>.FromValue(false), default)],
            [new("point", default)], [new("point", "model", default, default)]);
        var record = new AcceptedStepRecord(0, 0, snapshot,
            [new(1, 0, EngineeringEventPhase.Observation, 0, "sensor", "stop")],
            [new("contact", default, default)], [new("group", default, default, default, default)]);
        string line = EngineeringRecordJson.WriteStep(record);
        Assert.AreEqual(line, EngineeringRecordJson.WriteStep(EngineeringRecordJson.ReadStep(line, Header)));
        Check(JsonNode.Parse(header)!.AsObject(), true);
        Check(JsonNode.Parse(line)!.AsObject(), false);

        static void Check(JsonObject node, bool isHeader)
        {
            foreach (var (key, value) in new List<KeyValuePair<string, JsonNode?>>(node))
            {
                if (key is not ("reason" or "evidence" or "before" or "after" or "contactResultants"))
                {
                    node.Remove(key);
                    string bad = node.Root.ToJsonString();
                    Assert.ThrowsExactly<JsonException>(() =>
                    {
                        if (isHeader) { EngineeringRecordJson.ReadHeader(bad); }
                        else { EngineeringRecordJson.ReadStep(bad, Header); }
                    }, key);
                    node.Add(key, value);
                }
                if (value is JsonObject child) { Check(child, isHeader); }
                if (value is JsonArray array && array[0] is JsonObject item) { Check(item, isHeader); }
            }
        }
    }

    [TestMethod]
    public void InvalidTypesDuplicatesAndContradictionsFail()
    {
        string header = EngineeringRecordJson.WriteHeader(Header);
        Assert.ThrowsExactly<NotSupportedException>(() => EngineeringRecordJson.ReadHeader(header.Replace("Version\":1", "Version\":2")));
        Assert.ThrowsExactly<JsonException>(() => EngineeringRecordJson.ReadHeader(header.Replace("[0,0,0]", "[0,0]")));
        string line = EngineeringRecordJson.WriteStep(new(0, 0, new(1, 0, EngineeringFidelity.LevelA,
            wheels: [new("wheel", "car", EngineeringValue<double>.FromValue(0), default)])));
        void Reject(string bad) => Assert.ThrowsExactly<JsonException>(() => EngineeringRecordJson.ReadStep(bad, Header));
        Reject(line[..^1]);
        Reject(line.Replace("\"sequence\":\"0\"", "\"sequence\":0"));
        Reject(line.Replace("\"bodies\":[]", "\"bodies\":null"));
        Reject(line.Replace("\"contactResultants\":[]", "\"contactResultants\":null"));
        Reject(line.Replace("\"fidelity\":0", "\"fidelity\":1,\"fidelity\":0"));
        Assert.ThrowsExactly<ArgumentException>(() => EngineeringRecordJson.ReadStep(line.Replace("\"value\":0", "\"value\":null"), Header));
        Assert.ThrowsExactly<ArgumentException>(() => EngineeringRecordJson.ReadStep(line.Replace("\"timeSeconds\":1", "\"timeSeconds\":0"), Header));
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => EngineeringRecordJson.ReadStep(line.Replace("\"fidelity\":0", "\"fidelity\":9"), Header));
    }

    [TestMethod]
    public void CheckpointBracketsUseTheSameRoundedBoundariesAsAdvancement()
    {
        const double epoch = 0.1, step = 0.001;
        double previous = Bcl.FusedMultiplyAdd(15, step, epoch);
        double next = Bcl.FusedMultiplyAdd(16, step, epoch);
        var valid = new EngineeringClockCheckpoint<int>(epoch, step, previous, 16, 15, 0);
        Assert.AreEqual(valid, new EngineeringSimulationClock<int>(valid).Capture());
        var inside = valid with { AcceptedTimeSeconds = Bcl.BitDecrement(next) };
        Assert.AreEqual(inside, new EngineeringSimulationClock<int>(inside).Capture());
        foreach (var bad in new[] { valid with { AcceptedTimeSeconds = Bcl.BitDecrement(previous) },
            valid with { AcceptedTimeSeconds = next }, valid with { EpochSeconds = 0.11 },
            valid with { NextNominalTick = 0 }, valid with { NextNominalTick = 17 } })
        { Assert.ThrowsExactly<ArgumentException>(() => new EngineeringSimulationClock<int>(bad)); }
    }

    [TestMethod]
    public void ShortenedStepRestartPreservesEventOrderAndAtomicity()
    {
        static EngineeringStepAttempt<int> Trial(EngineeringStepContext<int> c, CancellationToken _)
        {
            double t = c.Sequence == 0 ? 0.0005 : c.EndLimitSeconds;
            return new(c.State + 1, new(c.Sequence, c.StartTimeSeconds, new(t, 0, EngineeringFidelity.LevelA),
                [new(t, 0, EngineeringEventPhase.Observation, 0, "s", "stop"),
                 new(t, 0, EngineeringEventPhase.Outcome, 0, "s", "held")]), 1);
        }
        var full = new EngineeringSimulationClock<int>(0, 0.001, 0, 8);
        full.AdvanceTo(0.004, 8, Trial);
        Assert.IsTrue(full.TryRead(out _));
        var split = new EngineeringSimulationClock<int>(0, 0.001, 0);
        Assert.AreEqual(EngineeringAdvanceStatus.WorkLimit, split.AdvanceTo(0.004, 1, Trial).Status);
        var saved = split.Capture();
        var restored = new EngineeringSimulationClock<int>(saved, 8);
        restored.Pause();
        Assert.AreEqual(EngineeringAdvanceStatus.Paused, restored.AdvanceTo(0.004, 8, Trial).Status);
        restored.Resume();
        using var cancel = new CancellationTokenSource();
        Assert.AreEqual(EngineeringAdvanceStatus.Cancelled, restored.AdvanceTo(0.004, 8,
            (c, token) => { cancel.Cancel(); return Trial(c, token); }, cancel.Token).Status);
        Assert.ThrowsExactly<InvalidOperationException>(() => restored.AdvanceTo(0.004, 8,
            (c, token) => Trial(c with { Sequence = 99 }, token)));
        Assert.AreEqual(saved, restored.Capture());
        Assert.IsNull(restored.Latest);
        Assert.IsFalse(restored.TryRead(out _));
        Assert.AreEqual(EngineeringAdvanceStatus.ReachedTarget, restored.AdvanceTo(0.004, 8, Trial).Status);
        Assert.AreEqual(full.Capture(), restored.Capture());
        while (full.TryRead(out var expected))
        {
            Assert.IsTrue(restored.TryRead(out var actual));
            Assert.AreEqual(EngineeringRecordJson.WriteStep(expected!), EngineeringRecordJson.WriteStep(actual!));
        }
        Assert.IsFalse(restored.TryRead(out _));
    }

    [TestMethod]
    public void CollapsedSuccessorCannotPublishAnUnrestorableCheckpoint()
    {
        const double epoch = 9007199254740992;
        var clock = new EngineeringSimulationClock<int>(epoch, 1.25, 0, 1);
        var saved = clock.Capture();
        var result = clock.AdvanceTo(epoch + 2, 1, (c, _) =>
            new(1, new(0, epoch, new(c.EndLimitSeconds, 0, EngineeringFidelity.LevelA)), 1));
        Assert.AreEqual(EngineeringAdvanceStatus.Unresolved, result.Status);
        Assert.AreEqual(saved, clock.Capture());
        Assert.IsNull(clock.Latest);
        Assert.IsFalse(clock.TryRead(out _));
    }
}
