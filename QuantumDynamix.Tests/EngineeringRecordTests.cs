using System;
using System.Collections.Generic;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.IO;
using QuantumDynamix.Math;
using QuantumDynamix.Operations;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class EngineeringRecordTests
{
    [TestMethod]
    public void EngineeringJsonRoundTripRetainsBitsOrderedEventsAndValidZero()
    {
        const long revision = 9_007_199_254_740_993;
        var header = new EngineeringRunHeader(EngineeringRecordJson.SchemaVersion, "run", "model", "solver", new(100, 20, -3));
        var body = new EngineeringBodySample("car", new(double.Epsilon, System.Math.BitIncrement(10), -4),
            new(0.5, 0.5, 0.5, 0.5), new(1, 2, 3), new(-4, 5, 6));
        var missing = new EngineeringValue<Vector3d>(EngineeringValidity.Indeterminate, null, reason: "redundant");
        var wheel = new EngineeringWheelSample("wheel", "car", EngineeringValue<double>.FromValue(0), default);
        var contact = new EngineeringContactSample("contact", "wheel", "rail", default, default, missing);
        EngineeringBodySample[] bodies = [body];
        var snapshot = new EngineeringSnapshot(0.005, revision, EngineeringFidelity.LevelC, bodies, [wheel], [contact]);
        bodies[0] = default;
        EngineeringEvent[] events = [new(0.005, 0, EngineeringEventPhase.Observation, 0, "wheel", "contact-engaged"),
            new(0.005, 0, EngineeringEventPhase.Outcome, 0, "device", "acknowledged"),
            new(0.005, 1, EngineeringEventPhase.Observation, 0, "wheel", "settled")];
        var record = new AcceptedStepRecord(revision, 0, snapshot, events,
            [new("contact", EngineeringValue<Vector3d>.FromValue(new(0, 0, 0.2)), missing)]);
        string line = EngineeringRecordJson.WriteStep(record);
        StringAssert.Contains(line, "\"sequence\":\"9007199254740993\"");
        var roundTrippedHeader = EngineeringRecordJson.ReadHeader(EngineeringRecordJson.WriteHeader(header));
        var copy = EngineeringRecordJson.ReadStep(line, roundTrippedHeader);
        Assert.AreEqual(header, roundTrippedHeader);
        Assert.AreEqual(revision, copy.Sequence);
        Assert.AreEqual(revision, copy.Snapshot.TopologyRevision);
        Assert.AreEqual(body, copy.Snapshot.Bodies[0]);
        Assert.AreEqual(wheel, copy.Snapshot.Wheels[0]);
        Assert.AreEqual(contact, copy.Snapshot.Contacts[0]);
        CollectionAssert.AreEqual(events, new List<EngineeringEvent>(copy.Events));
        Assert.AreEqual(record.ContactLoads[0], copy.ContactLoads[0]);
        Assert.AreEqual(line, EngineeringRecordJson.WriteStep(copy));
    }

    [TestMethod]
    public void ResultantValidityIsIndependentOfIndividualReactionValidityAndOldLinesStillRead()
    {
        var indeterminate = new EngineeringValue<Vector3d>(EngineeringValidity.Indeterminate, null, reason: "redundant reactions");
        var batch = new AcceptedStepRecord(4, 0, new(0.001, 2, EngineeringFidelity.LevelC), null,
            [new("running-wheel", indeterminate, indeterminate)],
            [new("whole-train", new(2.5, 0, 0), EngineeringValue<Vector3d>.FromValue(new(0, 0, 16.79472)),
                EngineeringValue<Vector3d>.FromValue(new(0.27468, 0, 0)), EngineeringValue<Vector3d>.FromValue(new(0, 0, 16794.72)))]);
        var header = new EngineeringRunHeader(1, "run", "model", "solver", default);
        string line = EngineeringRecordJson.WriteStep(batch);
        AcceptedStepRecord copy = EngineeringRecordJson.ReadStep(line, header);
        Assert.AreEqual(EngineeringValidity.Indeterminate, copy.ContactLoads[0].WorldImpulseNewtonSeconds.Validity);
        Assert.AreEqual(batch.ContactResultants[0], copy.ContactResultants[0]);
        var oldLine = line[..line.IndexOf(",\"contactResultants\"", StringComparison.Ordinal)] + "}";
        Assert.IsEmpty(EngineeringRecordJson.ReadStep(oldLine, header).ContactResultants);
    }

    [TestMethod]
    public void ClockPacingPauseAndCheckpointReplayPreserveNominalAndEventBoundaries()
    {
        var offline = new EngineeringSimulationClock<double>(0, 0.005, 0, 8);
        Assert.AreEqual(EngineeringAdvanceStatus.ReachedTarget, offline.AdvanceTo(0.02, 20, Trial).Status);

        var paced = new EngineeringSimulationClock<double>(0, 0.005, 0, 8);
        Assert.AreEqual(EngineeringAdvanceStatus.PacingBoundary, paced.AdvancePacedThrough(0.003, 20, Trial).Status);
        Assert.IsNull(paced.Latest);
        paced.AdvancePacedThrough(0.009, 20, Trial);
        paced.Pause();
        Assert.AreEqual(EngineeringAdvanceStatus.Paused, paced.AdvancePacedThrough(0.017, 20, Trial).Status);
        var checkpoint = paced.Capture();
        Assert.AreEqual(0.005, checkpoint.AcceptedTimeSeconds);
        paced.Resume();
        paced.AdvancePacedThrough(0.013, 20, Trial);
        paced.AdvancePacedThrough(0.02, 20, Trial);
        Assert.AreEqual(offline.Capture(), paced.Capture());
        var restarted = new EngineeringSimulationClock<double>(checkpoint);
        restarted.AdvanceTo(0.02, 20, Trial);
        Assert.AreEqual(offline.Capture(), restarted.Capture());
        while (offline.TryRead(out var expected))
        {
            Assert.IsTrue(paced.TryRead(out var actual));
            Assert.AreEqual(EngineeringRecordJson.WriteStep(expected!), EngineeringRecordJson.WriteStep(actual!));
        }
        Assert.IsFalse(paced.TryRead(out _));
    }

    [TestMethod]
    public void RecordingBackpressureAndUnresolvedWorkRetainOnlyAcceptedState()
    {
        var clock = new EngineeringSimulationClock<double>(0, 0.005, 0, 1);
        var pausedForReader = clock.AdvanceTo(0.01, 20, Trial);
        Assert.AreEqual(EngineeringAdvanceStatus.RecordingBackpressure, pausedForReader.Status);
        Assert.AreEqual(0.005, pausedForReader.AcceptedTimeSeconds);
        Assert.IsTrue(clock.TryRead(out var first));
        var before = clock.Capture();
        var unresolved = clock.AdvanceTo(0.01, 20, (_, _) => new(99, null, 1, "unresolved crossing"));
        Assert.AreEqual(EngineeringAdvanceStatus.Unresolved, unresolved.Status);
        Assert.AreEqual(before, clock.Capture());
        Assert.AreSame(first, clock.Latest);
        var stopped = clock.AdvanceTo(0.01, 1, Trial);
        Assert.AreEqual(EngineeringAdvanceStatus.WorkLimit, stopped.Status);
        Assert.AreEqual(0.007, clock.Capture().AcceptedTimeSeconds);
        Assert.AreEqual(EngineeringAdvanceStatus.Cancelled, clock.AdvanceTo(0.01, 20, Trial, new(true)).Status);
    }

    [TestMethod]
    public void ClockAdvancesRealLevelAForceLimitedMotionIndependentlyOfPacing()
    {
        var track = new HeartlineTrack(SplineCurve3d.Clamped([default, new(70, 0, 0)], 1), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 70));
        var simulator = new PrescribedPathSimulation(track, [new(-3, 1_500), new(3, 1_500)], new(0, 0, -9.81));
        var initial = new PrescribedPathState(0, 12, 0, TrackTravelDirection.Forward);
        var offline = new EngineeringSimulationClock<PrescribedPathState>(0, 0.005, initial);
        Assert.AreEqual(EngineeringAdvanceStatus.ReachedTarget, offline.AdvanceTo(2, 1_000, Advance).Status);
        Assert.AreEqual(18, offline.Capture().State.StationMetres, 1e-10);
        Assert.AreEqual(6, offline.Capture().State.VelocityMetresPerSecond, 1e-10);
        Assert.AreEqual(EngineeringAdvanceStatus.ReachedTarget, offline.AdvanceTo(3.5, 1_000, Advance).Status);
        Assert.AreEqual(22.5, offline.Capture().State.StationMetres, 1e-10);
        Assert.AreEqual(0, offline.Capture().State.VelocityMetresPerSecond, 1e-10);

        var paced = new EngineeringSimulationClock<PrescribedPathState>(0, 0.005, initial);
        for (int frame = 1; frame <= 52; frame++) { paced.AdvancePacedThrough(frame / 15.0, 1_000, Advance); }
        paced.AdvanceTo(3.5, 1_000, Advance);
        Assert.AreEqual(offline.Capture(), paced.Capture());

        EngineeringStepAttempt<PrescribedPathState> Advance(EngineeringStepContext<PrescribedPathState> trial, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            double start = trial.StartTimeSeconds;
            double end = start < 2 ? System.Math.Min(trial.EndLimitSeconds, 2) : trial.EndLimitSeconds;
            double force = start < 2 ? TrackDeviceForceLaws.ForceLimitedPropulsion(12_000, 0, 9_000)
                : trial.State.VelocityMetresPerSecond > 0 ? -12_000 : 0;
            var accepted = simulator.Step(trial.State, end - start, force).State;
            // Use the supplied absolute boundary when it was reached to avoid a re-rounded clock.
            if (accepted.TimeSeconds > end) { accepted = accepted with { TimeSeconds = end }; }
            return new(accepted, new(trial.Sequence, start, new(accepted.TimeSeconds, 1, EngineeringFidelity.LevelA)), 1);
        }
    }

    private static EngineeringStepAttempt<double> Trial(EngineeringStepContext<double> step, CancellationToken cancellation)
    {
        cancellation.ThrowIfCancellationRequested();
        double end = step.StartTimeSeconds < 0.007 && 0.007 < step.EndLimitSeconds ? 0.007 : step.EndLimitSeconds;
        // Constant acceleration from rest, with the event localized by its independent authored time.
        double speed = step.State + 3 * (end - step.StartTimeSeconds);
        var snapshot = new EngineeringSnapshot(end, 1, EngineeringFidelity.LevelA,
            [new("car", new(1.5 * end * end, 0, 0), Quaterniond.Identity, new(speed, 0, 0), default)]);
        return new(speed, new(step.Sequence, step.StartTimeSeconds, snapshot,
            end == 0.007 ? [new(end, 0, EngineeringEventPhase.Observation, 0, "sensor", "crossed")] : []), 1);
    }
}
