using System;
using System.Collections.Generic;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Engineering;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Operations;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;

namespace QuantumDynamix.Tests;

[TestClass]
public class EngineeringSessionTests
{
    private static T Get<T>(EngineeringResult<T> result) where T : class =>
        result.Value ?? throw new AssertFailedException(result.Failure!.ToString());
    private static readonly GeometrySettings Settings = new(new(), 1e-8, RailTestFixtures.Settings, false);
    private static TrackDesign Line() => TrackDesign.Straight("line", 100, new([TrackDesign.FixedRail("rail", default, 100, RailTestFixtures.Section())]));
    private static Consist Train() => Consist.SingleCar("train", 100, 2, new SeatDesign("seat", new(new(0, 1, 0), Quaterniond.Identity)));
    private static RunProfile Profile => new("test", 1, EngineeringFidelity.LevelA, new(0, 0, -10), new(0), 0.125, 0, 1000);
    private static EngineeringModel Make(int capacity = 0, TrackDesign? design = null, ServicePlan? service = null)
    {
        var track = Get(new TrackEditor().Build(design ?? Line(), Settings));
        return Get(EngineeringModel.Prepare(RoutePlan.Forward(track, true), Train(),
            service ?? ServicePlan.Exclusive() with { Reverse = ReverseRule.AllowOnEnabledEdges }, Profile with { RecordingCapacity = capacity }));
    }
    private static RunPlan Run(double speed = 2) => new("run", MotionPlan.OnPath(new(6), speed), []);
    [TestMethod]
    public void RevisionsArePinnedAndStaleOrCancelledBuildsDoNotPublish()
    {
        var edit = new TrackEditor();
        var line = Line();
        var first = Get(edit.Build(line, Settings));
        Assert.AreEqual(Problem.StaleRevision, edit.Apply(0, 2, line, Settings).Failure!.Code);
        Assert.AreEqual(Problem.Cancelled, edit.Apply(1, 2, line, Settings, new(true)).Failure!.Code);
        Assert.AreSame(first, edit.Current);
        var second = Get(edit.Apply(1, 3, line with { Markers = [new("marker", new(5), EvaluationSide.Right)] }, Settings));
        Assert.AreSame(first.Rails, second.Rails);
        Assert.AreEqual(0, first.Markers.Count);
        var banked = Get(edit.Apply(3, 4, line with { BankRadians = ScalarFunctions.Constant(0, 100, 0.25) }, Settings));
        Assert.AreNotSame(second.Rails, banked.Rails);
        Assert.AreEqual(System.Math.Sin(0.25), Get(banked.At(new(5))).Track.BankedFrame.Left.Z, 1e-12);
    }
    [TestMethod]
    public void ReservationTrialsForkAndKeepTheFullReplayBudget()
    {
        var track = Get(new TrackEditor().Build(Line(), Settings));
        var builder = new RideBuilder(RoutePlan.Forward(track), Train(), Profile with { MaximumEvents = 4 });
        var command = new RideBlockReservationEvent(0.25, 3, "train", "main");
        var model = Get(builder.Schedule(command).Build(new(1, 1)));
        var session = Get(model.Start(Run()));
        session.AdvanceTo(new(0.125), 100);
        var checkpoint = session.Capture();
        var before = session.Latest;
        Assert.AreEqual(EngineeringAdvanceStatus.WorkLimit, session.AdvanceTo(new(0.25), 4).Clock.Status);
        Assert.AreSame(before, session.Latest);
        foreach (var branch in new[] { session, Get(model.Restore(checkpoint, "fork")) })
        {
            var report = branch.AdvanceTo(new(0.25), 100);
            Assert.AreEqual(4L, report.Work.EventEvaluations);
            var accepted = branch.Latest;
            Assert.AreEqual("train", accepted.Blocks[0].ReservedTrainId);
            Assert.AreEqual(2, accepted.Operations.Count);
            Assert.IsInstanceOfType<RideLocalizationEvent>(accepted.Operations[0].Event);
            Assert.AreEqual(command, accepted.Operations[1].Event);
            Assert.AreEqual(EngineeringAdvanceStatus.WorkLimit, branch.AdvanceTo(new(0.375), 100).Clock.Status);
            Assert.AreSame(accepted, branch.Latest);
            Assert.IsNull(before.Blocks[0].ReservedTrainId);
        }
    }

    [TestMethod]
    public void ClockRetainsPrefixAndRestoresDeterministically()
    {
        var m = Make(1);
        var s = Get(m.Start(Run(-2)));
        var first = s.Latest;
        Assert.AreEqual(EngineeringAdvanceStatus.Cancelled, s.AdvanceTo(new(1), 100, new(true)).Clock.Status);
        Assert.AreEqual(EngineeringAdvanceStatus.WorkLimit, s.AdvanceTo(new(1), 1).Clock.Status);
        Assert.AreSame(first, s.Latest);
        Assert.AreEqual(EngineeringAdvanceStatus.RecordingBackpressure, s.AdvanceTo(new(1), 100).Clock.Status);
        Assert.IsTrue(s.TryRead(out var frame));
        Assert.AreSame(frame, s.Latest);
        s.Pause();
        var checkpoint = s.Capture();
        var replay = Get(m.Restore(checkpoint, "fork"));
        Assert.AreEqual(Problem.StaleRevision, Make().Restore(checkpoint, "bad").Failure!.Code);
        Assert.AreEqual(EngineeringAdvanceStatus.Paused, replay.AdvanceTo(new(1), 100).Clock.Status);
        s.Resume();
        replay.Resume();
        s.AdvanceTo(new(0.25), 100);
        replay.AdvancePacedThrough(new(0.25), 100);
        Assert.AreEqual(5.5, s.Latest.Position.Metres);
        Assert.AreEqual(s.Latest.Position, replay.Latest.Position);
        Assert.AreEqual(0.5, replay.Latest.TravelledMetres);
        Assert.AreEqual(first.Position, Get(s.Restart("fresh")).Latest.Position);
    }
    [TestMethod]
    public void ConstantRadiusSpecificForceIncludesRigidOffset()
    {
        var curve = Line() with { Heartline = SplineFoundationTests.QuarterCircle(10) };
        var s = Get(Make(design: curve).Start(Run(10)));
        var car = Get(s.Latest.Chassis("car"));
        var seat = Get(s.Latest.Seat("car", "seat"));
        Assert.AreEqual(10, car.LocalSpecificForceMetresPerSecondSquared.Value!.Value.Y, 1e-8);
        Assert.AreEqual(9, seat.LocalSpecificForceMetresPerSecondSquared.Value!.Value.Y, 1e-8);
        Assert.AreEqual(10, seat.LocalSpecificForceMetresPerSecondSquared.Value!.Value.Z, 1e-8);
    }
    [TestMethod]
    public void RefusesMissingPlacementAndConflicts()
    {
        var track = Get(new TrackEditor().Build(Line(), Settings));
        var model = Get(EngineeringModel.Prepare(RoutePlan.Forward(track), Train(), ServicePlan.Exclusive(),
            Profile with { Fidelity = EngineeringFidelity.LevelB }, PlacementPlan.SingleChord(1, 1e-9)));
        Assert.IsNotNull(model.Start(Run()).Failure);
        var service = ServicePlan.Exclusive(ServicePlan.Drive("a", TrackDeviceKind.Launch, new(5), new(10), 1, 500),
            ServicePlan.Drive("b", TrackDeviceKind.Launch, new(5), new(10), 1, 500));
        Assert.AreEqual(Problem.Conflict, Make(service: service).Start(RunPlan.Enabled("x", Run().Motion, service)).Failure!.Code);
    }
    [TestMethod]
    public void TimedMotionAndStop()
    {
        var timeline = new ScalarTimeline(ProfileDomain.Time, [ScalarFunctions.Constant(0, 2, 0)]);
        var region = new Region(ProfileDomain.Time, 0, 2, new Dictionary<string, ScalarTimeline> { { "a", timeline } });
        var trajectory = new LongitudinalAccelerationProfile([new(region, "a")], 0, [0, 0, 0, 0]).IntegrateTime(new(6, 2), new(1e-9, 1e-9, 32, 100000));
        var m = Make();
        var s = Get(m.Start(new("timed", MotionPlan.Timed(trajectory, TrackTravelDirection.Forward), [])));
        var report = s.AdvanceTo(new(1), 1000);
        Assert.AreEqual(8, s.Latest.Position.Metres, 1e-9, report.ToString());
        var stop = Get(m.Start(new("stop", MotionPlan.OnPath(new(6), 2, TrackTravelDirection.Forward, -200), [])));
        stop.AdvanceTo(new(1), 1000);
        Assert.AreEqual(0, stop.Latest.SignedSpeedMetresPerSecond);
        Assert.AreEqual(7, stop.Latest.Position.Metres);
    }
}

