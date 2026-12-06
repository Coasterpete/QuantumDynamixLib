using System;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.FVD;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class TrackDeviceTests
{
    [TestMethod]
    [DataRow(TrackDeviceRequest.CoordinateAcceleration, 350.0)]
    [DataRow(TrackDeviceRequest.SpecificForce, 50.0)]
    [DataRow(TrackDeviceRequest.DeviceAcceleration, 100.0)]
    public void ConvertsEachRequestToForceBeforeApplyingMechanismLimits(TrackDeviceRequest mode, double requested)
    {
        var set = new TrackDeviceSet([Device("drive", TrackDeviceKind.Custom, Constant(1), mode, 80)]);
        TrackDeviceResult sample = set.Evaluate(Input(gravity: -300, other: 50));
        double applied = System.Math.Min(requested, 80);
        Assert.AreEqual(requested, sample.Devices[0].RequestedDeviceForceNewtons, 1e-12);
        Assert.AreEqual(applied, sample.AppliedDeviceForceNewtons, 1e-12);
        Assert.AreEqual((-300 + 50 + applied) / 100, sample.AchievedAccelerationMetresPerSecondSquared, 1e-12);
        Assert.AreEqual((50 + applied) / 100, sample.AchievedSpecificForceMetresPerSecondSquared, 1e-12);
    }

    [TestMethod]
    public void ReverseMotionUsesSignedChainRuleAndSidedEngagement()
    {
        var profile = new ScalarTimeline(ProfileDomain.Distance,
            [new CustomFunction(2, 7, (s, _) => new(s * s, 2 * s, 2))]);
        var set = new TrackDeviceSet([Device("generic", TrackDeviceKind.Custom, profile, maximum: 10_000)]);
        var state = Input(station: 4, velocity: -3) with { Direction = TrackTravelDirection.Reverse };
        Assert.AreEqual(-24, set.Evaluate(state).Devices[0].RequestedOnsetMetresPerSecondCubed!.Value, 1e-12);
        Assert.AreEqual(TrackDeviceStatus.OutsideInterval, set.Evaluate(state with { StationMetres = 7 }).Devices[0].Status);
        Assert.AreEqual(4900, set.Evaluate(state with { StationMetres = 7, StationSide = EvaluationSide.Left }).AppliedDeviceForceNewtons, 1e-12);
        Assert.IsNull(set.Evaluate(state with { StationMetres = 2 }).Devices[0].RequestedOnsetMetresPerSecondCubed);
    }

    [TestMethod]
    public void TimeProfileUsesLocalOriginAndPhysicalModesSeparateHoldFromMovingBraking()
    {
        var timed = new ScalarTimeline(ProfileDomain.Time,
            [new CustomFunction(0, 2, (t, _) => new(-2 * t, -2))]);
        var profile = new TrackDeviceDefinition("timed", TrackDeviceKind.MagneticBrake, 2, 7,
            TrackDeviceDirections.Both, timed, TrackDeviceRequest.DeviceAcceleration, 150, timeOriginSeconds: 10);
        var set = new TrackDeviceSet([profile]);
        TrackDeviceResult moving = set.Evaluate(Input() with { TimeSeconds = 11 });
        Assert.AreEqual(-150, moving.AppliedDeviceForceNewtons, 1e-12);
        Assert.AreEqual(-2, moving.Devices[0].RequestedOnsetMetresPerSecondCubed!.Value, 1e-12);
        Assert.AreEqual(0, set.Evaluate(Input(velocity: 0) with { TimeSeconds = 11 }).AppliedDeviceForceNewtons, 1e-12);
        Assert.AreEqual(TrackDeviceStatus.OutsideTimeProfile, set.Evaluate(Input()).Devices[0].Status);

        var brake = new TrackDeviceSet([Device("hold", TrackDeviceKind.HoldingBrake, Constant(-10), maximum: 150)]);
        Assert.AreEqual(0, brake.Evaluate(Input(velocity: 0, gravity: 100)).AchievedAccelerationMetresPerSecondSquared, 1e-12);
        Assert.AreEqual(-0.5, brake.Evaluate(Input(velocity: 0, gravity: -200)).AchievedAccelerationMetresPerSecondSquared, 1e-12);
    }

    [TestMethod]
    public void RejectingTimeProfileUsesOutwardInactivityAndInwardAuthoredLimitsAtClockEvents()
    {
        const double origin = 100;
        const double start = 0.1;
        const double end = 0.2;
        var time = new ScalarTimeline(ProfileDomain.Time, [new CustomFunction(start, end, (t, _) => new(t, 1))]);
        var set = new TrackDeviceSet([new("timed", TrackDeviceKind.Custom, 2, 7, TrackDeviceDirections.Both,
            time, TrackDeviceRequest.DeviceAcceleration, 1000, origin)]);
        TrackDeviceInput At(double timeSeconds, EvaluationSide side) => Input() with
        { TimeSeconds = timeSeconds, TimeSide = side };

        Assert.AreEqual(TrackDeviceStatus.OutsideTimeProfile, set.Evaluate(At(origin + start, EvaluationSide.Left)).Devices[0].Status);
        Assert.AreEqual(start, set.Evaluate(At(origin + start, EvaluationSide.Right)).Devices[0].RequestedAccelerationMetresPerSecondSquared);
        Assert.AreEqual(end, set.Evaluate(At(origin + end, EvaluationSide.Left)).Devices[0].RequestedAccelerationMetresPerSecondSquared);
        Assert.AreEqual(end, set.Evaluate(At(origin + end, EvaluationSide.Automatic)).Devices[0].RequestedAccelerationMetresPerSecondSquared);
        Assert.AreEqual(TrackDeviceStatus.OutsideTimeProfile, set.Evaluate(At(origin + end, EvaluationSide.Right)).Devices[0].Status);
    }

    [TestMethod]
    public void EngagementControlAndOverlapPolicyAreExplicitAndBufferEvaluationAgrees()
    {
        TrackDeviceDefinition[] devices =
        [Device("a", TrackDeviceKind.ChainLift, Constant(1), maximum: 60),
         Device("b", TrackDeviceKind.TireDrive, Constant(1), maximum: 80)];
        var exclusive = new TrackDeviceSet(devices);
        TrackDeviceResult conflict = exclusive.Evaluate(Input());
        Assert.IsTrue(conflict.HasOverlapConflict);
        Assert.AreEqual(TrackDeviceStatus.OverlapConflict, conflict.Devices[0].Status);
        Assert.AreEqual(0, conflict.AppliedDeviceForceNewtons, 1e-12);
        TrackDeviceResult controlled = exclusive.Evaluate(Input(), id => new(id != "a", true));
        Assert.AreEqual(TrackDeviceStatus.Unavailable, controlled.Devices[0].Status);
        Assert.AreEqual(80, controlled.AppliedDeviceForceNewtons, 1e-12);

        var sum = new TrackDeviceSet(devices, TrackDeviceOverlap.SumContributions);
        TrackDeviceForce aggregate = sum.Evaluate(Input(), Span<TrackDeviceSample>.Empty);
        Assert.AreEqual(140, aggregate.AppliedDeviceForceNewtons, 1e-12);
        Assert.AreEqual(sum.Evaluate(Input()).AchievedAccelerationMetresPerSecondSquared,
            aggregate.AchievedAccelerationMetresPerSecondSquared, 1e-12);
    }

    [TestMethod]
    public void ExistingTrajectoryAcceptsExplicitPrescribedBindingAndRetainsItsOriginalRequest()
    {
        var constant = new ScalarTimeline(ProfileDomain.Distance, [new FunctionSegment(2, 7, new EasingFunction(), 0, 2)]);
        TrackDeviceDefinition device = Device("generic", TrackDeviceKind.Custom, constant, TrackDeviceRequest.CoordinateAcceleration, 50);
        LongitudinalAccelerationBinding binding = device.BindPrescribedCoordinateAcceleration("longitudinal");
        var profile = new LongitudinalAccelerationProfile([binding], 0, [0, 0, 0, 0]);
        Assert.AreEqual(2, profile.Evaluate(4).Value, 1e-12);
        var trajectory = profile.IntegrateDistance(3, new(1e-8, 1e-8, 16, 20_000));
        LongitudinalMotionSample motion = trajectory.Sample(5);
        double speed = System.Math.Sqrt(21);
        Assert.AreEqual(speed, motion.HeartlineVelocityMetresPerSecond, 1e-8);
        Assert.AreEqual((speed - 3) / 2, motion.ElapsedSeconds, 1e-8);
        Assert.AreEqual(0.5, new TrackDeviceSet([device]).Evaluate(Input()).AchievedAccelerationMetresPerSecondSquared, 1e-12);
    }

    [TestMethod]
    public void TimeAuthoredBindingFeedsPrescribedTrajectoryAndForwardForceEvaluation()
    {
        var timeline = new ScalarTimeline(ProfileDomain.Time,
            [new CustomFunction(1, 3, (time, _) => new(2 * (time - 1), 2))]);
        var device = new TrackDeviceDefinition("launch", TrackDeviceKind.Launch, 2, 20,
            TrackDeviceDirections.Forward, timeline, TrackDeviceRequest.CoordinateAcceleration, 150, timeOriginSeconds: 20);
        var profile = new LongitudinalAccelerationProfile([device.BindPrescribedCoordinateAcceleration("longitudinal")], 0, [0, 0, 0, 0]);
        LongitudinalMotionSample motion = profile.IntegrateTime(new(5, 3), new(1e-9, 1e-9, 16, 20_000)).Sample(3);
        Assert.AreEqual(7, motion.HeartlineVelocityMetresPerSecond, 1e-9);
        Assert.AreEqual(41.0 / 3, motion.HeartlineStationMetres, 1e-9);

        var curve = SplineCurve3d.Clamped(new[] { Vector3d.Zero, new Vector3d(20, 0, 0) }, 1);
        var track = new HeartlineTrack(curve, Vector3d.UnitZ, TrackOffsetProfile.Constant(Vector3d.Zero, 20));
        HeartlineForceSample forces = HeartlineForceEvaluator.Evaluate(track, motion, new(0, 0, -9.81), EvaluationSide.Automatic);
        Assert.AreEqual(0, (forces.TrackSpecificForce - new Vector3d(4, 0, 9.81)).Length, 1e-9);
        TrackDeviceResult achieved = new TrackDeviceSet([device]).Evaluate(Input() with
        { TimeSeconds = 23, StationMetres = motion.HeartlineStationMetres });
        Assert.AreEqual(4, achieved.Devices[0].RequestedAccelerationMetresPerSecondSquared);
        Assert.AreEqual(1.5, achieved.AchievedAccelerationMetresPerSecondSquared, 1e-12);
    }

    [TestMethod]
    public void PrescribedBindingRejectsForceSemanticsAndInexactIntervals()
    {
        var forceDevice = Device("specific", TrackDeviceKind.Custom, Constant(1), TrackDeviceRequest.SpecificForce);
        var wider = new ScalarTimeline(ProfileDomain.Distance, [new CustomFunction(0, 10, (_, _) => new(1))]);
        var widerDevice = Device("wider", TrackDeviceKind.Custom, wider, TrackDeviceRequest.CoordinateAcceleration);
        var held = new ScalarTimeline(ProfileDomain.Distance, [new CustomFunction(2, 7, (_, _) => new(1))], BoundaryPolicy.Hold);
        var heldDevice = Device("held", TrackDeviceKind.Custom, held, TrackDeviceRequest.CoordinateAcceleration);
        Assert.ThrowsExactly<InvalidOperationException>(() => forceDevice.BindPrescribedCoordinateAcceleration("a"));
        Assert.ThrowsExactly<InvalidOperationException>(() => widerDevice.BindPrescribedCoordinateAcceleration("a"));
        Assert.ThrowsExactly<InvalidOperationException>(() => heldDevice.BindPrescribedCoordinateAcceleration("a"));
    }

    private static TrackDeviceDefinition Device(string id, TrackDeviceKind kind, ScalarTimeline profile,
        TrackDeviceRequest request = TrackDeviceRequest.DeviceAcceleration, double maximum = 1000) =>
        new(id, kind, 2, 7, TrackDeviceDirections.Both, profile, request, maximum);

    private static ScalarTimeline Constant(double value) => new(ProfileDomain.Distance,
        [new CustomFunction(2, 7, (_, _) => new(value))]);

    private static TrackDeviceInput Input(double station = 4, double velocity = 5, double gravity = 0, double other = 0) =>
        new(0, station, velocity, TrackTravelDirection.Forward, 100, gravity, other);
}
