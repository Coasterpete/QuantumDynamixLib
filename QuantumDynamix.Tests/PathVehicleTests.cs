using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class PathVehicleTests
{
    [TestMethod]
    public void PrescribedMotionUsesMassWeightedGradeThenReportsStopAndReverse()
    {
        // The grade is 0.6 in the increasing-station direction, so weight contributes -6 m/s².
        var track = new HeartlineTrack(SplineCurve3d.Clamped([Vector3d.Zero, new(8, 0, 6)], 1),
            Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 10));
        var simulation = new PrescribedPathSimulation(track, [new(-1, 2), new(1, 3)], new(0, 0, -10));
        var start = new PrescribedPathState(0, 5, 2, TrackTravelDirection.Forward);
        PrescribedPathStep stopping = simulation.Step(start, 2, 10);
        Assert.AreEqual(-30, stopping.InitialForces.GravityNewtons, 1e-12);
        Assert.AreEqual(-4, stopping.InitialForces.AccelerationMetresPerSecondSquared, 1e-12);
        Assert.AreEqual(PrescribedPathStepStatus.Stopped, stopping.Status);
        Assert.AreEqual(0.5, stopping.State.TimeSeconds, 1e-12);
        Assert.AreEqual(5.5, stopping.State.StationMetres, 1e-12);
        Assert.AreEqual(0, stopping.State.VelocityMetresPerSecond);

        PrescribedPathStep reverse = simulation.Step(stopping.State, 0.25, 10);
        Assert.AreEqual(PrescribedPathStepStatus.Reversed, reverse.Status);
        Assert.AreEqual(TrackTravelDirection.Reverse, reverse.State.Direction);
        Assert.AreEqual(5.375, reverse.State.StationMetres, 1e-12);
        Assert.AreEqual(-1, reverse.State.VelocityMetresPerSecond, 1e-12);
        Assert.AreEqual(2, simulation.SampleReferenceForce(stopping.State, -4).TrackSpecificForce.X, 1e-12);
    }

    [TestMethod]
    public void BracketedWheelbaseProducesSharedAxleAndMaintainsPhysicalChord()
    {
        var track = new HeartlineTrack(RailTestFixtures.Line(), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 10));
        ArticulatedPlacementResult front = ArticulatedPathPlacement.Place(track, 8, 2, [new(4, 8)], 1e-10);
        Assert.AreEqual(ArticulatedPlacementStatus.Complete, front.Status);
        ArticulatedAxlePose first = front.Pose!.Value;
        Assert.AreEqual(6, first.TrailingStationMetres, 1e-10);
        ArticulatedPlacementResult rear = ArticulatedPathPlacement.Place(track, first.TrailingStationMetres, 2, [new(2, 6)], 1e-10);
        Assert.AreEqual(ArticulatedPlacementStatus.Complete, rear.Status);
        Assert.AreEqual(first.TrailingAxle, rear.Pose!.Value.LeadingAxle);
        TestMath.Near(new Vector3d(7, 0, 0), first.BodyFrame.Position, 1e-10);

        Assert.AreEqual(ArticulatedPlacementStatus.NoMatchingBranch,
            ArticulatedPathPlacement.Place(track, 8, 2, [new(6.5, 8)], 1e-10).Status);
        Assert.AreEqual(ArticulatedPlacementStatus.Unresolved,
            ArticulatedPathPlacement.Place(track, 8, 2, [new(4, 8)], 1e-10, 1).Status);
        Assert.AreEqual(ArticulatedPlacementStatus.Cancelled,
            ArticulatedPathPlacement.Place(track, 8, 2, [new(4, 8)], 1e-10,
                cancellationToken: new CancellationToken(true)).Status);
    }

    [TestMethod]
    public void ForceHeldStepStopsAtDeviceEntryAndExitInsteadOfSkippingDevice()
    {
        var track = new HeartlineTrack(RailTestFixtures.Line(), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 10));
        var profile = new ScalarTimeline(ProfileDomain.Distance, [new CustomFunction(4, 6, (_, _) => new(2))]);
        var device = new TrackDeviceDefinition("drive", TrackDeviceKind.Launch, 4, 6, TrackDeviceDirections.Forward,
            profile, TrackDeviceRequest.DeviceAcceleration, 5);
        var simulation = new PrescribedPathSimulation(track, [new(0, 2)], default, new([device]));
        var start = new PrescribedPathState(0, 2, 2, TrackTravelDirection.Forward);
        var entry = simulation.Step(start, 3);
        Assert.AreEqual(PrescribedPathStepStatus.DeviceTransition, entry.Status);
        Assert.AreEqual(1, entry.State.TimeSeconds, 1e-12);
        Assert.AreEqual(4, entry.State.StationMetres);
        Assert.AreEqual(0, entry.InitialForces.DeviceNewtons);
        var exit = simulation.Step(entry.State, 2);
        Assert.AreEqual(PrescribedPathStepStatus.DeviceTransition, exit.Status);
        Assert.AreEqual(6, exit.State.StationMetres);
        Assert.AreEqual(4, exit.InitialForces.DeviceNewtons);
        Assert.AreEqual(System.Math.Sqrt(12), exit.State.VelocityMetresPerSecond, 1e-12);
        Assert.AreEqual(0, simulation.EvaluateForces(exit.State).DeviceNewtons);
    }

    [TestMethod]
    public void HeldTrainReevaluatesAtRepresentableNonzeroClockOrigin()
    {
        const double origin = 1e12;
        var track = new HeartlineTrack(RailTestFixtures.Line(), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 10));
        var timeline = new ScalarTimeline(ProfileDomain.Time,
            [new CustomFunction(0, 0.1, (_, _) => new(0)), new CustomFunction(0.1, 0.2, (_, _) => new(2))],
            allowDiscontinuities: true);
        var device = new TrackDeviceDefinition("timed", TrackDeviceKind.Launch, 0, 10, TrackDeviceDirections.Forward,
            timeline, TrackDeviceRequest.DeviceAcceleration, 5, origin);
        var simulation = new PrescribedPathSimulation(track, [new(0, 2)], default, new([device]));
        var start = new PrescribedPathState(origin, 2, 0, TrackTravelDirection.Forward);
        var entry = simulation.Step(start, 1);
        Assert.AreEqual(origin + 0.1, entry.State.TimeSeconds);
        Assert.AreEqual(PrescribedPathStepStatus.DeviceTransition, entry.Status);
        Assert.AreEqual(0, entry.State.VelocityMetresPerSecond);
        Assert.AreEqual(2, simulation.EvaluateForces(entry.State).AccelerationMetresPerSecondSquared);
        Assert.ThrowsExactly<System.ArgumentException>(() => new TrackDeviceDefinition("collapsed", TrackDeviceKind.Launch,
            0, 10, TrackDeviceDirections.Forward, timeline, TrackDeviceRequest.DeviceAcceleration, 5, 1e16));
    }

    [TestMethod]
    public void OpenBoundaryArrivalIsIndependentOfAnExtremelyLongRequestedStep()
    {
        var path = new HeartlineTrack(RailTestFixtures.Line(100), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 100));
        var simulation = new PrescribedPathSimulation(path, [new(0, 1)], default);
        var start = new PrescribedPathState(0, 0, 1, TrackTravelDirection.Forward);
        PrescribedPathStep result = simulation.Step(start, 1e30);
        Assert.AreEqual(PrescribedPathStepStatus.PathBoundary, result.Status);
        Assert.AreEqual(100, result.State.TimeSeconds, 1e-10);
        Assert.AreEqual(100, result.State.StationMetres, 1e-10);
    }
}
