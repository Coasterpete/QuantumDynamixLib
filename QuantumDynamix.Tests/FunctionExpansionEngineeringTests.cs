using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Operations;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using M = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class FunctionExpansionEngineeringTests
{
    [TestMethod]
    public void TimeAuthoredLaunchUsesAnalyticJerkAndKeepsRequestedAccelerationSeparate()
    {
        var shoulder = new EasingFunction(EasingKind.SmoothShoulder);
        var timeline = new ScalarTimeline(ProfileDomain.Time, [FunctionSegment.Transition(0, 2, 0, 4, shoulder)]);
        var device = new TrackDeviceDefinition("smooth-launch", TrackDeviceKind.Launch, 2, 20, TrackDeviceDirections.Forward,
            timeline, TrackDeviceRequest.CoordinateAcceleration, maximumForceNewtons: 50, timeOriginSeconds: 20);
        var profile = new LongitudinalAccelerationProfile([device.BindPrescribedCoordinateAcceleration("a")], 0, [0, 0, 0, 0]);
        LongitudinalTrajectory trajectory = profile.IntegrateTime(new(2, 3), new(1e-9, 1e-9, 24, 40_000));
        LongitudinalMotionSample end = trajectory.Sample(2);
        // Integral of S7 is 1/2 and integral of (1-u)S7(u) is 5/36 over [0,1].
        Assert.AreEqual(7, end.HeartlineVelocityMetresPerSecond, 1e-9);
        Assert.AreEqual(8 + 20.0 / 9, end.HeartlineStationMetres, 1e-9);
        LongitudinalMotionSample middle = trajectory.Sample(1);
        var measured = new TrackDeviceSet([device]).Evaluate(new(21, middle.HeartlineStationMetres,
            middle.HeartlineVelocityMetresPerSecond, TrackTravelDirection.Forward, 100, 0, 0));
        Assert.AreEqual(2, measured.Devices[0].RequestedAccelerationMetresPerSecondSquared!.Value, 1e-12);
        Assert.AreEqual(4.375, measured.Devices[0].RequestedOnsetMetresPerSecondCubed!.Value, 1e-12);
        Assert.AreEqual(0.5, measured.AchievedAccelerationMetresPerSecondSquared, 1e-12);
        var curve = SplineCurve3d.Clamped([Vector3d.Zero, new Vector3d(20, 0, 0)], 1);
        var track = new HeartlineTrack(curve, Vector3d.UnitZ, TrackOffsetProfile.Constant(Vector3d.Zero, 20));
        HeartlineForceSample force = HeartlineForceEvaluator.Evaluate(track, middle, new(0, 0, -9.81), EvaluationSide.Automatic);
        TestMath.Near(new(2, 0, 9.81), force.TrackSpecificForce, 1e-12);
    }

    [TestMethod]
    public void DistanceAuthoredComposedBrakeSplitsBothContactsAndUsesConservativeBounds()
    {
        var position = ScalarFunctions.Polynomial(0, 1, [0.6875, -1, 1]);
        var command = ScalarFunctions.Compose(ScalarFunctions.Step(-1, 2, 0.5, -2, 1), position);
        var acceleration = new ScalarTimeline(ProfileDomain.Distance, [command], allowDiscontinuities: true);
        var device = new TrackDeviceDefinition("custom-brake", TrackDeviceKind.Custom, 0, 1, TrackDeviceDirections.Forward,
            acceleration, TrackDeviceRequest.CoordinateAcceleration, maximumForceNewtons: 100);
        var profile = new LongitudinalAccelerationProfile([device.BindPrescribedCoordinateAcceleration("brake")], -1, [0, 0, 0, 0]);
        LongitudinalTrajectory trajectory = profile.IntegrateDistance(3, new(1e-9, 1e-9, 24, 100_000));
        // v²=9+2*(0.25-2*0.50+0.25)=8.
        Assert.AreEqual(M.Sqrt(8), trajectory.Sample(1).HeartlineVelocityMetresPerSecond, 1e-9);
        Assert.AreEqual(1, trajectory.Sample(0.25, EvaluationSide.Left).LongitudinalAccelerationMetresPerSecondSquared);
        Assert.AreEqual(-2, trajectory.Sample(0.25, EvaluationSide.Right).LongitudinalAccelerationMetresPerSecondSquared);
        var applied = new TrackDeviceSet([device]).Evaluate(new(0, 0.5, 3, TrackTravelDirection.Forward, 100, 0, 0));
        Assert.AreEqual(-2, applied.Devices[0].RequestedAccelerationMetresPerSecondSquared!.Value);
        Assert.AreEqual(-1, applied.AchievedAccelerationMetresPerSecondSquared);
    }

    [TestMethod]
    public void NonmonotoneDistanceTransitionCannotConcealAnInteriorStop()
    {
        var shape = EasingFunction.Back(12, EasingDirection.InOut);
        var acceleration = new ScalarTimeline(ProfileDomain.Distance, [FunctionSegment.Transition(0, 1, -1, 1, shape)]);
        // The total integral is zero by symmetry. At s=0.5 the integral is -1.1375 m²/s².
        var profile = HeartlineReconstructionFixtures.MotionProfile(acceleration);
        var failure = Assert.ThrowsExactly<TrajectoryException>(() => profile.IntegrateDistance(1.1, new(1e-9, 1e-9, 24, 100_000)));
        Assert.AreEqual(TrajectoryFailureCode.NonPositiveSpeed, failure.Code);
        Assert.IsTrue(failure.EndCoordinate <= 0.5);
        Assert.IsTrue(failure.SquaredSpeedEnclosure!.Value.Upper < 0);
    }

    [TestMethod]
    [DataRow(ProfileDomain.Time)]
    [DataRow(ProfileDomain.Distance)]
    public void InverseAndHybridRegionsRespectBankingAndRollRateUnits(ProfileDomain domain)
    {
        double end = domain == ProfileDomain.Time ? 2 : 10;
        var zero = new ScalarTimeline(domain, [ScalarFunctions.Constant(0, end, 0)]);
        var shoulder = new EasingFunction(EasingKind.SmoothShoulder);
        var bank = new ScalarTimeline(domain, [FunctionSegment.Transition(0, end, 0, 0.2, shoulder)]);
        var bankRequest = new InverseHeartlineProfiles(zero, zero, tangentialCoordinateAcceleration: zero, banking: bank);
        var settings = new InverseHeartlineSettings { MaximumStep = end / 8 };
        var result = InverseHeartlineReconstructor.Reconstruct(new(bankRequest, RigidPose3d.Identity, 5, Vector3d.Zero), settings);
        Assert.AreEqual(InverseHeartlineStatus.Completed, result.Status, result.Message);
        InverseHeartlineSample last = result.Samples[^1];
        TestMath.Near(new(10, 0, 0), last.RiderPose.Position, 1e-8);
        Assert.AreEqual(0.2, last.BankRadians, 1e-10);
        Assert.AreEqual(0, last.RollRateRadiansPerSecond, 1e-10);

        // A physical roll-rate profile of 0.2*S7 turns through 0.2 rad in two seconds.
        var rate = new ScalarTimeline(domain, [FunctionSegment.Transition(0, end, 0, 0.2, shoulder)]);
        var rateRequest = new InverseHeartlineProfiles(zero, zero, tangentialCoordinateAcceleration: zero, rollRate: rate);
        var hybrid = HybridHeartlineRegion.ForceAuthored("roll", rateRequest, settings);
        HybridHeartlineResult built = new HybridHeartlineSession().Build(1, [hybrid], new(RigidPose3d.Identity, 5), Vector3d.Zero, new());
        Assert.AreEqual(HybridHeartlineStatus.Completed, built.Status, built.Message);
        Assert.AreEqual(10, built.Regions[^1].Exit.StationMetres, 1e-8);
        Assert.AreEqual(2, built.Regions[^1].Exit.ElapsedSeconds, 1e-8);
        TestMath.Near(new(0, M.Cos(0.2), M.Sin(0.2)), built.Regions[^1].Exit.RiderPose.TransformDirection(Vector3d.UnitY), 1e-7);
    }

    [TestMethod]
    public void OptimizerCanUseTheAnalyticFunctionDerivative()
    {
        var profile = MathFunction.Transition(MathEasingKind.SmoothShoulder);
        var problem = new NonlinearOptimizationProblem([new(0.3, 0.1, 0.9)], 1, 0, 0,
            (x, residual, _, _) => { residual[0] = profile.Evaluate(x[0]).Value - 0.5; return true; },
            (x, jacobian, _, _) => { jacobian[0] = profile.Evaluate(x[0]).FirstDerivative; return true; });
        NonlinearOptimizationResult result = NonlinearOptimizer.Minimize(problem, [[0.3]]);
        Assert.IsTrue(result.IsFeasible);
        Assert.IsNotNull(result.Variables);
        Assert.AreEqual(0.5, result.Variables[0], 1e-8);
    }

    [TestMethod]
    public void IncrementalPreviewAcceptsImmutableFunctionTreesAndChecksNestedCallbacks()
    {
        var sum = ScalarFunctions.Polynomial(0, 1, [0, 1]);
        var zero = new ScalarTimeline(ProfileDomain.Distance, [ScalarFunctions.Constant(0, 10, 0)]);
        LongitudinalTrajectory motion = HeartlineReconstructionFixtures.Distance(zero);
        var session = new HeartlinePreviewSession();
        var immutable = ScalarFunctions.Piecewise([
            ScalarFunctions.Remap(ScalarFunctions.Compose(sum, new EasingFunction(EasingKind.SmoothShoulder)), 0, 10, 0.1)
        ]);
        var accepted = Submit(1, immutable);
        Assert.AreEqual(PreviewStop.Complete, accepted.Stop, accepted.Failure?.ToString());
        Assert.IsTrue(accepted.Evaluate(5).UnbankedFrame.Position.X > 4.99);

        var callback = new CustomFunction(0, 1, (x, _) => new(x, 1));
        var opaque = ScalarFunctions.Remap(ScalarFunctions.Compose(sum, callback), 0, 10, 0.1);
        Assert.AreEqual(PreviewStop.InvalidInput, Submit(2, opaque).Stop);
        Assert.AreSame(accepted, session.Latest);

        HeartlinePreviewResult Submit(long revision, IScalarFunction shape)
        {
            var lateral = new ScalarTimeline(ProfileDomain.Distance, [shape]);
            Region region = HeartlineReconstructionFixtures.Targets(lateral, zero);
            var request = new HeartlineReconstructionRequest([region], "lateral", "vertical", motion, RigidPose3d.Identity);
            return session.Submit(new(revision, request, HeartlineReconstructionFixtures.Settings(), new(0, 10), 1_000_000));
        }
    }

    [TestMethod]
    public void PrescribedMovingTrackMotionUsesPositionVelocityAndAccelerationFromTheSameJet()
    {
        var movement = new ScalarTimeline(ProfileDomain.Time,
            [FunctionSegment.Transition(0, 2, 0, 8, new EasingFunction(EasingKind.CubicSmoothstep))]);
        ScalarJet z = movement.EvaluateAtTime(10.5, 10);
        var pose = new RigidPose3d(new(0, 0, z.Value), Quaterniond.Identity);
        var motion = new RideTrackMotion(new(pose), new(0, 0, z.FirstDerivative), new(0, 0, z.SecondDerivative));
        var rider = new RideBodyKinematics(new(new Vector3d(2, 1, 0), Quaterniond.Identity), default, default, default, default);
        RideBodyKinematics moving = motion.Carry(rider);
        TestMath.Near(new(2, 1, 1.25), moving.Pose.Position, 1e-12);
        TestMath.Near(new(0, 0, 4.5), moving.LinearVelocityMetresPerSecond, 1e-12);
        TestMath.Near(new(0, 0, 6), moving.LinearAccelerationMetresPerSecondSquared, 1e-12);
    }
}
