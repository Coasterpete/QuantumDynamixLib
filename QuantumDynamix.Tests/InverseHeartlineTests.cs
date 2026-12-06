using System;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class InverseHeartlineTests
{
    private static readonly Vector3d Gravity = new(0, 0, -10);

    [TestMethod]
    [DataRow(true)]
    [DataRow(false)]
    public void StraightWithCoordinateAccelerationHasExactSpeedAndClock(bool timeDomain)
    {
        ProfileDomain domain = timeDomain ? ProfileDomain.Time : ProfileDomain.Distance;
        // x = 5t + t², so x(3)=24, v(3)=11, and the total elapsed time is 3 s.
        double end = timeDomain ? 3 : 24;
        var profiles = new InverseHeartlineProfiles(Constant(domain, end, 0), Constant(domain, end, 10),
            tangentialCoordinateAcceleration: Constant(domain, end, 2));
        var pose = new RigidPose3d(new(3, -2, 6), Quaterniond.Identity);
        InverseHeartlineResult result = Run(profiles, 5, pose, Gravity, timeDomain ? 0.2 : 1.5);
        Assert.AreEqual(InverseHeartlineStatus.Completed, result.Status, result.Message);
        InverseHeartlineSample last = result.Samples[^1];
        Assert.AreEqual(3, last.ElapsedSeconds, 1e-6);
        Assert.AreEqual(24, last.StationMetres, 1e-6);
        Assert.AreEqual(11, last.SpeedMetresPerSecond, 1e-6);
        TestMath.Near(new(27, -2, 6), last.RiderPose.Position, 1e-6);
        TestMath.Near(new(2, 0, 10), last.RiderSpecificForce, 1e-12);
        TestMath.Near(Vector3d.Zero, last.WorldCurvaturePerMetre, 1e-12);
    }

    [TestMethod]
    [DataRow(true)]
    [DataRow(false)]
    public void QuarterCircleRecoversGeometryAndRotatingForceDerivative(bool timeDomain)
    {
        ProfileDomain domain = timeDomain ? ProfileDomain.Time : ProfileDomain.Distance;
        double end = System.Math.PI / 2 * (timeDomain ? 1 : 10);
        var profiles = new InverseHeartlineProfiles(Constant(domain, end, 10), Constant(domain, end, 10),
            Constant(domain, end, 0));
        InverseHeartlineResult result = Run(profiles, 10, RigidPose3d.Identity, Gravity, timeDomain ? 0.1 : 1);
        Assert.AreEqual(InverseHeartlineStatus.Completed, result.Status, result.Message);
        InverseHeartlineSample last = result.Samples[^1];
        TestMath.Near(new(10, 10, 0), last.RiderPose.Position, 1e-5);
        TestMath.Near(Vector3d.UnitY, last.RiderPose.TransformDirection(Vector3d.UnitX), 1e-6);
        TestMath.Near(new(-0.1, 0, 0), last.WorldCurvaturePerMetre, 1e-7);
        TestMath.Near(new(0, -10, 0), last.WorldJerk!.Value, 1e-5);
        TestMath.Near(Vector3d.Zero, last.RiderForceOnset!.Value, 1e-12);
        TestMath.Near(Vector3d.UnitZ, last.WorldAngularVelocity, 1e-12);
        TestMath.Near(Vector3d.Zero, last.WorldAngularAcceleration!.Value, 1e-6);
    }

    [TestMethod]
    public void BankedHelixWithNoGravityMatchesIndependentRotation()
    {
        const double rate = 0.8;
        const double roll = 0.6;
        const double speed = 6;
        const double end = 2;
        const double bank = 0.3;
        var initialPose = new RigidPose3d(new(1, -2, 3), Quaterniond.FromAxisAngle(Vector3d.UnitY, 0.2));
        var profiles = new InverseHeartlineProfiles(Constant(ProfileDomain.Time, end, speed * rate),
            Constant(ProfileDomain.Time, end, 0), Constant(ProfileDomain.Time, end, 0),
            rollRate: Constant(ProfileDomain.Time, end, roll));
        var request = new InverseHeartlineRequest(profiles, initialPose, speed, Vector3d.Zero, bank);
        InverseHeartlineResult result = InverseHeartlineReconstructor.Reconstruct(request, new() { MaximumStep = 0.2 });
        Assert.AreEqual(InverseHeartlineStatus.Completed, result.Status, result.Message);
        InverseHeartlineSample last = result.Samples[^1];

        // Unit angular axis n=(3/5,0,4/5), constant in body coordinates. Integrate Rodrigues' rotation of +X.
        Vector3d n = new(roll, 0, rate);
        Vector3d axial = n * roll;
        Vector3d normal = Vector3d.UnitX - axial;
        Vector3d displacement = speed * (axial * end + normal * System.Math.Sin(end)
            + Vector3d.Cross(n, normal) * (1 - System.Math.Cos(end)));
        TestMath.Near(initialPose.TransformPoint(displacement), last.RiderPose.Position, 1e-5);
        TestMath.Near(initialPose.TransformDirection(n), last.WorldAngularVelocity, 1e-6);
        Assert.AreEqual(bank + roll * end, last.BankRadians, 1e-6);
        Assert.AreEqual(roll, last.RollRateRadiansPerSecond, 1e-12);
    }

    [TestMethod]
    public void DistanceAuthoredBankDerivativesUseTimeChainRule()
    {
        const double length = 24;
        const double slope = 0.01;
        ScalarTimeline banking = Profile(ProfileDomain.Distance, length, x => new(slope * x, slope));
        ScalarTimeline left = Profile(ProfileDomain.Distance, length,
            x => new(10 * System.Math.Sin(slope * x), 10 * slope * System.Math.Cos(slope * x)));
        ScalarTimeline up = Profile(ProfileDomain.Distance, length,
            x => new(10 * System.Math.Cos(slope * x), -10 * slope * System.Math.Sin(slope * x)));
        var profiles = new InverseHeartlineProfiles(left, up,
            tangentialCoordinateAcceleration: Constant(ProfileDomain.Distance, length, 2), banking: banking);
        InverseHeartlineResult result = Run(profiles, 5, RigidPose3d.Identity, Gravity, 1.5);
        Assert.AreEqual(InverseHeartlineStatus.Completed, result.Status, result.Message);
        InverseHeartlineSample last = result.Samples[^1];
        Assert.AreEqual(0.24, last.BankRadians, 1e-10);
        Assert.AreEqual(0.11, last.RollRateRadiansPerSecond, 1e-8);
        TestMath.Near(new(0.02, 0, 0), last.WorldAngularAcceleration!.Value, 1e-6);
        TestMath.Near(Vector3d.Zero, last.WorldJerk!.Value, 1e-5);
    }

    [TestMethod]
    public void ReportsLongitudinalConflictUsingGravityProjection()
    {
        const ProfileDomain domain = ProfileDomain.Time;
        var profiles = new InverseHeartlineProfiles(Constant(domain, 2, 0), Constant(domain, 2, 10),
            Constant(domain, 2, 0), Constant(domain, 2, 0));
        InverseHeartlineResult result = Run(profiles, 5, RigidPose3d.Identity, new(2, 0, -10), 0.2);
        Assert.AreEqual(InverseHeartlineStatus.InconsistentLongitudinalTargets, result.Status);
        Assert.AreEqual(0, result.DiagnosticCoordinate, 0);
        Assert.AreEqual(2, result.LongitudinalResidualMetresPerSecondSquared!.Value, 1e-12);
        Assert.IsEmpty(result.Samples);
    }

    [TestMethod]
    [DataRow(true)]
    [DataRow(false)]
    public void BracketsSpeedLimitAndPreservesThePositivePrefix(bool timeDomain)
    {
        ProfileDomain domain = timeDomain ? ProfileDomain.Time : ProfileDomain.Distance;
        var profiles = new InverseHeartlineProfiles(Constant(domain, 5, 0), Constant(domain, 5, 0),
            Constant(domain, 5, -1));
        double floor = 0.1;
        double expected = timeDomain ? 2 - floor : (4 - floor * floor) / 2;
        InverseHeartlineResult result = InverseHeartlineReconstructor.Reconstruct(
            new(profiles, RigidPose3d.Identity, 2, Vector3d.Zero), new()
            {
                MaximumStep = 0.2,
                MinimumForwardSpeedMetresPerSecond = floor,
                SpeedEventCoordinateTolerance = 1e-6
            });
        Assert.AreEqual(InverseHeartlineStatus.ForwardSpeedLimit, result.Status, result.Message);
        Assert.AreEqual(expected, result.DiagnosticCoordinate, 1e-6);
        Assert.IsTrue(result.Samples.All(sample => sample.SpeedMetresPerSecond > floor));
        Assert.IsTrue(result.Samples[^1].Coordinate < expected);
    }

    [TestMethod]
    public void ReportsBudgetCancellationInvalidSpeedAndPositionRounding()
    {
        const ProfileDomain domain = ProfileDomain.Time;
        var profiles = new InverseHeartlineProfiles(Constant(domain, 3, 0), Constant(domain, 3, 0), Constant(domain, 3, 0));
        var request = new InverseHeartlineRequest(profiles, RigidPose3d.Identity, 2, Vector3d.Zero);
        var budget = InverseHeartlineReconstructor.Reconstruct(request, new() { MaximumStep = 0.2, MaximumEvaluations = 1 });
        Assert.AreEqual(InverseHeartlineStatus.BudgetExceeded, budget.Status);
        Assert.AreEqual(1, budget.Evaluations);
        Assert.HasCount(1, budget.Samples);
        var cancelled = InverseHeartlineReconstructor.Reconstruct(request, new() { MaximumStep = 0.2 }, new CancellationToken(true));
        Assert.AreEqual(InverseHeartlineStatus.Cancelled, cancelled.Status);
        Assert.IsEmpty(cancelled.Samples);
        Assert.AreEqual(InverseHeartlineStatus.InvalidInitialSpeed,
            Run(profiles, -2, RigidPose3d.Identity, Vector3d.Zero, 0.2).Status);
        var largeOrigin = new RigidPose3d(new(1e16, 0, 0), Quaterniond.Identity);
        Assert.AreEqual(InverseHeartlineStatus.NumericalFailure, Run(profiles, 2, largeOrigin, Vector3d.Zero, 0.2).Status);
    }

    [TestMethod]
    public void PublishesBothLimitsAtAnAuthoredForceJump()
    {
        const ProfileDomain domain = ProfileDomain.Time;
        ScalarTimeline lateral = new(domain, [new CustomFunction(0, 1, (_, _) => new(0)),
            new CustomFunction(1, 2, (_, _) => new(3))], allowDiscontinuities: true);
        var profiles = new InverseHeartlineProfiles(lateral, Constant(domain, 2, 0), Constant(domain, 2, 0));
        InverseHeartlineResult result = Run(profiles, 5, RigidPose3d.Identity, Vector3d.Zero, 0.15);
        Assert.AreEqual(InverseHeartlineStatus.Completed, result.Status, result.Message);
        InverseHeartlineSample[] join = result.Samples.Where(sample => sample.Coordinate == 1).ToArray();
        Assert.HasCount(2, join);
        Assert.AreEqual(EvaluationSide.Left, join[0].Side);
        Assert.AreEqual(EvaluationSide.Right, join[1].Side);
        Assert.AreEqual(join[0].RiderPose, join[1].RiderPose);
        Assert.AreEqual(0, join[0].RiderSpecificForce.Y, 0);
        Assert.AreEqual(3, join[1].RiderSpecificForce.Y, 0);
    }

    [TestMethod]
    [DataRow(true)]
    [DataRow(false)]
    public void FittedHundredMetreArcMeetsApprovedPhysicalTolerances(bool timeDomain)
    {
        const double speed = 10;
        double radius = 200 / System.Math.PI;
        ProfileDomain domain = timeDomain ? ProfileDomain.Time : ProfileDomain.Distance;
        double end = timeDomain ? 10 : 100;
        var profiles = new InverseHeartlineProfiles(Constant(domain, end, speed * speed / radius),
            Constant(domain, end, 10), Constant(domain, end, 0));
        InverseHeartlineResult source = Run(profiles, speed, RigidPose3d.Identity, Gravity, timeDomain ? 0.25 : 2.5);
        Assert.AreEqual(InverseHeartlineStatus.Completed, source.Status, source.Message);
        InverseHeartlineFitResult result = InverseHeartlineSpline.Fit(source, Gravity, new());
        Assert.AreEqual(InverseHeartlineFitStatus.Verified, result.Status, result.Message);
        var track = result.Track!;
        TestMath.Near(new(radius, radius, 0), track.Heartline.Evaluate(track.Heartline.Maximum, EvaluationSide.Left).Position, 1e-3);
        Assert.AreEqual(100, track.HeartlineStations.Length, 1e-3);
        Assert.AreEqual(InverseHeartlineFitStatus.SpanBudgetExceeded,
            InverseHeartlineSpline.Fit(source, Gravity, new(), maximumSpans: 1).Status);
        Assert.AreEqual(InverseHeartlineFitStatus.ToleranceExceeded,
            InverseHeartlineSpline.Fit(source, Vector3d.Zero, new()).Status);
    }

    private static InverseHeartlineResult Run(InverseHeartlineProfiles profiles, double speed, RigidPose3d pose,
        Vector3d gravity, double maximumStep) => InverseHeartlineReconstructor.Reconstruct(
            new(profiles, pose, speed, gravity), new() { MaximumStep = maximumStep });

    private static ScalarTimeline Constant(ProfileDomain domain, double end, double value) => Profile(domain, end, _ => new(value));

    private static ScalarTimeline Profile(ProfileDomain domain, double end, Func<double, ScalarJet> jet) =>
        new(domain, [new CustomFunction(0, end, (point, _) => jet(point))]);
}
