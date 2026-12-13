using System;
using System.Collections.Generic;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class AnalyticDistanceTrajectoryTests
{
    [TestMethod]
    [DataRow(0.2)]
    [DataRow(-0.2)]
    [DataRow(1e-15)]
    [DataRow(0.0)]
    public void ConstantAccelerationMatchesIndependentTimeParametrization(double acceleration)
    {
        const double speed = 20;
        const double duration = 15;
        const double start = 1000;
        double end = start + speed * duration + acceleration * duration * duration / 2;
        var profile = Profile(start, end, FunctionSegment.Transition(start, end, acceleration, acceleration));
        LongitudinalTrajectory motion = profile.IntegrateDistance(speed, Settings(analytic: true));
        for (int i = 0; i <= 15; i++)
        {
            double station = start + speed * i + acceleration * i * i / 2;
            var sample = motion.Sample(station, station == end ? EvaluationSide.Left : EvaluationSide.Right);
            Assert.AreEqual(i, sample.ElapsedSeconds, 1e-10);
            Assert.AreEqual(speed + acceleration * i, sample.HeartlineVelocityMetresPerSecond, 1e-10);
            Assert.IsLessThanOrEqualTo(1e-9, sample.EstimatedAbsoluteError.ElapsedTimeSeconds);
        }
    }

    [TestMethod]
    [DataRow(EasingDirection.In)]
    [DataRow(EasingDirection.Out)]
    [DataRow(EasingDirection.InOut)]
    public void LinearAccelerationMatchesLogarithmicTimeAndReferenceQuadrature(EasingDirection direction)
    {
        const double speed = 20;
        const double initial = 0.05;
        const double end = 600;
        double slope = (0.35 - initial) / end;
        double rootSlope = System.Math.Sqrt(slope);
        var profile = Profile(0, end, FunctionSegment.Transition(0, end, initial, 0.35,
            new EasingFunction(EasingKind.Linear, direction)));
        var primitive = profile.IntegrateDistance(speed, Settings(analytic: true));
        var reference = profile.IntegrateDistance(speed, Settings(analytic: false));
        for (int i = 0; i <= 40; i++)
        {
            double station = end * i / 40;
            double expectedSpeed = System.Math.Sqrt(speed * speed + 2 * initial * station + slope * station * station);
            double expectedTime = System.Math.Log((rootSlope * expectedSpeed + slope * station + initial)
                / (rootSlope * speed + initial)) / rootSlope;
            var sample = primitive.Sample(station);
            var control = reference.Sample(station);
            Assert.AreEqual(expectedSpeed, sample.HeartlineVelocityMetresPerSecond, 1e-10);
            Assert.AreEqual(expectedTime, sample.ElapsedSeconds, 1e-10);
            Assert.AreEqual(control.HeartlineVelocityMetresPerSecond, sample.HeartlineVelocityMetresPerSecond, 1e-10);
            Assert.AreEqual(control.ElapsedSeconds, sample.ElapsedSeconds, 1e-10);
        }
    }

    [TestMethod]
    public void OpaqueProfileUsesUnchangedReferenceQuadrature()
    {
        var function = new CustomFunction(0, 60, (x, _) => new ScalarJet(0.25 + 0.1 * System.Math.Sin(x / 10)));
        var profile = Profile(0, 60, function);
        var primitive = profile.IntegrateDistance(10, Settings(analytic: true), (_, _, _) => new(0.14, 0.36));
        var reference = profile.IntegrateDistance(10, Settings(analytic: false), (_, _, _) => new(0.14, 0.36));
        Assert.AreEqual(reference.Sample(47), primitive.Sample(47));
    }

    [TestMethod]
    [DataRow(0.0, 1.0, 0.0)]
    [DataRow(0.25, 2.0, -0.3)]
    [DataRow(-0.125, 2.0, 0.05)]
    public void SharedConstantUsesExistingOptInPrimitiveAndRetainsAuthoredJets(double value, double scale, double offset)
    {
        const double start = 1000, end = 1302, initialSpeed = 20;
        var segment = new FunctionSegment(start, end, ScalarFunctions.Constant(0, 1, value), scale, offset);
        double acceleration = segment.Evaluate(start).Value;
        var profile = Profile(start, end, segment);
        var exactPath = profile.IntegrateDistance(initialSpeed, new DistanceTrajectorySettings(1e-9, 1e-9, 32, 12)
            { UseAnalyticAccelerationPrimitives = true });
        var directConstant = Profile(start, end, ScalarFunctions.Constant(start, end, acceleration)).IntegrateDistance(initialSpeed,
            new DistanceTrajectorySettings(1e-9, 1e-9, 32, 12) { UseAnalyticAccelerationPrimitives = true });
        var reference = profile.IntegrateDistance(initialSpeed, Settings(analytic: false));
        foreach (double station in new[] { start, start + 0.25, 1123.5, end })
        {
            EvaluationSide side = station == end ? EvaluationSide.Left : EvaluationSide.Right;
            LongitudinalMotionSample sample = exactPath.Sample(station, side);
            LongitudinalMotionSample old = reference.Sample(station, side);
            LongitudinalMotionSample direct = directConstant.Sample(station, side);
            Assert.AreEqual(sample.ElapsedSeconds, direct.ElapsedSeconds, 1e-13);
            Assert.AreEqual(sample.HeartlineVelocityMetresPerSecond, direct.HeartlineVelocityMetresPerSecond, 1e-13);
            Assert.AreEqual(sample.LongitudinalAccelerationMetresPerSecondSquared, direct.LongitudinalAccelerationMetresPerSecondSquared);
            double speed = System.Math.Sqrt(initialSpeed * initialSpeed + 2 * acceleration * (station - start));
            double time = 2 * (station - start) / (initialSpeed + speed);
            Assert.AreEqual(speed, sample.HeartlineVelocityMetresPerSecond, 1e-10);
            Assert.AreEqual(time, sample.ElapsedSeconds, 1e-10);
            Assert.AreEqual(old.LongitudinalAccelerationMetresPerSecondSquared, sample.LongitudinalAccelerationMetresPerSecondSquared);
            Assert.AreEqual(old.ElapsedSeconds, sample.ElapsedSeconds, 1e-10);
            Assert.AreEqual(old.HeartlineVelocityMetresPerSecond, sample.HeartlineVelocityMetresPerSecond, 1e-10);
        }
    }

    [TestMethod]
    public void TimePreviewZeroPanelsMatchReferenceSamplesAndPreserveChargeAndCancellation()
    {
        const string id = "motion";
        var acceleration = new ScalarTimeline(ProfileDomain.Time, [ScalarFunctions.Constant(4, 11, 0)]);
        var region = new Region(ProfileDomain.Time, 4, 11, new Dictionary<string, ScalarTimeline> { [id] = acceleration });
        var trajectory = new LongitudinalAccelerationProfile([new(region, id)], 0, [0, 0, 0, 0])
            .IntegrateTime(new(100, 20), new(1e-9, 1e-9, 32, 100_000));
        var budget = new PreviewWorkBudget(31, CancellationToken.None, () => true);
        Assert.AreEqual(trajectory.Sample(6.25), trajectory.Sample(6.25, EvaluationSide.Automatic, budget));
        Assert.AreEqual(31, budget.Used);
        var shortBudget = new PreviewWorkBudget(20, CancellationToken.None, () => true);
        var stopped = Assert.ThrowsExactly<WorkStoppedException>(() => trajectory.Sample(6.25, EvaluationSide.Automatic, shortBudget));
        Assert.AreEqual(WorkStop.BudgetExhausted, stopped.Reason);
        Assert.AreEqual(20, shortBudget.Used);
        var cancelled = new PreviewWorkBudget(100, new(true), () => true);
        Assert.AreEqual(WorkStop.Cancelled,
            Assert.ThrowsExactly<WorkStoppedException>(() => trajectory.Sample(6.25, EvaluationSide.Automatic, cancelled)).Reason);
        Assert.AreEqual(0, cancelled.Used);
    }

    private static DistanceTrajectorySettings Settings(bool analytic) => new(1e-9, 1e-9, 32, 100_000)
    { UseAnalyticAccelerationPrimitives = analytic };

    private static LongitudinalAccelerationProfile Profile(double start, double end, IScalarFunction acceleration)
    {
        const string channel = "acceleration";
        var timeline = new ScalarTimeline(ProfileDomain.Distance, [acceleration]);
        var region = new Region(ProfileDomain.Distance, start, end, new Dictionary<string, ScalarTimeline> { [channel] = timeline });
        return new([new LongitudinalAccelerationBinding(region, channel)], -1, [0, 0, 0, 0]);
    }
}
