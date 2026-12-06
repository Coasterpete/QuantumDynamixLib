using System;
using System.Collections.Generic;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math.Functions;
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
