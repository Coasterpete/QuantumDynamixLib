using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using QuantumDynamix.Telemetry;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class PointTelemetryTests
{
    [TestMethod]
    public void OffsetSeatIncludesCentripetalTangentialAndCoriolisAcceleration()
    {
        var body = new RigidBodyState(RigidPose3d.Identity, new(1, 2, 3), new(0, 0, 2));
        var derivative = new RigidBodyDerivative(default, default, new(1, 0, 0), new(0, 0, 3));
        var turn = new Quaterniond(0.5, 0.5, 0.5, 0.5); // X→Y, Y→Z, Z→X
        var seat = new PointMotionInBody(new(new(2, 0, 0), turn), new(1, 0, 0), new(0, 0, 3));

        PointTelemetrySample sample = PointTelemetry.Evaluate(body, derivative, seat, new(0, 0, -10),
            new(4, 12, 2, TelemetryTraversalDirection.DecreasingStation));

        Assert.AreEqual(new Vector3d(2, 0, 0), sample.WorldPose.Position);
        Assert.AreEqual(new Vector3d(2, 6, 3), sample.WorldVelocity);
        Assert.AreEqual(new Vector3d(-7, 10, 3), sample.WorldCoordinateAcceleration);
        Assert.AreEqual(new Vector3d(10, 13, -7), sample.LocalSpecificForce);
        Assert.AreEqual(new Vector3d(14, 0, 20), sample.LocalSpecificForceRate(default));
        Assert.AreEqual(2L, sample.Location.PassIndex);
    }

    [TestMethod]
    public void ExposureSeparatesTimeInterpolationFromSampleExtrema()
    {
        TelemetryCriterionSample[] samples = [new(0, 0), new(2, 4), new(6, 0)];
        TelemetryExposure linear = TelemetryExposureAnalysis.Measure(samples, 2);
        Assert.AreEqual(0, linear.Minimum);
        Assert.AreEqual(4, linear.Maximum);
        Assert.AreEqual(3, linear.DurationAtOrAboveSeconds);
        Assert.AreEqual(1, linear.ThresholdCrossingsSeconds[0]);
        Assert.AreEqual(4, linear.ThresholdCrossingsSeconds[1]);
        TelemetryExposure held = TelemetryExposureAnalysis.Measure(samples, 2, TelemetryInterpolation.HoldPrevious);
        Assert.AreEqual(4, held.DurationAtOrAboveSeconds);
    }
}
