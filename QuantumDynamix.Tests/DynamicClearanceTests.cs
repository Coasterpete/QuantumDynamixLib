using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class DynamicClearanceTests
{
    [TestMethod]
    public void MovingSphereInterferesBetweenClearEndpointPoses()
    {
        var motion = new ClearanceMotion("train", ClearanceEnvelope.Sphere(0.25),
            [new(0, new(-2, 0, 0), 10), new(2, new(2, 0, 0), 14)]);
        ClearanceMotion target = Fixed("pier", new(0.5, 0, 0));
        var settings = new ClearanceSettings(0.05, 0, 1e-8);
        Assert.AreEqual(ClearanceStatus.ResolvedClear, DynamicClearance.Screen(motion, target, new(0, 0), settings, 1e-6).Status);
        Assert.AreEqual(ClearanceStatus.ResolvedClear, DynamicClearance.Screen(motion, target, new(2, 2), settings, 1e-6).Status);

        DynamicClearanceResult result = DynamicClearance.Screen(motion, target, new(0, 2), settings, 1e-6);
        Assert.AreEqual(ClearanceStatus.DetectedInterference, result.Status);
        Assert.IsTrue(result.Witness.HasValue);
        DynamicClearanceWitness witness = result.Witness.Value;
        Assert.IsTrue(System.Math.Abs(-2 + 2 * witness.TimeSeconds - 0.5) < 0.5);
        Assert.AreEqual(10 + 2 * witness.TimeSeconds, witness.FirstStationMetres!.Value, 1e-12);
    }

    [TestMethod]
    public void ContinuousSeparationUsesRelativeMotionAndAccountsForUncertainty()
    {
        var a = new ClearanceMotion("a", ClearanceEnvelope.Sphere(0.25),
            [new(0, Vector3d.Zero), new(1, new(10, 0, 0)), new(2, new(20, 0, 0))]);
        var b = new ClearanceMotion("b", ClearanceEnvelope.Sphere(0.25),
            [new(0, new(0, 2, 0)), new(2, new(20, 2, 0))]);
        DynamicClearanceResult result = DynamicClearance.Screen(a, b, new(0, 2),
            new ClearanceSettings(1, 0.25, 1e-8), 1e-6);
        Assert.AreEqual(ClearanceStatus.ResolvedClear, result.Status);
        Assert.AreEqual(1.25, result.MinimumGapLowerBound!.Value, 1e-12);
        Assert.AreEqual(ClearanceStatus.InvalidGeometry,
            DynamicClearance.Screen(a, b, new(0, 3), new ClearanceSettings(1, 0, 1e-8), 1e-6).Status);
    }

    [TestMethod]
    public void BudgetAndCancellationDoNotPublishIncompleteClearance()
    {
        var a = new ClearanceMotion("a", ClearanceEnvelope.Sphere(0.25),
            [new(0, new(-4, 0, 0)), new(0.5, new(-3, 0, 0)), new(1, new(2, 0, 0))]);
        ClearanceMotion b = Fixed("b", Vector3d.Zero);
        var settings = new ClearanceSettings(0.05, 0, 1e-8, budget: new GeometryBudget(1, 24));
        DynamicClearanceResult exhausted = DynamicClearance.Screen(a, b, new(0, 1), settings, 1e-6);
        Assert.AreEqual(ClearanceStatus.Unresolved, exhausted.Status);
        Assert.AreEqual(GeometryStop.WorkLimit, exhausted.Stop);
        Assert.IsNull(exhausted.MinimumGapLowerBound);

        DynamicClearanceResult cancelled = DynamicClearance.Screen(a, b, new(0, 1), settings, 1e-6, new CancellationToken(true));
        Assert.AreEqual(GeometryStop.Cancelled, cancelled.Stop);
        Assert.AreEqual(0, cancelled.WorkUsed);
    }

    [TestMethod]
    public void ContinuousBroadPhaseCountsTruncatedOutputsAndIncludesMargin()
    {
        ClearanceMotion train = Fixed("train", Vector3d.Zero);
        var index = new ClearanceMotionIndex([Fixed("near", new(0.7, 0, 0)), Fixed("far", new(8, 0, 0))]);
        var settings = new ClearanceSettings(0.15, 0.06, 1e-8);
        Assert.AreEqual(new SpatialOverlapCount(1, 0), index.FindCandidates(train, settings, []));
        long[] ids = new long[1];
        Assert.AreEqual(new SpatialOverlapCount(1, 1), index.FindCandidates(train, settings, ids));
        Assert.AreEqual("near", index.GetMotion(ids[0])!.Id);
    }

    [TestMethod]
    [DataRow(0.15, ClearanceStatus.DetectedInterference)]
    [DataRow(0.2, ClearanceStatus.PossibleInterference)]
    [DataRow(0.35, ClearanceStatus.ResolvedClear)]
    public void ApprovedContinuousPassUsesAnalyticalMidIntervalSeparation(double offset, ClearanceStatus status)
    {
        var sphere = ClearanceEnvelope.Sphere(0.10);
        var moving = new ClearanceMotion("moving", sphere, [new(0, new(-1, offset, 0)), new(1, new(1, offset, 0))]);
        var stationary = new ClearanceMotion("fixed", sphere, [new(0, default), new(1, default)]);
        var result = DynamicClearance.Screen(moving, stationary, new(0, 1), new(0.01, 0, 1e-8), 1e-6);
        Assert.AreEqual(status, result.Status);
        if (status == ClearanceStatus.DetectedInterference)
        {
            Assert.AreEqual(0.5, result.Witness!.Value.TimeSeconds, 1e-10);
        }
    }

    private static ClearanceMotion Fixed(string id, Vector3d point) =>
        new(id, ClearanceEnvelope.Sphere(0.25), [new(0, point), new(2, point)]);
}
