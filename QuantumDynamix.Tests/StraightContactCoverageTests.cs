using System;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using static QuantumDynamix.Physics.StraightContactCoverage;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class StraightContactCoverageTests
{
    private static Branch Flight(int wheel, int material, double gap) =>
        new(wheel, 1, material, [new(2, 11, 25), new(1, 0, 13)], 12, 4, gap, 0, -9.81);

    [TestMethod]
    [DataRow(0, .003)]
    [DataRow(1, .002)]
    [DataRow(2, .003)]
    public void RunningGuideAndUpstopFlightEncloseAnalyticalImpact(int material, double gap)
    {
        var branch = Flight(3, material, gap);
        var other = Flight(1, material, gap);
        double time = System.Math.Sqrt(2 * gap / 9.81);
        foreach (double step in new[] { .001, .0005, .00025 })
        {
            double horizon = step * System.Math.Ceiling(time / step);
            var events = First([branch, other, Flight(4, material, .01)], horizon, 12.5e-6, 128);
            Assert.IsNotNull(events);
            Assert.AreEqual(2, events.Length);
            Assert.AreEqual(1, events[0].Wheel);
            Assert.AreEqual(3, events[1].Wheel);
            foreach (var e in events)
            {
                Assert.AreEqual(1, e.Owner);
                Assert.IsTrue(e.Engaging && e.Earliest <= time && time <= e.Latest && e.Latest - e.Earliest <= 12.5e-6);
                Assert.IsTrue(e.MinimumRate <= -9.81 * time && e.MaximumRate >= -9.81 * time);
            }
            var uncertain = branch with { PositionError = 1e-8, AccelerationError = 1e-6 };
            var bounded = First([uncertain], horizon, 12.5e-6, 128);
            Assert.IsNotNull(bounded);
            Assert.IsTrue(bounded[0].Earliest <= System.Math.Sqrt(2 * (gap - 1e-8) / (9.81 + 1e-6)));
            Assert.IsTrue(bounded[0].Latest >= System.Math.Sqrt(2 * (gap + 1e-8) / (9.81 - 1e-6)));
            Assert.IsNull(First([uncertain, other], horizon, 12.5e-6, 128));
        }
    }

    [TestMethod]
    public void SimultaneousTransferAndUnresolvedCoverageAreAtomic()
    {
        var closing = Flight(1, 2, 0) with { NormalSpeed = -.2 };
        var opening = Flight(2, 0, 0) with { Acceleration = 9.81 };
        var events = First([closing, opening], .001, 50e-6, 64);
        Assert.IsNotNull(events);
        Assert.AreEqual(2, events.Length);
        Assert.IsFalse(events[0].Engaging);
        Assert.IsTrue(events[1].Engaging);
        Assert.AreEqual(0, events[1].Latest);
        Assert.IsNull(First([closing, opening with { Charts = [new(1, 12, 13)] }], .001, 50e-6, 64));
        Assert.IsNull(First([closing, closing], .001, 50e-6, 64));
        Assert.IsNull(First([Flight(1, 2, .003)], .03, 50e-6, 4));
        // Both endpoint gaps are positive, but the quadratic dips below zero.
        var dip = Flight(1, 0, .001) with { NormalSpeed = -1, Acceleration = 100 };
        var interior = First([dip], .02, 50e-6, 64);
        Assert.IsNotNull(interior);
        double firstRoot = (1 - System.Math.Sqrt(.8)) / 100;
        Assert.IsTrue(interior[0].Earliest <= firstRoot && firstRoot <= interior[0].Latest);
        Assert.IsNull(First([dip with { Gap = .005, PositionError = 1e-8 }], .02, 50e-6, 64));
        var clear = First([Flight(1, 0, .003)], .01, 50e-6, 64);
        Assert.IsNotNull(clear);
        Assert.AreEqual(0, clear.Length);
    }
}
