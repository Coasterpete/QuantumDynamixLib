using Microsoft.VisualStudio.TestTools.UnitTesting;
using static QuantumDynamix.Physics.CircularContactCoverage;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class CircularContactCoverageTests
{
    // Outer contact locus at 10.25 m. The chord starts and ends clear.
    private static Flight Chord(int wheel) => new(wheel, 2, 1, [new(8, -1, 1), new(3, -.5, .5)],
        10, .125, new(.125, .02, .06), 10.24, -1, 0, 4);

    [TestMethod]
    public void HiddenCrossingEnclosesIndependentChordAndRate()
    {
        double y = System.Math.Sqrt((10.25 - 10.24) * (10.25 + 10.24));
        double time = (1 - y) / 4;
        foreach (double step in new[] { .001, .0005, .00025 })
        {
            var f = Chord(3);
            var batch = First([f, Chord(1), Chord(4) with { X = 10.249 }], .5, step / 20, 256);
            Assert.IsNotNull(batch);
            Assert.AreEqual(2, batch.Length);
            Assert.AreEqual(1, batch[0].Wheel);
            Assert.AreEqual(3, batch[0].Owner);
            foreach (var e in batch)
            {
                Assert.IsTrue(e.Earliest <= time && time <= e.Latest && e.Latest - e.Earliest <= step / 20);
                Assert.IsTrue(e.MinimumRate <= -4 * y / 10.25 && e.MaximumRate >= -4 * y / 10.25);
            }
            var uncertain = f with { PositionError = 1e-8, VelocityError = 1e-8 };
            var one = First([uncertain], .5, step / 20, 128);
            Assert.IsNotNull(one);
            foreach (double x in new[] { f.X - 1e-8, f.X + 1e-8 })
            {
                double arrival = (1 - System.Math.Sqrt((10.25 - x) * (10.25 + x))) / 4;
                Assert.IsTrue(one[0].Earliest <= arrival && arrival <= one[0].Latest);
            }
            Assert.IsNull(First([uncertain, Chord(2)], .5, step / 20, 256));
        }
    }

    [TestMethod]
    public void ReleasePrecedesEngagementAndUncertainBatchesRefuse()
    {
        var touch = Chord(1) with { X = 10.25, Y = 0, Vx = -1 };
        var swap = First([touch, touch with { Wheel = 2, Vx = 1 }], .001, 1e-6, 32);
        Assert.IsNotNull(swap);
        Assert.AreEqual(2, swap.Length);
        Assert.IsFalse(swap[0].Engaging);
        Assert.IsTrue(swap[1].Engaging);
        Assert.AreEqual(0, swap[1].Latest);
        Assert.AreEqual(0, First([Chord(1) with { X = 10.26 }], .5, 1e-6, 64)!.Length);
        Assert.IsNull(First([Chord(1) with { X = 10.25 }], .5, 1e-6, 64));
        Assert.IsNull(First([Chord(1) with { Sectors = [new(0, 0, 1)] }], .5, 1e-6, 64));
        Assert.IsNull(First([Chord(1), Chord(1)], .5, 1e-6, 128));
        Assert.IsNull(First([Chord(1)], .5, 1e-6, 4));
        Assert.IsNull(First([Chord(1) with { Tread = new(.125, .02, .2) }], .5, 1e-6, 64));
    }
}
