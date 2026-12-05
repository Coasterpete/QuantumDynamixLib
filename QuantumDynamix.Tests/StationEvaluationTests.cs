using System;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class StationEvaluationTests
{
    [TestMethod]
    public void SpatialBatchMatchesSidedScalarJetsAtARepeatedKnotAndItsNeighbours()
    {
        var curve = new SplineCurve3d(new SplineDefinition(2, [0, 0, 0, 0.5, 0.5, 1, 1, 1], [1, 0.7, 1, 1.3, 1]),
            [new(0, 0, 0), new(1, 0.2, 0), new(2, 0.5, 0), new(3, 2, 0), new(4, 3, 0)]);
        double[] parameters = [1, 0.5, System.Math.BitDecrement(0.5), 0, System.Math.BitIncrement(0.5), 0.5];
        CompareJets(curve, parameters);
        Assert.AreEqual(0, curve.Evaluate(0.5).DerivativeOrder);
        Assert.AreNotEqual(curve.Evaluate(0.5, EvaluationSide.Left).FirstDerivative,
            curve.Evaluate(0.5, EvaluationSide.Right).FirstDerivative);
        Assert.ThrowsExactly<ArgumentException>(() => curve.EvaluateBatch(parameters, new CurveJet3d[1], EvaluationSide.Right, 1));

        var map = new ArcLengthMap(curve);
        double join = map.StationAt(0.5);
        double[] stations = [0, 0.41 * join, join, 0.7 * map.Length, map.Length, 0.2 * join, join, 0];
        var inversions = new ArcLengthInversion[stations.Length + 1];
        inversions[^1] = new(99, 99, 99, 99);
        map.InvertBatch(stations, inversions);
        for (int i = 0; i < stations.Length; i++)
        {
            Assert.AreEqual(map.Invert(stations[i]), inversions[i]);
        }
        Assert.AreEqual(0.5, inversions[2].Parameter);
        Assert.AreEqual(0, inversions[2].Iterations);
        Assert.AreEqual(new ArcLengthInversion(99, 99, 99, 99), inversions[^1]);
        Assert.ThrowsExactly<ArgumentException>(() => map.InvertBatch(stations, new ArcLengthInversion[1]));
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => map.InvertBatch([double.NaN], new ArcLengthInversion[1]));

        // At an adjacent station the reference can exhaust the representable quadrature bracket.
        foreach (double adjacent in new[] { System.Math.BitDecrement(join), System.Math.BitIncrement(join) })
        {
            ArcLengthInversion expected;
            try
            {
                expected = map.Invert(adjacent);
            }
            catch (NumericalConvergenceException referenceFailure)
            {
                var batchFailure = Assert.ThrowsExactly<NumericalConvergenceException>(
                    () => map.InvertBatch([join, adjacent], inversions));
                Assert.AreEqual(referenceFailure.Message, batchFailure.Message);
                Assert.AreEqual(referenceFailure.Iterations, batchFailure.Iterations);
                Assert.AreEqual(referenceFailure.Residual, batchFailure.Residual);
                continue;
            }
            map.InvertBatch([join, adjacent], inversions);
            Assert.AreEqual(expected, inversions[1]);
        }

        map.InvertBatch(stations, inversions);
        var resolved = inversions[..stations.Length].Select(inversion => inversion.Parameter).ToArray();
        CompareJets(curve, resolved);
    }

    [TestMethod]
    public void SpatialBatchPreservesPeriodicSeamAndRequestedDerivativeOrder()
    {
        var curve = SplineCurve3d.Periodic(
            [new(1, 0, 0), new(0.5, 1, 1), new(-0.5, 1, 0), new(-1, 0, 1), new(-0.5, -1, 0), new(0.5, -1, 1)],
            3, [1, 0.8, 1.2, 1, 0.8, 1.2]);
        double a = curve.Minimum;
        double b = curve.Maximum;
        CompareJets(curve, [a, System.Math.BitIncrement(a), 0.5, System.Math.BitDecrement(b), b, a]);
        Assert.AreEqual(2, curve.Evaluate(a).DerivativeOrder);
        Assert.AreEqual(2, curve.Evaluate(b).DerivativeOrder);
        var map = new ArcLengthMap(curve);
        var result = new ArcLengthInversion[2];
        map.InvertBatch([map.Length, 0], result);
        Assert.AreEqual(b, result[0].Parameter);
        Assert.AreEqual(a, result[1].Parameter);
    }

    [TestMethod]
    public void ArcLengthTangentPathRetainsFullJetFailureForExtremeKnots()
    {
        const double end = 1e-110;
        var curve = new SplineCurve3d(new SplineDefinition(3, [0, 0, 0, 0, end, end, end, end]),
            [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(4, 0, 0)]);

        Assert.IsFalse(curve.Definition.SupportsReducedSpatialJet);
        Assert.IsTrue(curve.Evaluate(end / 2, EvaluationSide.Right, 1).FirstDerivative.Length > 0);
        Assert.ThrowsExactly<ArithmeticException>(() => curve.Evaluate(end / 2, EvaluationSide.Right));
        Assert.ThrowsExactly<ArithmeticException>(() => new ArcLengthMap(curve));
    }

    [TestMethod]
    public void BuiltInZeroAccelerationMatchesQuadratureAtLowPositiveSpeed()
    {
        const double speed = 0.0005;
        const double end = 0.125;
        var zero = Profile(FunctionSegment.Transition(0, end, 0, 0));
        var custom = Profile(new CustomFunction(0, end, (_, _) => new(0)));
        var settings = new DistanceTrajectorySettings(1e-8, 1e-9, 32, 100_000);
        var optimized = zero.IntegrateDistance(speed, settings);
        var reference = custom.IntegrateDistance(speed, settings, (_, _, _) => new(0, 0));

        foreach (double s in new[] { 0d, System.Math.BitIncrement(0d), 0.01234, end / 2, System.Math.BitDecrement(end), end })
        {
            // The first subnormal has no representable positive per-query error budget.
            if (s == double.Epsilon)
            {
                Assert.ThrowsExactly<TrajectoryException>(() => optimized.Sample(s));
                Assert.ThrowsExactly<TrajectoryException>(() => reference.Sample(s));
                continue;
            }
            Assert.AreEqual(reference.Sample(s), optimized.Sample(s));
            Assert.AreEqual(s / speed, optimized.Sample(s).ElapsedSeconds, 2e-13);
        }
    }

    [TestMethod]
    public void ZeroAccelerationPreservesWorkFailureAndCustomEnclosureChecks()
    {
        var zero = Profile(FunctionSegment.Transition(0, 10, 0, 0));
        var insufficient = new DistanceTrajectorySettings(1e-9, 1e-9, 32, 255);
        var ex = Assert.ThrowsExactly<TrajectoryException>(() => zero.IntegrateDistance(20, insufficient));
        Assert.AreEqual(TrajectoryFailureCode.NumericalBudgetExceeded, ex.Code);
        Assert.AreEqual(241, ex.WorkUsed);

        var custom = Profile(new CustomFunction(0, 10, (s, _) => new(s == 5 ? 1 : 0)));
        var settings = new DistanceTrajectorySettings(1e-9, 1e-9, 32, 100_000);
        ex = Assert.ThrowsExactly<TrajectoryException>(() => custom.IntegrateDistance(20, settings, (_, _, _) => new(0, 0)));
        Assert.AreEqual(TrajectoryFailureCode.InvalidAccelerationBounds, ex.Code);
        Assert.AreEqual(5, ex.StartCoordinate);
    }

    private static LongitudinalAccelerationProfile Profile(IScalarFunction acceleration) =>
        HeartlineReconstructionFixtures.MotionProfile(new(ProfileDomain.Distance, [acceleration]));

    private static void CompareJets(SplineCurve3d curve, double[] parameters)
    {
        var destination = new CurveJet3d[parameters.Length];
        foreach (EvaluationSide side in Enum.GetValues<EvaluationSide>())
        {
            for (int order = 0; order <= 3; order++)
            {
                curve.EvaluateBatch(parameters, destination, side, order);
                for (int i = 0; i < parameters.Length; i++)
                {
                    CurveJet3d reference = curve.Evaluate(parameters[i], side);
                    int available = System.Math.Min(order, reference.DerivativeOrder);
                    Assert.AreEqual(available, destination[i].DerivativeOrder);
                    for (int derivative = 0; derivative <= available; derivative++)
                    {
                        Assert.AreEqual(reference.Derivative(derivative), destination[i].Derivative(derivative));
                    }
                }
            }
        }
    }
}
