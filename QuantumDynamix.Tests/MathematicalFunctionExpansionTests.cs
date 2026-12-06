using System;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using M = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class MathematicalFunctionExpansionTests
{
    [TestMethod]
    public void BothAssembliesExposeTheApprovedStableIdentifiersAndValues()
    {
        string[] names = ["Linear", "Quadratic", "Cubic", "Quartic", "Quintic", "Sine", "Cosine", "Plateau", "Custom",
            "Exponential", "Circular", "Back", "Elastic", "Bounce", "CubicSmoothstep", "QuinticSmootherstep", "SmoothShoulder"];
        CollectionAssert.AreEqual(names, Enum.GetNames<EasingKind>());
        CollectionAssert.AreEqual(names, Enum.GetNames<MathEasingKind>());
        foreach (int index in Enumerable.Range(0, names.Length))
        {
            Assert.AreEqual(index, (int)Enum.Parse<EasingKind>(names[index]));
            Assert.AreEqual(index, (int)Enum.Parse<MathEasingKind>(names[index]));
        }
    }

    [TestMethod]
    [DataRow(EasingKind.CubicSmoothstep, 0.5, 1.5, 0.0, -12.0, 1)]
    [DataRow(EasingKind.QuinticSmootherstep, 0.5, 1.875, 0.0, -30.0, 2)]
    [DataRow(EasingKind.SmoothShoulder, 0.5, 2.1875, 0.0, -52.5, 3)]
    public void SmoothCurvesHaveDistinctJetsAndCorrectFlatness(EasingKind kind, double value,
        double d1, double d2, double d3, int flatOrder)
    {
        foreach (EasingDirection direction in Enum.GetValues<EasingDirection>())
        {
            var shape = new EasingFunction(kind, direction);
            Jet(shape.Evaluate(0.5), value, d1, d2, d3);
            for (int order = 1; order <= flatOrder; order++)
            {
                Assert.AreEqual(0, shape.Evaluate(0).Derivative(order));
                Assert.AreEqual(0, shape.Evaluate(1).Derivative(order));
            }
            Assert.IsEmpty(shape.Breakpoints);
        }
        double tiny = M.ScaleB(1, -30);
        Assert.IsTrue(new EasingFunction(kind).Evaluate(tiny).Value > 0);
    }

    [TestMethod]
    public void ExponentialHasContinuousNormalizedEndpointsAndAnAnalyticThirdDerivative()
    {
        double k = M.Log(4);
        var inward = EasingFunction.Exponential(k);
        var outward = EasingFunction.Exponential(k, EasingDirection.Out);
        Jet(inward.Evaluate(0.5), 1.0 / 3, 2 * k / 3, 2 * k * k / 3, 2 * k * k * k / 3);
        Jet(outward.Evaluate(0.5), 2.0 / 3, 2 * k / 3, -2 * k * k / 3, 2 * k * k * k / 3);
        double x = M.ScaleB(1, -60);
        Assert.AreEqual(4 * k * x / 3, outward.Evaluate(x).Value, 1e-32);
        Jet(EasingFunction.Exponential(double.Epsilon).Evaluate(0.25), 0.25, 1, 0, 0);
        var inOut = EasingFunction.Exponential(k, EasingDirection.InOut);
        Assert.AreEqual(1, inOut.Evaluate(0.5).DerivativeOrder);
        Assert.AreEqual(0, inward.Evaluate(0).Value);
        Assert.AreEqual(1, outward.Evaluate(1).Value);
    }

    [TestMethod]
    public void CircularReportsAnalyticInteriorAndFiniteDerivativePrefixAtSingularCoordinates()
    {
        var inward = new EasingFunction(EasingKind.Circular);
        Jet(inward.Evaluate(0.6), 0.2, 0.75, 1.953125, 5.4931640625);
        Assert.AreEqual(0, inward.Evaluate(1, EvaluationSide.Left).DerivativeOrder);
        Assert.ThrowsExactly<InvalidOperationException>(() => _ = inward.Evaluate(1).FirstDerivative);
        var outward = new EasingFunction(EasingKind.Circular, EasingDirection.Out);
        Assert.AreEqual(0, outward.Evaluate(0).DerivativeOrder);
        Assert.AreEqual(1, outward.Evaluate(double.Epsilon).DerivativeOrder);
        var inOut = new EasingFunction(EasingKind.Circular, EasingDirection.InOut);
        Assert.AreEqual(0.5, inOut.Evaluate(0.5).Value);
        Assert.AreEqual(0, inOut.Evaluate(0.5, EvaluationSide.Left).DerivativeOrder);
        Assert.AreEqual(0, inOut.Evaluate(0.5, EvaluationSide.Right).DerivativeOrder);
    }

    [TestMethod]
    public void BackShowsItsAnalyticStationaryUndershootAndReflection()
    {
        var inward = EasingFunction.Back(2);
        // 3x^3 - 2x^2 has interior critical point 4/9 and value -32/243 there.
        Jet(inward.Evaluate(4.0 / 9), -32.0 / 243, 0, 4, 18);
        var outward = EasingFunction.Back(2, EasingDirection.Out);
        Jet(outward.Evaluate(5.0 / 9), 1 + 32.0 / 243, 0, -4, 18);
        Assert.AreEqual(MathRangeStatus.Overshoots, FunctionDiagnostics.Range(outward, 0, 1).Status);
        Assert.IsTrue(FunctionDiagnostics.Range(inward, 0, 1).WitnessValue < 0);
    }

    [TestMethod]
    public void ElasticUsesContinuousNormalizationAndIndependentExponentialTrigDerivatives()
    {
        const double period = 0.25;
        double d = M.Log(2), w = 2 * M.PI / period, r = M.Pow(2, -period);
        var outward = EasingFunction.Elastic(d, period);
        double d1 = 2 * r * d;
        double d2 = 2 * r * (w * w - d * d);
        double d3 = 2 * r * (d * d * d - 3 * d * w * w);
        Jet(outward.Evaluate(period), 2 * (1 - r), d1, d2, d3, 2e-10);
        var inward = EasingFunction.Elastic(d, period, EasingDirection.In);
        Jet(inward.Evaluate(1 - period), 1 - 2 * (1 - r), d1, -d2, d3, 2e-10);
        Jet(outward.Evaluate(0), 0, 2 * d, 2 * (w * w - d * d), 2 * (d * d * d - 3 * d * w * w), 2e-10);
        Assert.AreEqual(1, outward.Evaluate(1).Value);
        Assert.IsTrue(outward.Evaluate(M.ScaleB(1, -60)).Value > 0);
        Assert.AreEqual(MathRangeStatus.Overshoots, FunctionDiagnostics.Range(outward, 0, 1).Status);
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => EasingFunction.Elastic(0, period));
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => EasingFunction.Elastic(d, double.Epsilon));
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => EasingFunction.Exponential(65));
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => EasingFunction.Back(double.PositiveInfinity));
    }

    [TestMethod]
    public void BouncePreservesSidedSlopeJumpsThroughAllDirectionsAndTransforms()
    {
        double join = 4.0 / 11;
        var outward = new EasingFunction(EasingKind.Bounce, EasingDirection.Out);
        Jet(outward.Evaluate(join, EvaluationSide.Left), 1, 5.5, 121.0 / 8, 0);
        Jet(outward.Evaluate(join, EvaluationSide.Right), 1, -2.75, 121.0 / 8, 0);
        Assert.AreEqual(0, outward.Evaluate(join).DerivativeOrder);
        Jet(outward.Evaluate(6.0 / 11), 0.75, 0, 121.0 / 8, 0);
        var inward = new EasingFunction(EasingKind.Bounce);
        Jet(inward.Evaluate(1 - join, EvaluationSide.Left), 0, -2.75, -121.0 / 8, 0);
        var inOut = new EasingFunction(EasingKind.Bounce, EasingDirection.InOut);
        Assert.HasCount(7, inOut.Breakpoints);
        Assert.AreEqual(1, inOut.Evaluate(0.5).DerivativeOrder);
        var remapped = ScalarFunctions.Remap(outward, 7, 11, -8, 3, true);
        double point = remapped.Breakpoints[^1];
        Jet(remapped.Evaluate(point, EvaluationSide.Left), -5, -5.5, -121.0 / 16, 0);
        Jet(remapped.Evaluate(point, EvaluationSide.Right), -5, 11, -121.0 / 16, 0);
        Assert.AreEqual(0, FunctionDiagnostics.Continuity(remapped)[^1].ContinuousOrder);
    }

    [TestMethod]
    public void PolynomialAndBothHermiteFactoriesRecoverIndependentPolynomials()
    {
        // At q=x-2, P=1-2q+3q²+4q³-5q⁴+q⁵.
        var p = ScalarFunctions.Polynomial(2, 4, [1, -2, 3, 4, -5, 1]);
        var h = ScalarFunctions.QuinticHermite(2, 4, 1, -7, -2, -22, 6, -26);
        // Distinct points exercise both endpoint-based evaluations and the midpoint.
        foreach (double q in new[] { 0.0, 0.25, 1.0, 1.5, 2.0 })
        {
            double value = 1 - 2 * q + 3 * q * q + 4 * M.Pow(q, 3) - 5 * M.Pow(q, 4) + M.Pow(q, 5);
            double d1 = -2 + 6 * q + 12 * q * q - 20 * M.Pow(q, 3) + 5 * M.Pow(q, 4);
            double d2 = 6 + 24 * q - 60 * q * q + 20 * M.Pow(q, 3);
            double d3 = 24 - 120 * q + 60 * q * q;
            Jet(p.Evaluate(q + 2), value, d1, d2, d3);
            Jet(h.Evaluate(q + 2), value, d1, d2, d3);
        }
        var cubic = ScalarFunctions.CubicHermite(-1, 1, 1, 11, 3, 15);
        Jet(cubic.Evaluate(0), 3, 3, 6, 12); // 1 + 3q - 3q² + 2q³, q=x+1.
    }

    [TestMethod]
    public void CompositionUsesTheThirdOrderChainRuleAndSidedCustomJets()
    {
        var outer = ScalarFunctions.Polynomial(0, 2, [0, 0, 1]);
        var inner = new CustomFunction(0, 1, (x, _) => new(x * x + x, 2 * x + 1, 2, 0));
        var composed = ScalarFunctions.Compose(outer, inner);
        Jet(composed.Evaluate(0.5), 0.5625, 3, 11, 24); // x⁴+2x³+x².
        var onlyValue = new CustomFunction(0, 1, (x, _) => new(x, derivativeOrder: 0));
        Assert.AreEqual(0, ScalarFunctions.Compose(outer, onlyValue).Evaluate(0.5).DerivativeOrder);
        Assert.IsNull(FunctionDiagnostics.Enclose(composed, 0, 1));
        Assert.AreEqual(MathRangeStatus.Unresolved, FunctionDiagnostics.Range(composed, -1, 5).Status);
        var circular = new EasingFunction(EasingKind.Circular, EasingDirection.Out);
        var constantAtSingularity = ScalarFunctions.Compose(circular, ScalarFunctions.Constant(0, 1, 0));
        Jet(constantAtSingularity.Evaluate(0.5), 0, 0, 0, 0);
    }

    [TestMethod]
    public void CompositionDistinguishesCrossingsTouchesPlateausAndAnIsolatedPoint()
    {
        var step = ScalarFunctions.Step(0, 1, 0.5, 2, 5);
        // 0.5 + (x-1/4)(x-3/4) crosses twice, with opposite sided values.
        var crossing = ScalarFunctions.Compose(step, ScalarFunctions.Polynomial(0, 1, [0.6875, -1, 1]));
        CollectionAssert.AreEqual(new[] { 0.25, 0.75 }, crossing.Breakpoints.ToArray());
        Assert.AreEqual(5, crossing.Evaluate(0.25).Value);
        Assert.AreEqual(5, crossing.Evaluate(0.25, EvaluationSide.Left).Value);
        Assert.AreEqual(2, crossing.Evaluate(0.25, EvaluationSide.Right).Value);
        Assert.AreEqual(2, crossing.Evaluate(0.75, EvaluationSide.Left).Value);
        Assert.AreEqual(5, crossing.Evaluate(0.75, EvaluationSide.Right).Value);
        // The following contacts share zero first derivative, but approach from different sides.
        var touchingAbove = ScalarFunctions.Compose(step, ScalarFunctions.Polynomial(0, 1, [0.75, -1, 1]));
        Jet(touchingAbove.Evaluate(0.5), 5, 0, 0, 0);
        Jet(touchingAbove.Evaluate(M.BitIncrement(0.5)), 5, 0, 0, 0);
        var touchingBelow = ScalarFunctions.Compose(step, ScalarFunctions.Polynomial(0, 1, [0.25, 1, -1]));
        Assert.AreEqual(0, touchingBelow.Evaluate(0.5).DerivativeOrder);
        Assert.AreEqual(5, touchingBelow.Evaluate(0.5).Value);
        Assert.AreEqual(2, touchingBelow.Evaluate(0.5, EvaluationSide.Left).Value);
        Assert.AreEqual(2, touchingBelow.Evaluate(0.5, EvaluationSide.Right).Value);
        Assert.AreEqual(-1, FunctionDiagnostics.Continuity(touchingBelow)[0].ContinuousOrder);
        var plateau = ScalarFunctions.Compose(step, new EasingFunction(EasingKind.Plateau));
        Jet(plateau.Evaluate(0.5), 5, 0, 0, 0);
        Assert.AreEqual(2, plateau.Evaluate(0.25, EvaluationSide.Left).Value);
        Assert.AreEqual(5, plateau.Evaluate(0.25, EvaluationSide.Right).Value);
        Assert.ThrowsExactly<ArgumentException>(() => ScalarFunctions.Piecewise([touchingBelow]));
        var wrapped = ScalarFunctions.Piecewise([touchingBelow], allowDiscontinuities: true);
        Assert.AreEqual(5, wrapped.Evaluate(0.5).Value);
    }

    [TestMethod]
    public void CustomCompositionCanCertifyAStationaryCrossing()
    {
        var step = ScalarFunctions.Step(0, 1, 0.5, -2, 2);
        var cubic = new CustomFunction(0, 1, (x, _) =>
        {
            double q = x - 0.5;
            return new(0.5 + q * q * q, 3 * q * q, 6 * q, 6);
        });
        Assert.ThrowsExactly<ArgumentException>(() => ScalarFunctions.Compose(step, cubic));
        var composed = ScalarFunctions.Compose(step, cubic, [new(0.5, 0.5, FunctionApproach.Below, FunctionApproach.Above)]);
        Assert.AreEqual(-2, composed.Evaluate(0.5, EvaluationSide.Left).Value);
        Assert.AreEqual(2, composed.Evaluate(0.5, EvaluationSide.Right).Value);
        Assert.ThrowsExactly<ArgumentException>(() =>
            ScalarFunctions.Compose(step, cubic, [new(0.25, 0.5, FunctionApproach.Below, FunctionApproach.Above)]));
        var timeline = new ScalarTimeline(ProfileDomain.Time, [composed], allowDiscontinuities: true);
        Assert.AreEqual(-1, timeline.ValidateContinuity(0)[0].ContinuousDerivativeOrder);
    }

    [TestMethod]
    public void AffineValueAndDerivativeScalingUsesPhysicalUnitsAndRetainsFinitePrefix()
    {
        var polynomial = ScalarFunctions.Polynomial(0, 2, [1, 2, 3, 4]);
        var reversed = ScalarFunctions.Remap(polynomial, 10, 18, scale: -2, offset: 33, reverse: true);
        Jet(reversed.Evaluate(14), 13, 10, -3.75, 0.75);
        var shortDomain = ScalarFunctions.Remap(polynomial, 0, 1e-110, scale: 0.5);
        Assert.AreEqual(2, shortDomain.Evaluate(0).DerivativeOrder);
        Assert.ThrowsExactly<InvalidOperationException>(() => _ = shortDomain.Evaluate(0).ThirdDerivative);
        Assert.ThrowsExactly<ArgumentException>(() => ScalarFunctions.Remap(polynomial, 0, double.Epsilon));
        var step = ScalarFunctions.Step(0, 1, 0.5, 2, 5);
        var reverseStep = ScalarFunctions.Remap(step, -2, 8, reverse: true);
        Assert.AreEqual(5, reverseStep.Evaluate(3).Value);
        Assert.AreEqual(5, reverseStep.Evaluate(3, EvaluationSide.Left).Value);
        Assert.AreEqual(2, reverseStep.Evaluate(3, EvaluationSide.Right).Value);
    }

    [TestMethod]
    [DataRow(EasingKind.Exponential)]
    [DataRow(EasingKind.Circular)]
    [DataRow(EasingKind.Back)]
    [DataRow(EasingKind.Elastic)]
    [DataRow(EasingKind.Bounce)]
    [DataRow(EasingKind.CubicSmoothstep)]
    [DataRow(EasingKind.QuinticSmootherstep)]
    [DataRow(EasingKind.SmoothShoulder)]
    public void FamilyEnclosuresContainSamplesUnderReversalOvershootAndNegativeAmplitude(EasingKind kind)
    {
        foreach (EasingDirection direction in Enum.GetValues<EasingDirection>())
        {
            var shape = new EasingFunction(kind, direction);
            var remapped = ScalarFunctions.Remap(shape, -4, 20, -7, 5, true);
            var segment = new FunctionSegment(-4, 20, shape, -7, 5);
            CheckEnclosure(remapped);
            CheckEnclosure(segment);
        }
    }

    [TestMethod]
    public void EnclosuresCoverPiecewiseAndCompositionWithMappedJumpsAndStationaryExtrema()
    {
        var inner = ScalarFunctions.Polynomial(0, 1, [0.6875, -1, 1]);
        var step = ScalarFunctions.Step(-1, 2, 0.5, -4, 6);
        var composed = ScalarFunctions.Compose(step, inner);
        var transformed = ScalarFunctions.Remap(composed, 2, 5, -3, 0.5, true);
        var piecewise = ScalarFunctions.Piecewise([ScalarFunctions.Constant(0, 2, 0), transformed], true);
        CheckEnclosure(piecewise);
        CheckEnclosure(ScalarFunctions.QuinticHermite(-3, 5, 4, 12, -3, 2, 1, -2));
        MathRange full = FunctionDiagnostics.Enclose(piecewise, 0, 5)!.Value;
        Assert.IsTrue(full.Lower <= -17.5 && full.Upper >= 12.5);
        Assert.AreEqual(MathRangeStatus.WithinLimits, FunctionDiagnostics.Range(piecewise, -18, 13).Status);
    }

    [TestMethod]
    [DataRow(0.015625, 0.015625)]
    [DataRow(0.015625, 64.0)]
    [DataRow(64.0, 0.015625)]
    [DataRow(64.0, 64.0)]
    public void ElasticPointRangesEncloseRepresentedValuesAtParameterLimits(double damping, double period)
    {
        foreach (EasingDirection direction in Enum.GetValues<EasingDirection>())
        {
            var elastic = EasingFunction.Elastic(damping, period, direction);
            for (int i = 0; i <= 512; i++)
            {
                double x = i / 512.0;
                MathRange? bound = FunctionDiagnostics.Enclose(elastic, x, x);
                Assert.IsNotNull(bound);
                double y = elastic.Evaluate(x).Value;
                Assert.IsTrue(y >= bound.Value.Lower && y <= bound.Value.Upper,
                    $"{direction} {x:R} gives {y:R}, outside {bound.Value}.");
            }
        }
    }

    private static void CheckEnclosure(IScalarFunction function)
    {
        double width = function.Maximum - function.Minimum;
        for (int i = 0; i < 16; i++)
        {
            double minimum = function.Minimum + width * (i / 16.0);
            double maximum = function.Minimum + width * ((i + 1) / 16.0);
            MathRange? bound = FunctionDiagnostics.Enclose(function, minimum, maximum);
            Assert.IsNotNull(bound, $"Expected an enclosure over [{minimum:R},{maximum:R}].");
            foreach (double point in Enumerable.Range(0, 65).Select(n => minimum + (maximum - minimum) * (n / 64.0))
                .Concat(function.Breakpoints.Where(x => x >= minimum && x <= maximum)))
            {
                foreach (EvaluationSide side in Enum.GetValues<EvaluationSide>())
                {
                    double value = function.Evaluate(point, side).Value;
                    Assert.IsTrue(value >= bound.Value.Lower && value <= bound.Value.Upper,
                        $"{value:R} at {point:R} ({side}) outside [{bound.Value.Lower:R},{bound.Value.Upper:R}].");
                }
            }
        }
    }

    private static void Jet(ScalarJet actual, double value, double first, double second, double third, double tolerance = 2e-12)
    {
        Assert.AreEqual(3, actual.DerivativeOrder);
        Assert.AreEqual(value, actual.Value, tolerance);
        Assert.AreEqual(first, actual.FirstDerivative, tolerance);
        Assert.AreEqual(second, actual.SecondDerivative, tolerance);
        Assert.AreEqual(third, actual.ThirdDerivative, tolerance);
    }
}
