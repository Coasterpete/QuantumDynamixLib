using System;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class SplineStabilityTests
{
    [TestMethod]
    [DataRow(1e-6)]
    [DataRow(1e-10)]
    [DataRow(1e-12)]
    [DataRow(1e-14)]
    [DataRow(1e-16)]
    [DataRow(1e-200)]
    [DataRow(1e200)]
    public void RationalLineHasUnitLength(double w)
    {
        var curve = SplineCurve3d.Clamped([Vector3d.Zero, Vector3d.UnitX], 1, [1, w]);
        var measurement = SplineMeasurements.CurveLength(curve, 0, 1);
        var map = new ArcLengthMap(curve);
        Assert.AreEqual(1, map.Length, 1e-10);
        Assert.AreEqual(GeometryStop.Complete, measurement.Stop);
        Assert.AreEqual(1, measurement.Value!.Value, 1e-10);
        double u = 0.75;
        double x = w * u / (1 - u + w * u);
        Assert.AreEqual(x, map.StationAt(u), x * 1e-14);
        Assert.AreEqual(x, SplineMeasurements.CurveLength(curve, 0, u).Value!.Value, x * 1e-14);
    }

    [TestMethod]
    public void ConstantQuinticHasNoDirection()
    {
        var curve = SplineCurve3d.Clamped(Enumerable.Repeat(Vector3d.UnitY, 6));
        var length = SplineMeasurements.CurveLength(curve, 0, 1);
        Assert.AreEqual(0.0, length.Value!.Value);
        Assert.ThrowsExactly<InvalidOperationException>(() => CurveGeometry.Evaluate(curve, 0.3));
        Assert.ThrowsExactly<ArgumentException>(() => new ArcLengthMap(curve));
    }

    [TestMethod]
    [DataRow(1000.0)]
    [DataRow(1e6)]
    [DataRow(1e9)]
    public void StraightLineStaysStraight(double y)
    {
        var curve = SplineCurve3d.Clamped(Enumerable.Range(0, 6).Select(i => new Vector3d(i / 5.0, y, 0)));
        Assert.AreEqual(0.0, CurveGeometry.Evaluate(curve, 0.1).Curvature);
    }

    [TestMethod]
    public void ZeroChordCanHideBothBoundaryLayers()
    {
        const double w = 1e16;
        var curve = SplineCurve3d.Clamped([Vector3d.Zero, Vector3d.UnitX, Vector3d.Zero], 2, [1, w, 1]);
        double expected = 2 * (w / (1 + w));
        Assert.AreEqual(expected, new ArcLengthMap(curve).Length, 1e-9);
        Assert.AreEqual(expected, SplineMeasurements.CurveLength(curve, 0, 1).Value!.Value, 1e-9);
    }

    [TestMethod]
    [DataRow(1e-30)]
    [DataRow(1e30)]
    public void ProjectiveChangePreservesQuarterCircle(double k)
    {
        // Substitution t = ku / (1-u+ku) multiplies Bernstein weight i by k^i.
        var curve = SplineCurve3d.Clamped([Vector3d.UnitX, new(1, 1, 0), Vector3d.UnitY],
            2, [1, k / System.Math.Sqrt(2), k * k]);
        var map = new ArcLengthMap(curve);
        Assert.AreEqual(System.Math.PI / 2, map.Length, 1e-9);
        Assert.AreEqual(System.Math.PI / 2, SplineMeasurements.CurveLength(curve, 0, 1).Value!.Value, 1e-9);
        if (k > 1)
        {
            double u = 1 / (1 + k);
            Assert.AreEqual(System.Math.PI / 4, map.StationAt(u), 1e-9);
        }
        var tinyBudget = new QuadratureSettings(maximumEvaluations: 15);
        var limited = SplineMeasurements.CurveLength(curve, 0, 1, tinyBudget);
        Assert.AreNotEqual(GeometryStop.Complete, limited.Stop);
        Assert.IsNull(limited.Value);
        Assert.IsTrue(limited.Evaluations <= 15);
        Assert.ThrowsExactly<NumericalConvergenceException>(() => new ArcLengthMap(curve, tinyBudget));
    }

    [TestMethod]
    public void TranslatedRationalJetsPreserveDifferentialGeometry()
    {
        Vector3d[] points = [default, new(1, 3, 2), new(2, 4, -2), new(3, 2, 5), new(4, 1, 0)];
        var offset = new Vector3d(1e9, -1e9, 1e9);
        var definition = SplineDefinition.Clamped(5, 3, [1, 2, 1, 3, 2]);
        var original = new SplineCurve3d(definition, points);
        var shifted = new SplineCurve3d(definition, points.Select(p => p + offset));
        foreach (double u in new[] { 0.0, 0.17, 0.63, 1.0 })
        {
            var a = original.Evaluate(u);
            var b = shifted.Evaluate(u);
            TestMath.Near(a.Position, b.Position - offset, 3e-7);
            for (int i = 1; i <= 3; i++) { Assert.AreEqual(a.Derivative(i), b.Derivative(i)); }
            var g = CurveGeometry.Evaluate(original, u);
            var h = CurveGeometry.Evaluate(shifted, u);
            Assert.AreEqual(g.Tangent, h.Tangent);
            Assert.AreEqual(g.CurvatureVector, h.CurvatureVector);
            Assert.AreEqual(g.CurvatureStationDerivative, h.CurvatureStationDerivative);
            Assert.AreEqual(g.Torsion, h.Torsion);
        }
        Assert.AreEqual(new ArcLengthMap(original).Length, new ArcLengthMap(shifted).Length);
    }

    [TestMethod]
    public void ConstantRationalJetsAndGenuineTinyMotionRemainDistinct()
    {
        var p = new Vector3d(1e9, -1, 2);
        var definition = SplineDefinition.Clamped(4, 3, [1, 1e-16, 3, 1]);
        var curve = new SplineCurve3d(definition, Enumerable.Repeat(p, 4));
        var scalar = new ScalarSpline(definition, Enumerable.Repeat(p.X, 4));
        var jets = new CurveJet3d[3];
        curve.EvaluateBatch([0, 0.31, 1], jets);
        foreach (var jet in jets)
        {
            Assert.AreEqual(p, jet.Position);
            for (int i = 1; i <= 3; i++)
            {
                Assert.AreEqual(Vector3d.Zero, jet.Derivative(i));
                Assert.AreEqual(0.0, scalar.Evaluate(0.31).Derivative(i));
            }
        }
        var tiny = SplineCurve3d.Clamped([default, new(1e-100, 0, 0)], 1);
        Assert.AreEqual(1e-100, new ArcLengthMap(tiny).Length);
        Assert.AreEqual(Vector3d.UnitX, CurveGeometry.Evaluate(tiny, 0.2).Tangent);
    }

    [TestMethod]
    public void RepeatedKnotsPreserveSidedExcursionsWithoutBridgingJumps()
    {
        var d = new SplineDefinition(2, [0, 0, 0, 1, 1, 2, 2, 2, 3, 3, 3],
            [1, 1e18, 1, 1e-18, 1, 1, 1, 1]);
        var curve = new SplineCurve3d(d, [default, Vector3d.UnitX, default, Vector3d.UnitY, new(0, 2, 0),
            new(100, 0, 0), new(101, 0, 0), new(102, 0, 0)]);
        Assert.AreEqual(6, SplineMeasurements.CurveLength(curve, 0, 3).Value!.Value, 1e-9);
        Assert.AreEqual(3, SplineMeasurements.CurveLength(curve, 0.5, 2).Value!.Value, 1e-9);
        Assert.ThrowsExactly<ArgumentException>(() => new ArcLengthMap(curve));
    }

    [TestMethod]
    public void PeriodicRationalCurvePreservesStationsAfterTranslation()
    {
        Vector3d[] square = [default, Vector3d.UnitX, new(1, 1, 0), Vector3d.UnitY];
        double[] weights = [1, 8, 2, 4];
        var original = SplineCurve3d.Periodic(square, 2, weights);
        var moved = SplineCurve3d.Periodic(square.Select(p => p + new Vector3d(1e9, 0, -1e9)), 2, weights);
        var map = new ArcLengthMap(original);
        var translated = new ArcLengthMap(moved);
        Assert.AreEqual(map.Length, translated.Length);
        Assert.AreEqual(map.Length, SplineMeasurements.CurveLength(moved, 0, 1).Value!.Value, 1e-9);
        foreach (double u in new[] { 0.0, 0.17, 0.25, 0.69, 1.0 })
        {
            Assert.AreEqual(map.StationAt(u), translated.StationAt(u));
            Assert.AreEqual(u, translated.Invert(map.StationAt(u)).Parameter, 1e-8);
        }
    }

    [TestMethod]
    public void FullLinearSpansSupportSmallestWeightAndArbitraryKnotDomain()
    {
        var definition = new SplineDefinition(1, [-2, -2, 3, 7, 7], [double.Epsilon, 1, double.Epsilon]);
        var line = new SplineCurve3d(definition, [default, new(3, 4, 0), new(3, 4, 2)]);
        Assert.AreEqual(7, new ArcLengthMap(line).Length);
        Assert.AreEqual(7, SplineMeasurements.CurveLength(line, -2, 7).Value!.Value);
    }

    [TestMethod]
    public void ShortPrefixOfResolvedSpanIntegratesSpeedDespiteRoundedPositions()
    {
        var d = new SplineDefinition(2, [0, 0, 0, 0.5, 1, 1, 1]);
        var curve = new SplineCurve3d(d, [new(1e9, 0, 0), new(1e9 + 1, 0, 0),
            new(1e9 + 3, 0, 0), new(1e9 + 4, 0, 0)]);
        double b = System.Math.BitIncrement(0.5);
        var result = SplineMeasurements.CurveLength(curve, 0.5, b);
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        Assert.AreEqual(4 * (b - 0.5), result.Value!.Value, 1e-29);
    }

    [TestMethod]
    public void SubUlpParameterLayerOnOffsetDomainRetainsLength()
    {
        double a = 1e12, b = System.Math.BitIncrement(a);
        var d = new SplineDefinition(2, [a, a, a, b, b, b], [1, 1e20, 1]);
        var curve = new SplineCurve3d(d, [default, Vector3d.UnitX, default]);
        var map = new ArcLengthMap(curve);
        Assert.AreEqual(2, map.Length, 1e-9);
        Assert.AreEqual(2, SplineMeasurements.CurveLength(curve, a, b).Value!.Value, 1e-9);
        Assert.ThrowsExactly<NumericalConvergenceException>(() => map.Invert(1));
        var cancelled = SplineMeasurements.CurveLength(curve, a, b, cancellationToken: new(true));
        Assert.AreEqual(GeometryStop.Cancelled, cancelled.Stop);
        Assert.IsNull(cancelled.Value);
    }

    [TestMethod]
    public void ScalarTranslationPreservesEveryDerivativeRow()
    {
        double[] coefficients = [1, -2, 7, 3, 9, -5];
        var original = ScalarSpline.Clamped(coefficients, 5);
        var moved = ScalarSpline.Clamped(coefficients.Select(c => c + 1e12), 5);
        for (int i = 1; i <= 3; i++)
        {
            Assert.AreEqual(original.Evaluate(0.3).Derivative(i), moved.Evaluate(0.3).Derivative(i));
        }
    }

    [TestMethod]
    public void RationalLineInversionChecksRepresentableStation()
    {
        var map = new ArcLengthMap(SplineCurve3d.Clamped([default, Vector3d.UnitX], 1, [1e-100, 1]));
        Assert.AreEqual(1e-100, map.Invert(0.5).Parameter, 1e-108);
        var reversed = new ArcLengthMap(SplineCurve3d.Clamped([default, Vector3d.UnitX], 1, [1, 1e-100]));
        Assert.ThrowsExactly<NumericalConvergenceException>(() => reversed.Invert(0.5));
    }
}
