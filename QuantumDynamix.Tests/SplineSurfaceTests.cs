using System;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class SplineSurfaceTests
{
    [TestMethod]
    public void BilinearSaddleUsesIndependentDomainsAndMatchesKnownCurvature()
    {
        var uAxis = new SplineSurfaceAxis(1, [2, 2, 4, 4]);
        var vAxis = new SplineSurfaceAxis(1, [-1, -1, 3, 3]);
        var surface = new SplineSurface3d(uAxis, vAxis, [default, new(2, 0, 0), new(0, 4, 0), new(2, 4, 8)]);
        SurfaceJet3d sample = surface.Evaluate(3.25, 1.5);
        TestMath.Near(new(1.25, 2.5, 3.125), sample.Position, 1e-13);
        TestMath.Near(new(1, 0, 2.5), sample.Derivative(1, 0), 1e-13);
        TestMath.Near(new(0, 1, 1.25), sample.Derivative(0, 1), 1e-13);
        TestMath.Near(Vector3d.UnitZ, sample.Derivative(1, 1), 1e-13);
        Assert.AreEqual(Vector3d.Zero, sample.Derivative(2, 0));
        Assert.AreEqual(Vector3d.Zero, sample.Derivative(0, 2));

        var geometry = SurfaceGeometry.Evaluate(surface.Evaluate(2, -1), new(0, 0, 1e-12));
        Assert.AreEqual(SurfaceGeometryStatus.Regular, geometry.Status);
        Assert.AreEqual(Vector3d.UnitZ, geometry.Normal);
        Assert.AreEqual(new SurfaceForm2d(1, 0, 1), geometry.FirstForm);
        Assert.AreEqual(new SurfaceForm2d(0, 1, 0), geometry.SecondForm);
        Assert.AreEqual(-1, geometry.Curvatures!.Value.MinimumPrincipal, 1e-13);
        Assert.AreEqual(1, geometry.Curvatures.Value.MaximumPrincipal, 1e-13);
        Assert.AreEqual(-1 / System.Math.Pow(1 + 1.25 * 1.25 + 2.5 * 2.5, 2),
            SurfaceGeometry.Evaluate(sample, new(0, 0, 1e-12)).Curvatures!.Value.Gaussian, 1e-13);
    }

    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void RationalCylinderAndSphereHaveAnalyticPositionNormalsAndCurvature(bool sphere)
    {
        var surface = CircularPatch(sphere);
        var sample = surface.Evaluate(0.38, 0.27);
        var geometry = SurfaceGeometry.Evaluate(sample, new(1e-12, 1e-12, 1e-12));
        Assert.AreEqual(SurfaceGeometryStatus.Regular, geometry.Status);
        Vector3d radius = sphere ? sample.Position : new(sample.Position.X, sample.Position.Y, 0);
        Assert.AreEqual(5, radius.Length, 1e-12);
        TestMath.Near(radius.Normalized(), geometry.Normal!.Value, 2e-13);
        Assert.AreEqual(-0.2, geometry.Curvatures!.Value.MinimumPrincipal, 1e-13);
        Assert.AreEqual(sphere ? -0.2 : 0, geometry.Curvatures.Value.MaximumPrincipal, 1e-13);
        Assert.AreEqual(sphere ? 0.04 : 0, geometry.Curvatures.Value.Gaussian, 1e-13);
        Assert.AreEqual(sphere ? -0.2 : -0.1, geometry.Curvatures.Value.Mean, 1e-13);
        if (sphere)
        {
            var pole = SurfaceGeometry.Evaluate(surface.Evaluate(0.38, 1), new(1e-12, 1e-12, 1e-12));
            Assert.AreEqual(SurfaceGeometryStatus.SingularTangentFrame, pole.Status);
            Assert.IsNull(pole.Normal);
            TestMath.Near(new(0, 0, 5), pole.Jet.Position, 1e-13);
            Assert.IsTrue(pole.Jet.Derivative(0, 1).Length > 1);
        }
    }

    [TestMethod]
    [DataRow(SurfaceDirection.U)]
    [DataRow(SurfaceDirection.V)]
    public void RationalRefinementSplitAndIsocurvePreserveTensorProduct(SurfaceDirection axis)
    {
        var source = CircularPatch(true);
        var inserted = source.InsertKnot(axis, 0.35, 3);
        var (left, right) = inserted.Split(axis, 0.35);
        foreach (double u in new[] { 0, 0.17, 0.35, 0.68, 1 })
        {
            foreach (double v in new[] { 0, 0.33, 0.35, 0.75, 1 })
            {
                double variable = axis == SurfaceDirection.U ? u : v;
                var piece = variable <= 0.35 ? left : right;
                var expected = source.Evaluate(u, v, EvaluationSide.Right, EvaluationSide.Right);
                var actual = piece.Evaluate(u, v, EvaluationSide.Right, EvaluationSide.Right);
                TestMath.Near(expected.Position, actual.Position, 2e-13);
                TestMath.Near(expected.Derivative(1, 1), actual.Derivative(1, 1), 1e-11);
            }
        }
        var iso = inserted.ExtractIsoCurve(axis, 0.3);
        double u0 = axis == SurfaceDirection.U ? 0.3 : 0.6;
        double v0 = axis == SurfaceDirection.V ? 0.3 : 0.6;
        TestMath.Near(source.EvaluatePosition(u0, v0), iso.Evaluate(0.6).Position, 1e-13);
    }

    [TestMethod]
    public void RepeatedKnotsSelectSidesIndependently()
    {
        var axis = new SplineSurfaceAxis(1, [0, 0, 0.5, 0.5, 1, 1]);
        var points = from y in new[] { 0, 1, 4, 5 }
                     from x in new[] { 0, 1, 4, 5 }
                     select new Vector3d(x, y, 0);
        var surface = new SplineSurface3d(axis, axis, points);
        var selected = surface.Evaluate(0.5, 0.5, EvaluationSide.Left, EvaluationSide.Right);
        Assert.AreEqual(new Vector3d(1, 4, 0), selected.Position);
        Assert.AreEqual(new Vector3d(2, 0, 0), selected.Derivative(1, 0));
        Assert.AreEqual(new Vector3d(0, 2, 0), selected.Derivative(0, 1));
        var automatic = surface.Evaluate(0.5, 0.5);
        Assert.AreEqual(new Vector3d(4, 4, 0), automatic.Position);
        Assert.IsFalse(automatic.HasDerivative(1, 1));
        Assert.ThrowsExactly<InvalidOperationException>(() => automatic.Derivative(1, 0));
        Assert.AreEqual(SurfaceGeometryStatus.FirstPartialsUnavailable,
            SurfaceGeometry.Evaluate(automatic, new(0, 0, 1e-12)).Status);
    }

    [TestMethod]
    public void UnclampedAndPeriodicAxesUseTheSameActiveBasisConventions()
    {
        var u = new SplineSurfaceAxis(2, [-3, -1, 0, 2, 4, 6, 9]);
        var v = SplineSurfaceAxis.UniformPeriodic(4, 2);
        double[] circular = [1, 2, -2, -1, 1, 2];
        var points = (from height in circular
                      from i in Enumerable.Range(0, u.ControlPointCount)
                      select new Vector3d((u.Knots[i + 1] + u.Knots[i + 2]) / 2, height, 0)).ToArray();
        var surface = new SplineSurface3d(u, v, points);
        foreach (double x in new[] { 0, 0.1, 2, 3.5, 4 })
        {
            var start = surface.Evaluate(x, 0, EvaluationSide.Right, EvaluationSide.Right);
            var end = surface.Evaluate(x, 1, EvaluationSide.Left, EvaluationSide.Left);
            Assert.AreEqual(x, start.Position.X, 1e-14);
            TestMath.Near(start.Position, end.Position, 1e-14);
            TestMath.Near(start.Derivative(0, 1), end.Derivative(0, 1), 1e-13);
        }
        var split = surface.Split(SurfaceDirection.U, 2.5);
        TestMath.Near(surface.EvaluatePosition(3, 0.2), split.Right.EvaluatePosition(3, 0.2), 1e-13);
        Assert.AreEqual(0.25, v.WrapParameter(-0.75));
        Assert.IsTrue(surface.ExtractIsoCurve(SurfaceDirection.U, 2).Definition.IsPeriodic);
        Assert.ThrowsExactly<NotSupportedException>(() => surface.InsertKnot(SurfaceDirection.V, 0.25));
        points[^1] = default;
        Assert.ThrowsExactly<ArgumentException>(() => new SplineSurface3d(u, v, points));
    }

    [TestMethod]
    public void NonuniformCyclicAxesAgreeAcrossBothWeightedSeams()
    {
        var axis = new SplineSurfaceAxis(2, [-0.6, -0.3, 0, 0.15, 0.4, 0.7, 1, 1.15, 1.4], isPeriodic: true);
        var points = from j in Enumerable.Range(0, axis.ControlPointCount)
                     from i in Enumerable.Range(0, axis.ControlPointCount)
                     select new Vector3d(i % 4, j % 4, (i % 4) * (j % 4));
        var weights = from j in Enumerable.Range(0, axis.ControlPointCount)
                      from i in Enumerable.Range(0, axis.ControlPointCount)
                      select 1 + (i % 4 + j % 4) / 8.0;
        var surface = new SplineSurface3d(axis, axis, points, weights);
        var low = surface.Evaluate(0, 0, EvaluationSide.Right, EvaluationSide.Right);
        var high = surface.Evaluate(1, 1, EvaluationSide.Left, EvaluationSide.Left);
        TestMath.Near(low.Position, high.Position, 1e-13);
        TestMath.Near(low.Derivative(1, 0), high.Derivative(1, 0), 1e-12);
        TestMath.Near(low.Derivative(0, 1), high.Derivative(0, 1), 1e-12);
        TestMath.Near(low.Derivative(1, 1), high.Derivative(1, 1), 1e-11);
    }

    [TestMethod]
    public void SurfaceBatchKeepsLocalDerivativesAtLargeWorldOrigin()
    {
        const double offset = 1e12;
        var axis = SplineSurfaceAxis.Clamped(2, 1);
        var surface = new SplineSurface3d(axis, axis, [
            new(offset, offset, 0), new(offset + 0.125, offset, 0),
            new(offset, offset + 0.25, 0), new(offset + 0.125, offset + 0.25, 0)]);
        SurfaceParameter[] parameters = [new(0, 0), new(0.125, 0.375), new(1, 1)];
        var jets = new SurfaceJet3d[3];
        surface.EvaluateBatch(parameters, jets);
        foreach (var jet in jets)
        {
            Assert.AreEqual(new Vector3d(0.125, 0, 0), jet.Derivative(1, 0));
            Assert.AreEqual(new Vector3d(0, 0.25, 0), jet.Derivative(0, 1));
            Assert.AreEqual(0, SurfaceGeometry.Evaluate(jet, new(0, 0, 1e-8)).Curvatures!.Value.Mean);
        }
        Assert.ThrowsExactly<ArgumentException>(() => surface.EvaluateBatch(parameters, new SurfaceJet3d[2]));
    }

    private static SplineSurface3d CircularPatch(bool sphere)
    {
        double root = System.Math.Sqrt(0.5);
        (double X, double Y, double W)[] azimuth = [(1, 0, 1), (1, 1, root), (0, 1, 1)];
        (double Radius, double Z, double W)[] meridian = sphere ? [(1, 0, 1), (1, 1, root), (0, 1, 1)] : [(1, 0, 1), (1, 1, 1)];
        var controls = from m in meridian
                       from a in azimuth
                       select new Vector3d(5 * m.Radius * a.X, 5 * m.Radius * a.Y, 5 * m.Z);
        var weights = from m in meridian from a in azimuth select a.W * m.W;
        return new(SplineSurfaceAxis.Clamped(3, 2), SplineSurfaceAxis.Clamped(meridian.Length, meridian.Length - 1),
            controls, weights);
    }
}
