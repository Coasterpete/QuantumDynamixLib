using System;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class SplineEditingTests
{
    [TestMethod]
    public void RationalCircleKeepsItsGeometryAndSidedJetsAfterExactEdits()
    {
        var circle = QuarterCircle();
        var refined = SplineCurveEditing.RefineKnots(circle, [0.7, 0.3, 0.3, 0.7, 0.3]);
        var elevated = SplineCurveEditing.ElevateDegree(refined, 2);
        Assert.AreEqual(4, elevated.Definition.Degree);
        Assert.AreEqual(5, elevated.Definition.Knots.Count(k => k == 0.3));
        Assert.AreEqual(4, elevated.Definition.Knots.Count(k => k == 0.7));
        foreach (var edit in new[] { refined, elevated, SplineCurveEditing.Trim(elevated, 0.15, 0.85) })
        {
            foreach (double u in Enumerable.Range(0, 41).Select(i => edit.Minimum + (edit.Maximum - edit.Minimum) * i / 40))
            {
                CurveJet3d result = edit.Evaluate(u, EvaluationSide.Right);
                Assert.AreEqual(3, result.Position.Length, 1e-12);
                CurveJet3d reference = circle.Evaluate(u, EvaluationSide.Right);
                TestMath.Near(reference.FirstDerivative, result.FirstDerivative, 2e-10);
                TestMath.Near(reference.SecondDerivative, result.SecondDerivative, 2e-9);
            }
        }
        var segments = SplineCurveEditing.ExtractBezierSpans(refined);
        Assert.HasCount(3, segments);
        Assert.AreEqual(0.3, segments[0].Maximum);
        Assert.AreEqual(0.7, segments[1].Maximum);
    }

    [TestMethod]
    public void ScalarSubdivisionPreservesUnclampedEndpointLimits()
    {
        double[] knots = [-4, -1, 0, 2, 4, 7, 9, 10];
        var definition = new SplineDefinition(2, knots);
        var linear = new ScalarSpline(definition, Enumerable.Range(0, definition.ControlPointCount)
            .Select(i => 8 - 3 * ((knots[i + 1] + knots[i + 2]) / 2)));
        var (left, right) = SplineCurveEditing.Split(linear, 3);
        foreach (var piece in new[] { left, right, SplineCurveEditing.ElevateDegree(linear) })
        {
            foreach (double u in Enumerable.Range(0, 11).Select(i => piece.Minimum + (piece.Maximum - piece.Minimum) * i / 10))
            {
                ScalarJet sample = piece.Evaluate(u, EvaluationSide.Right);
                Assert.AreEqual(8 - 3 * u, sample.Value, 4e-13);
                Assert.AreEqual(-3, sample.FirstDerivative, 4e-13);
            }
        }
    }

    [TestMethod]
    public void FullBreakRetainsBothLimitsThroughSplitAndReversal()
    {
        var curve = new ScalarSpline(new(1, [0, 0, 0.25, 0.25, 1, 1]), [0, 1, 4, 5]);
        var (left, right) = SplineCurveEditing.Split(curve, 0.25);
        Assert.AreEqual(1, left.Evaluate(left.Maximum).Value);
        Assert.AreEqual(4, right.Evaluate(right.Minimum).Value);
        ScalarSpline reversed = SplineCurveEditing.Reverse(curve);
        Assert.AreEqual(4, reversed.Evaluate(0.75, EvaluationSide.Left).Value);
        Assert.AreEqual(1, reversed.Evaluate(0.75, EvaluationSide.Right).Value);
        Assert.AreEqual(-4, reversed.Evaluate(0.75, EvaluationSide.Right).FirstDerivative);
        ScalarSpline remapped = SplineCurveEditing.RemapDomain(curve, 3, 7);
        Assert.AreEqual(1, remapped.Evaluate(4, EvaluationSide.Left).FirstDerivative);
    }

    [TestMethod]
    public void PeriodicRefinementAndReversalPreserveWrappingAndSeamJets()
    {
        Vector3d[] points = Enumerable.Range(0, 7)
            .Select(i => new Vector3d(System.Math.Cos(i), System.Math.Sin(i), 0.1 * i)).ToArray();
        var source = SplineCurve3d.Periodic(points, 3, [1, 2, 1, 3, 2, 1, 1]);
        SplineCurve3d refined = SplineCurveEditing.InsertKnot(source, 0.012, 2);
        SplineCurve3d reversed = SplineCurveEditing.Reverse(refined);
        SplineCurve3d moved = SplineCurveEditing.RemapDomain(reversed, -3, 2);
        Assert.IsTrue(moved.Definition.IsPeriodic);
        Assert.AreEqual(-1.75, moved.Definition.WrapParameter(3.25), 1e-14);
        foreach (double u in new[] { 0, 0.005, 0.025, 0.35, 0.7, 0.995, 1 })
        {
            CurveJet3d expected = source.Evaluate(1 - u, EvaluationSide.Left);
            CurveJet3d actual = moved.Evaluate(-3 + 5 * u, EvaluationSide.Right);
            TestMath.Near(expected.Position, actual.Position, 3e-13);
            TestMath.Near(expected.FirstDerivative * -0.2, actual.FirstDerivative, 3e-12);
        }
        TestMath.Near(moved.Evaluate(-3, EvaluationSide.Right).SecondDerivative,
            moved.Evaluate(2, EvaluationSide.Left).SecondDerivative, 2e-10);
        Assert.ThrowsExactly<NotSupportedException>(() => SplineCurveEditing.ElevateDegree(refined));
    }

    [TestMethod]
    public void ApproximateEditsRequireAnAllSpanErrorBound()
    {
        var source = QuarterCircle();
        var refined = SplineCurveEditing.InsertKnot(source, 0.27, 2);
        var removed = SplineCurveEditing.TryRemoveKnot(refined, 0.27, new(1e-10));
        Assert.AreEqual(SplineEditStatus.Accepted, removed.Diagnostics.Status, removed.Diagnostics.Message);
        Assert.IsNotNull(removed.Curve);
        var elevated = SplineCurveEditing.ElevateDegree(source);
        var reduced = SplineCurveEditing.TryReduceDegree(elevated, new(1e-10));
        Assert.AreEqual(SplineEditStatus.Accepted, reduced.Diagnostics.Status, reduced.Diagnostics.Message);
        Assert.IsNotNull(reduced.Curve);
        foreach (var result in new[] { removed, reduced })
        {
            double bound = result.Diagnostics.ConservativeUpperBound!.Value;
            Assert.IsTrue(bound <= 1e-10);
            Assert.IsTrue(result.Diagnostics.WorkUsed > 0);
            for (int i = 0; i <= 257; i++)
            {
                double u = i / 257.0;
                Assert.IsTrue((source.Evaluate(u).Position - result.Curve!.Evaluate(u).Position).Length <= bound + 2e-14);
            }
        }
    }

    [TestMethod]
    public void ApproximationReportsViolationCancellationAndBudgetWithoutACandidate()
    {
        var peak = new ScalarSpline(new(1, [0, 0, 0.5, 1, 1]), [0, 2, 0]);
        var rejected = SplineCurveEditing.TryRemoveKnot(peak, 0.5, new(0.1));
        Assert.IsNull(rejected.Curve);
        Assert.AreEqual(SplineEditStatus.ToleranceExceeded, rejected.Diagnostics.Status);
        Assert.AreEqual(0.5, rejected.Diagnostics.WitnessParameter!.Value);
        Assert.AreEqual(2, rejected.Diagnostics.LargestObservedDeviation!.Value, 1e-12);

        var stopped = SplineCurveEditing.TryRemoveKnot(peak, 0.5, new(3, MaximumWork: 1));
        Assert.IsNull(stopped.Curve);
        Assert.AreEqual(SplineEditStatus.WorkLimit, stopped.Diagnostics.Status);
        Assert.IsNotNull(stopped.Diagnostics.UnresolvedInterval);

        var cancelled = SplineCurveEditing.TryRemoveKnot(peak, 0.5, new(3), new CancellationToken(true));
        Assert.IsNull(cancelled.Curve);
        Assert.AreEqual(SplineEditStatus.Cancelled, cancelled.Diagnostics.Status);
        Assert.AreEqual(0, cancelled.Diagnostics.WorkUsed);
    }

    [TestMethod]
    public void DegreeReductionSubdividesWhenTheInitialBernsteinBoundIsInconclusive()
    {
        // Minus the shifted Legendre cubic P3 has maximum magnitude one and its Bernstein
        // coefficient vector is orthogonal to every elevated quadratic coefficient vector.
        var legendre = ScalarSpline.Clamped([1, -3, 3, -1], 3);
        var unresolved = SplineCurveEditing.TryReduceDegree(legendre, new(1.15, MaximumSubdivisionDepth: 0));
        Assert.IsNull(unresolved.Curve);
        Assert.AreEqual(SplineEditStatus.ToleranceUnresolved, unresolved.Diagnostics.Status);
        Assert.IsTrue(unresolved.Diagnostics.UnresolvedIntervalUpperBound > 1.15);

        var accepted = SplineCurveEditing.TryReduceDegree(legendre, new(1.15));
        Assert.AreEqual(SplineEditStatus.Accepted, accepted.Diagnostics.Status, accepted.Diagnostics.Message);
        Assert.IsNotNull(accepted.Curve);
        foreach (double coefficient in accepted.Curve.Coefficients) { Assert.AreEqual(0, coefficient, 1e-14); }
        Assert.IsTrue(accepted.Diagnostics.ConservativeUpperBound is >= 0.99999999999999 and <= 1.15);
    }

    [TestMethod]
    public void DifferentRailParameterSpeedsGiveG2WithoutC1()
    {
        var a = SplineCurve3d.Clamped([new(-1, 0, 0), default], 1);
        var b = SplineCurve3d.Clamped([default, new(2, 0, 0)], 1);
        CurveContinuityTolerance limits = new(1e-12, 1e-12, 1e-12, 1e-12, 1e-10, 1e-10);
        var measured = CurveContinuity.MeasureJoin(a, b, limits);
        Assert.AreEqual(0, measured.ParametricOrder);
        Assert.AreEqual(true, measured.G2);
        Assert.AreEqual(Vector3d.Zero, measured.CurvatureVectorDifference);
        Assert.AreEqual(3, CurveContinuity.MeasureJoin(a, b, limits, outgoingParameterScale: 0.5).ParametricOrder);
        var stopped = SplineCurve3d.Clamped([default, default], 1);
        Assert.IsNull(CurveContinuity.MeasureJoin(a, stopped, limits).G1);
    }

    [TestMethod]
    public void EndpointMatchingTransformAndAnalyticExtensionUseNativeParameters()
    {
        var curve = SplineCurve3d.Clamped([default, default, new(1, 0, 0)], 2);
        var extension = SplineCurveEditing.Extend(curve, CurveEndpoint.End, 2);
        TestMath.Near(new(2.25, 0, 0), extension.Evaluate(1.5).Position, 1e-13);
        var before = SplineCurveEditing.Extend(curve, CurveEndpoint.Start, -1);
        TestMath.Near(new(0.25, 0, 0), before.Evaluate(-0.5).Position, 1e-13);

        var a = QuarterCircle();
        var target = CurveEndpointTarget.FromGeometry(new(5, 2, 0), Vector3d.UnitX, new(0, 0.5, 0), 2);
        var matched = SplineCurveEditing.MatchEndpoint(a, CurveEndpoint.End, target);
        var jet = matched.Evaluate(1, EvaluationSide.Left);
        TestMath.Near(target.Position, jet.Position, 1e-13);
        TestMath.Near(target.FirstDerivative!.Value, jet.FirstDerivative, 1e-12);
        TestMath.Near(target.SecondDerivative!.Value, jet.SecondDerivative, 1e-12);

        var mirror = AffineTransform3d.Mirror(Vector3d.UnitX, new(5, 0, 0));
        var transformed = mirror.TransformCurve(a);
        var reference = a.Evaluate(0.37);
        TestMath.Near(new(10 - reference.Position.X, reference.Position.Y, reference.Position.Z), transformed.Evaluate(0.37).Position, 1e-13);
        TestMath.Near(mirror.TransformDirection(reference.FirstDerivative), transformed.Evaluate(0.37).FirstDerivative, 1e-12);
    }

    [TestMethod]
    public void StrictJoinAcceptsDifferentWeightScalesAndKeepsImmutableInputs()
    {
        var left = SplineCurve3d.Clamped([default, Vector3d.UnitX], 1, [1, 2]);
        var right = SplineCurveEditing.RemapDomain(SplineCurve3d.Clamped([Vector3d.UnitX, new(2, 1, 0)], 1, [4, 6]), 1, 2);
        var joined = SplineCurveEditing.Join(left, right, new(1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12));
        Assert.IsTrue(joined.Continuity.G0);
        TestMath.Near(right.Evaluate(1.5).Position, joined.Curve.Evaluate(1.5).Position, 1e-14);
        var pointEdit = SplineCurveEditing.WithControlPoint(left, 0, Vector3d.UnitY);
        var weightEdit = SplineCurveEditing.WithWeight(pointEdit, 1, 10);
        Assert.AreEqual(2, left.Definition.Weights[1]);
        Assert.AreEqual(10, weightEdit.Definition.Weights[1]);
        Assert.AreEqual(Vector3d.Zero, left.ControlPoints[0]);
        Assert.AreEqual(Vector3d.UnitY, pointEdit.ControlPoints[0]);
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => SplineCurveEditing.InsertKnot(left, 0.3, int.MaxValue));
        Assert.ThrowsExactly<ArithmeticException>(() => SplineCurveEditing.RemapDomain(
            SplineCurveEditing.InsertKnot(left, 0.3), 1e16, System.Math.BitIncrement(1e16)));
    }

    private static SplineCurve3d QuarterCircle() => SplineCurve3d.Clamped(
        [new(3, 0, 0), new(3, 3, 0), new(0, 3, 0)], 2, [1, System.Math.Sqrt(0.5), 1]);
}
