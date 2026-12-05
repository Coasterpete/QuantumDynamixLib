using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class Alpha2GeometryTests
{
    [TestMethod]
    public void RationalCurveChordBoundCoversTheActualFp64Segments()
    {
        SplineCurve3d curve = Arc();
        var result = SplineTessellation.Tessellate(curve, new(0.003, 0.4, 0.3));
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        Assert.IsTrue(result.Edges.Count > 5);
        foreach (var e in result.Edges)
        {
            Assert.IsTrue(e.ChordErrorUpperBound <= 0.003);
            Assert.IsTrue(e.TangentAngleUpperBound <= 0.4);
            for (int j = 0; j <= 20; j++)
            {
                double t = j / 20.0;
                double u = e.Start.Parameter * (1 - t) + e.End.Parameter * t;
                Vector3d line = e.Start.Position * (1 - t) + e.End.Position * t;
                Assert.IsTrue((curve.Evaluate(u).Position - line).Length <= e.ChordErrorUpperBound + 3e-14);
            }
        }
    }

    [TestMethod]
    public void FullBreakTessellatesBothSidesWithoutConnectingThem()
    {
        var curve = new SplineCurve3d(new SplineDefinition(1, [0, 0, 0.5, 0.5, 1, 1]),
            [default, new(1, 0, 0), new(10, 0, 0), new(11, 0, 0)]);
        var result = SplineTessellation.Tessellate(curve, new(1e-9));
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        Assert.HasCount(2, result.Edges);
        Assert.AreEqual(EvaluationSide.Left, result.Edges[0].End.Side);
        Assert.AreEqual(EvaluationSide.Right, result.Edges[1].Start.Side);
        Assert.AreEqual(1, result.Edges[0].End.Position.X, 1e-14);
        Assert.AreEqual(10, result.Edges[1].Start.Position.X, 1e-14);
        var length = SplineMeasurements.CurveLength(curve, 0, 1);
        Assert.AreEqual(2, length.Value!.Value, 1e-12);
    }

    [TestMethod]
    public void ScalarBoundsAndUniformStationsHaveIndependentReferences()
    {
        var scalar = ScalarSpline.Clamped([0, 0, 1], 2);
        var result = SplineTessellation.Tessellate(scalar, 0.005);
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        foreach (var edge in result.Edges)
        {
            double m = (edge.Start.Parameter + edge.End.Parameter) * 0.5;
            Assert.IsTrue(System.Math.Abs(m * m - (edge.Start.Value + edge.End.Value) * 0.5)
                <= edge.ValueErrorUpperBound + 1e-14);
        }
        Span<ScalarPointSample> samples = stackalloc ScalarPointSample[3];
        SplineTessellation.SampleUniform(scalar, samples);
        Assert.AreEqual(0.25, samples[1].Value, 1e-14);
        Span<StationPointSample> station = stackalloc StationPointSample[5];
        SplineTessellation.SampleStations(new ArcLengthMap(Arc()), station);
        TestMath.Near(new(System.Math.Sqrt(2), System.Math.Sqrt(2), 0), station[2].Point.Position, 1e-9);
        Assert.AreEqual(System.Math.PI / 2, station[2].StationMetres, 1e-11);
    }

    [TestMethod]
    public void TriangleCertificateCoversRationalSurfaceAtInteriorBarycentricPositions()
    {
        var s = Cylinder();
        var result = SplineTessellation.Tessellate(s, new(0.02, 0.65, 1.25));
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        Assert.IsNotNull(result.Mesh);
        Assert.IsTrue(result.TriangleErrorUpperBound <= 0.02);
        Assert.IsTrue(result.NormalAngleUpperBound <= 0.65);
        var mesh = result.Mesh;
        Assert.IsTrue(mesh.Validate().IsValidOpenMesh);
        Assert.IsTrue(mesh.Validate().BoundaryEdges > 0);
        foreach (var triangle in mesh.Triangles)
        {
            var a = mesh.Vertices[triangle.A]; var b = mesh.Vertices[triangle.B]; var c = mesh.Vertices[triangle.C];
            var cross = Vector3d.Cross(b.Position - a.Position, c.Position - a.Position);
            Assert.IsTrue(Vector3d.Dot(a.Normal!.Value, cross) > 0);
            MeshUv x = a.TextureCoordinate!.Value, y = b.TextureCoordinate!.Value, z = c.TextureCoordinate!.Value;
            var actual = s.EvaluatePosition(x.U * 0.2 + y.U * 0.3 + z.U * 0.5, x.V * 0.2 + y.V * 0.3 + z.V * 0.5);
            Vector3d planar = a.Position * 0.2 + b.Position * 0.3 + c.Position * 0.5;
            Assert.IsTrue((actual - planar).Length <= result.TriangleErrorUpperBound + 1e-13);
        }
    }

    [TestMethod]
    public void PeriodicTextureSeamHasIdenticalPositionsAndSharedInteriorEdges()
    {
        var u = SplineSurfaceAxis.UniformPeriodic(4, 2);
        var v = SplineSurfaceAxis.Clamped(2, 1);
        Vector3d[] ring = [new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0), new(0, -1, 0), new(1, 0, 0), new(0, 1, 0)];
        var s = new SplineSurface3d(u, v, ring.Concat(ring.Select(p => p + Vector3d.UnitZ)));
        var mesh = SplineTessellation.Tessellate(s, new(0.04)).Mesh;
        Assert.IsNotNull(mesh);
        var low = mesh.Vertices.Where(p => p.TextureCoordinate!.Value.U == 0).OrderBy(p => p.TextureCoordinate!.Value.V).ToArray();
        var high = mesh.Vertices.Where(p => p.TextureCoordinate!.Value.U == 1).OrderBy(p => p.TextureCoordinate!.Value.V).ToArray();
        CollectionAssert.AreEqual(low.Select(p => p.Position).ToArray(), high.Select(p => p.Position).ToArray());
        Assert.IsTrue(mesh.Validate().IsValidOpenMesh);
    }

    [TestMethod]
    public void SurfaceWindingAndFp32RoundingAreExplicit()
    {
        const double offset = 1e9;
        var mesh = new TriangleMesh3d(
            [new(new(offset + 1.001, 0, 0), Vector3d.UnitZ), new(new(offset + 3, 0, 0), Vector3d.UnitZ),
             new(new(offset, 3, 0), Vector3d.UnitZ)],
            [new(0, 1, 2), new(0, 1, 1)]);
        Assert.AreEqual(1, mesh.Validate().DegenerateTriangles);
        Assert.AreEqual(3, mesh.Validate().BoundaryEdges);
        var reversed = mesh.ReverseWinding();
        Assert.AreEqual(2, reversed.Triangles[0].B);
        Assert.AreEqual(-Vector3d.UnitZ, reversed.Vertices[0].Normal);
        var local = mesh.ToLocalFloat32(new(offset, 0, 0));
        Assert.IsTrue(System.Math.Abs(mesh.Vertices[0].Position.X - offset - (double)local.Positions[0].X)
            <= local.RoundingErrorUpperBound);
        Assert.IsTrue(local.RoundingErrorUpperBound < 1e-6);
    }

    [TestMethod]
    public void BudgetAndSingularNormalsFailWithUnresolvedGeometry()
    {
        var stopped = SplineTessellation.Tessellate(Arc(), new(1e-4), new GeometryBudget(1));
        Assert.AreEqual(GeometryStop.WorkLimit, stopped.Stop);
        Assert.HasCount(1, stopped.UnresolvedRegions);
        var axis = SplineSurfaceAxis.Clamped(2, 1);
        var line = new SplineSurface3d(axis, axis, [default, new(1, 0, 0), default, new(1, 0, 0)]);
        var result = SplineTessellation.Tessellate(line, new(1e-5, 0.2), new GeometryBudget(100_000, 2));
        Assert.AreEqual(GeometryStop.Unresolved, result.Stop);
        Assert.IsNull(result.Mesh);
        Assert.IsNull(result.NormalAngleUpperBound);
        Assert.AreEqual(GeometryStop.Cancelled, SplineMeasurements.Bounds(line, cancellationToken: new CancellationToken(true)).Stop);
    }

    [TestMethod]
    public void AnalyticQuarterCircleLengthCylinderAreaAndConservativeBounds()
    {
        var curve = Arc();
        var length = SplineMeasurements.CurveLength(curve, 0, 1);
        Assert.AreEqual(GeometryStop.Complete, length.Stop);
        Assert.AreEqual(System.Math.PI, length.Value!.Value, 1e-10);
        var area = SplineMeasurements.SurfaceArea(Cylinder());
        Assert.AreEqual(GeometryStop.Complete, area.Stop);
        Assert.AreEqual(3 * System.Math.PI, area.Value!.Value, 1e-10);
        var bound = SplineMeasurements.Bounds(Cylinder());
        Assert.AreEqual(GeometryStop.Complete, bound.Stop);
        Assert.IsTrue(bound.Regions[0].Bounds.Contains(new(2, 0, 3)));
        Assert.IsTrue(bound.Regions[0].Bounds.Contains(Cylinder().EvaluatePosition(0.31, 0.73)));
    }

    [TestMethod]
    public void BvhRefitAndOverlapCountsAgreeWithExhaustiveReference()
    {
        var items = Enumerable.Range(0, 233).Select(i => new SpatialItem<int>(i,
            new(new(i % 17, (i * 7) % 23, 0), new((i % 17) + 0.4, ((i * 7) % 23) + 0.5, 1)), i)).ToArray();
        var index = new SpatialIndex3d<int>(items.Reverse());
        var changed = items[8] with { Bounds = new(new(-1, -1, -1), default) };
        var next = index.Refit([changed]);
        items[8] = changed;
        Span<long> hit = stackalloc long[233];
        for (int k = -1; k < 20; k++)
        {
            var box = new AxisAlignedBox3d(new(k, k, 0), new(k + 2, k + 4, 1));
            var expected = items.Where(item => item.Bounds.Overlaps(box)).Select(item => item.Id).Order().ToArray();
            SpatialOverlapCount actual = next.QueryOverlaps(box, hit);
            Assert.AreEqual(expected.Length, actual.Total);
            CollectionAssert.AreEqual(expected, hit[..actual.Written].ToArray().Order().ToArray());
        }
        Assert.AreEqual(8L, next.NearestBounds(new(-0.5, -0.5, -0.5))!.Value.Item.Id);
        Assert.IsTrue(index.TryGetItem(8, out var old) && old.Bounds != changed.Bounds);
    }

    [TestMethod]
    public void GlobalDistancesBracketAnalyticMinimaAndReturnSidedWitnesses()
    {
        var a = Line(new(0, 0, 0), new(2, 0, 0));
        var b = Line(new(1, -1, 2), new(1, 1, 2));
        Check(SplineProximity.MinimumDistance(a, b, 1e-8), 2, new(1, 0, 0));
        Check(SplineProximity.ClosestPoint(a, new(3, 4, 0), 1e-8), System.Math.Sqrt(17), new(2, 0, 0));
        var axis = SplineSurfaceAxis.Clamped(2, 1);
        var plane = new SplineSurface3d(axis, axis, [default, Vector3d.UnitX, Vector3d.UnitY, new(1, 1, 0)]);
        Check(SplineProximity.ClosestPoint(plane, new(0.5, 0.5, 2), 1e-8), 2, new(0.5, 0.5, 0));

        static void Check(GeometryDistanceResult result, double distance, Vector3d witness)
        {
            Assert.AreEqual(GeometryStop.Complete, result.Stop);
            Assert.IsTrue(result.LowerBound <= distance && result.UpperBound >= distance);
            TestMath.Near(witness, result.Witness!.Value.First.Position, 1e-6);
        }
    }

    [TestMethod]
    public void PlaneIntersectionProvesCrossingAndKeepsTangenciesAndCoincidences()
    {
        var plane = new GeometryPlane(default, Vector3d.UnitZ);
        var line = Line(new(0, 0, -2), new(2, 0, 2));
        var crossing = SplineProximity.IntersectPlane(line, plane, 1e-6);
        Assert.AreEqual(GeometryStop.Complete, crossing.Stop);
        var root = crossing.Hits.Single();
        Assert.AreEqual(CurvePlaneContact.Isolated, root.Contact);
        Assert.IsTrue(root.Parameter.Minimum <= 0.5 && root.Parameter.Maximum >= 0.5);
        var tangent = SplineCurve3d.Clamped([new(0, 0, 1), new(0.5, 0, -1), new(1, 0, 1)], 2);
        var contact = SplineProximity.IntersectPlane(tangent, plane, 1e-5);
        Assert.IsTrue(contact.Hits.Any(p => p.Parameter.Minimum <= 0.5 && p.Parameter.Maximum >= 0.5));
        var coincident = SplineProximity.IntersectPlane(Line(default, Vector3d.UnitX), plane, 1e-8);
        Assert.AreEqual(CurvePlaneContact.Coincident, coincident.Hits.Single().Contact);
    }

    [TestMethod]
    public void TwoLinearSegmentsHaveAnExactIsolatedIntersectionAndAnOverlapCase()
    {
        var a = Line(default, new(2, 0, 0));
        var b = Line(new(1, -1, 0), new(1, 1, 0));
        var result = SplineProximity.Intersections(a, b, 1e-8, 1e-7);
        var hit = result.Contacts.Single();
        Assert.AreEqual(SplineContactKind.Isolated, hit.Kind);
        TestMath.Near(Vector3d.UnitX, hit.Witness!.Value.First.Position, 1e-13);
        var overlap = SplineProximity.Intersections(a, Line(new(1, 0, 0), new(3, 0, 0)), 1e-8, 1e-7);
        Assert.AreEqual(SplineContactKind.Coincident, overlap.Contacts.Single().Kind);
    }

    [TestMethod]
    public void StaticClearanceDistinguishesInterferenceExclusionsAndBudget()
    {
        var a = new ClearanceSweep("track", Line(default, new(2, 0, 0)), ClearanceEnvelope.Sphere(0.4));
        var b = new ClearanceSweep("adjacent", Line(new(0, 0.5, 0), new(2, 0.5, 0)), ClearanceEnvelope.Sphere(0.4));
        var limits = new ClearanceSettings(0.1, 0.01, 1e-6);
        var interference = GeometricClearance.Screen(a, b, limits);
        Assert.AreEqual(ClearanceStatus.DetectedInterference, interference.Status);
        Assert.IsNotNull(interference.Witness);
        var obstacle = new ClearanceObstacle("support", new(new(0, 2, 0), new(3, 3, 2)));
        Assert.AreEqual(ClearanceStatus.ResolvedClear, GeometricClearance.Screen(a, obstacle, limits).Status);
        Assert.AreEqual(ClearanceStatus.Excluded, GeometricClearance.Screen(a, b,
            new(0.1, 0.01, 1e-6, [new("adjacent", "track")])).Status);
        Assert.AreEqual(ClearanceStatus.Unresolved, GeometricClearance.Screen(a, b,
            new(0.1, 0.01, 1e-6, budget: new GeometryBudget(1))).Status);
    }

    [TestMethod]
    public void SurfaceFullBreakPreservesTwoUnrelatedBoundarySides()
    {
        var u = new SplineSurfaceAxis(1, [0, 0, 0.5, 0.5, 1, 1]);
        var v = SplineSurfaceAxis.Clamped(2, 1);
        var row = new Vector3d[] { default, new(1, 0, 0), new(10, 0, 0), new(11, 0, 0) };
        var surface = new SplineSurface3d(u, v, row.Concat(row.Select(p => p + Vector3d.UnitY)));
        var result = SplineTessellation.Tessellate(surface, new(1e-7));
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        Assert.IsNotNull(result.Mesh);
        var seam = result.Mesh.Vertices.Where(p => p.TextureCoordinate!.Value.U == 0.5).Select(p => p.Position.X)
            .Distinct().Order().ToArray();
        CollectionAssert.AreEqual(new[] { 1.0, 10.0 }, seam);
        Assert.AreEqual(8, result.Mesh.Validate().BoundaryEdges);
    }

    [TestMethod]
    public void LargeOriginBoundsAndLocalBuffersPreserveRepresentableSmallFeatures()
    {
        const double origin = 1e12;
        var curve = Line(new(origin, origin, 0), new(origin + 0.25, origin + 0.125, 0));
        var bounds = SplineMeasurements.Bounds(curve);
        Assert.AreEqual(GeometryStop.Complete, bounds.Stop);
        var box = bounds.Regions[0].Bounds;
        Assert.IsTrue(box.Contains(curve.Evaluate(0.5).Position));
        Assert.IsTrue(box.Maximum.X - box.Minimum.X < 0.26);
        var result = SplineTessellation.Tessellate(curve, new(0.004));
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
    }

    [TestMethod]
    public void CurveSurfaceCandidateIsDistinctFromExactIntersection()
    {
        var axis = SplineSurfaceAxis.Clamped(2, 1);
        var surface = new SplineSurface3d(axis, axis, [default, Vector3d.UnitX, Vector3d.UnitY, new(1, 1, 0)]);
        var line = Line(new(0.5, 0.5, -0.5), new(0.5, 0.5, 0.5));
        var distance = SplineProximity.MinimumDistance(line, surface, 1e-8);
        Assert.AreEqual(GeometryStop.Complete, distance.Stop);
        Assert.IsTrue(distance.UpperBound <= 1e-8);
        var candidates = SplineProximity.Intersections(line, surface, 0.1, 0.0625);
        Assert.IsTrue(candidates.Contacts.Any(x => x.Kind == SplineContactKind.WithinTolerance));
        Assert.IsFalse(candidates.Contacts.Any(x => x.Kind == SplineContactKind.Isolated));
    }

    [TestMethod]
    public void AsymmetricBoxEnvelopeBoundsAllRotationsWithoutClaimingPenetration()
    {
        var a = new ClearanceSweep("person", Arc(), ClearanceEnvelope.Box(new(new(0, 0, 1), new(0.4, 1, 2))));
        var b = new ClearanceSweep("structure", Line(new(0, 0, 1), new(3, 0, 1)), ClearanceEnvelope.Sphere(0.1));
        var result = GeometricClearance.Screen(a, b, new(0.2, 0.01, 0.001));
        Assert.AreEqual(ClearanceStatus.PossibleInterference, result.Status);
        var bounds = a.SweptBounds(0.01);
        Assert.AreEqual(GeometryStop.Complete, bounds.Stop);
        Assert.IsTrue(bounds.Regions[0].Bounds.Contains(a.Reference.Evaluate(0.55).Position + new Vector3d(0, 0, -2)));
    }

    private static SplineCurve3d Line(Vector3d a, Vector3d b) => SplineCurve3d.Clamped([a, b], 1);

    private static SplineCurve3d Arc() => SplineCurve3d.Clamped(
        [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)], 2, [1, System.Math.Sqrt(0.5), 1]);

    private static SplineSurface3d Cylinder() => new(SplineSurfaceAxis.Clamped(3, 2), SplineSurfaceAxis.Clamped(2, 1),
        Arc().ControlPoints.Concat(Arc().ControlPoints.Select(p => p + new Vector3d(0, 0, 3))),
        Arc().Definition.Weights.Concat(Arc().Definition.Weights));
}
