using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Supports;

/// <summary>Open section sweep and conservative physical bounds of one straight or tapered member.</summary>
/// <param name="Stop">Tessellation outcome.</param>
/// <param name="Mesh">Open wall mesh when the profile was fully tessellated.</param>
/// <param name="ConservativeBounds">Bounds of the corresponding continuous tapered sweep.</param>
public readonly record struct SupportSweepResult(GeometryStop Stop, TriangleMesh3d? Mesh, AxisAlignedBox3d? ConservativeBounds);

/// <summary>Builds backend-independent member geometry between authored attachment or foundation points.</summary>
public static class SupportSectionSweep
{
    /// <summary>Sweeps a reusable profile along one straight member with a linear scale taper.</summary>
    /// <param name="start">World start point in metres.</param>
    /// <param name="end">World end point in metres.</param>
    /// <param name="worldUp">Preferred up direction, with a nonzero projection perpendicular to the member.</param>
    /// <param name="profile">Continuous polynomial or positive-weight rational section in the local YZ plane.</param>
    /// <param name="startScale">Positive section multiplier at the start.</param>
    /// <param name="endScale">Positive section multiplier at the end.</param>
    /// <param name="tessellation">Refinement controls in untapered local profile coordinates.</param>
    /// <param name="budget">Optional profile refinement budget.</param>
    /// <param name="cancellationToken">Cooperative cancellation token.</param>
    /// <returns>Continuous sweep bounds and a complete open-wall mesh when established.</returns>
    /// <remarks>Profile ordering sets the wall winding. Use clockwise local profiles for outward walls.
    /// Supply separate members for bracing. Use conservative bounds with the spatial index to collect
    /// interference candidates. Box overlap by itself does not establish member interference.</remarks>
    public static SupportSweepResult Build(Vector3d start, Vector3d end, Vector3d worldUp, SplineCurve3d profile,
        double startScale, double endScale, TessellationSettings tessellation, GeometryBudget? budget = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(profile);
        if (start == end || !(startScale > 0) || !(endScale > 0) || !double.IsFinite(startScale)
            || !double.IsFinite(endScale) || profile.ControlPoints.Any(point => point.X != 0))
        {
            throw new ArgumentException("Supply distinct endpoints, finite positive scales, and a local YZ profile.");
        }
        SplineTessellation.CheckSettings(tessellation);
        Vector3d forward = (end - start).Normalized();
        Vector3d left = Vector3d.Cross(worldUp, forward).Normalized();
        Vector3d up = Vector3d.Cross(forward, left).Normalized();

        try
        {
            AxisAlignedBox3d? bounds = null;
            foreach (Vector3d point in profile.ControlPoints)
            {
                cancellationToken.ThrowIfCancellationRequested();
                AxisAlignedBox3d first = Enclose(start, startScale, point).Box;
                AxisAlignedBox3d last = Enclose(end, endScale, point).Box;
                bounds = (bounds?.Union(first) ?? first).Union(last);
            }
            CurveTessellation ring = SplineTessellation.Tessellate(profile, tessellation, budget, cancellationToken);
            if (ring.Stop != GeometryStop.Complete) { return new(ring.Stop, null, bounds); }

            var vertices = new List<MeshVertex3d>();
            var triangles = new List<MeshTriangle>();
            var indices = new Dictionary<(bool End, Vector3d Point), int>();
            foreach (TessellatedCurveEdge edge in ring.Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                int a = Vertex(false, edge.Start.Position), b = Vertex(false, edge.End.Position);
                int c = Vertex(true, edge.Start.Position), d = Vertex(true, edge.End.Position);
                triangles.Add(new(a, c, b));
                triangles.Add(new(b, c, d));
            }
            var mesh = new TriangleMesh3d(vertices, triangles);
            return mesh.Validate().IsValidOpenMesh ? new(GeometryStop.Complete, mesh, bounds)
                : new(GeometryStop.NumericalFailure, null, bounds);

            int Vertex(bool atEnd, Vector3d point)
            {
                var key = (atEnd, point);
                if (indices.TryGetValue(key, out int index)) { return index; }
                index = vertices.Count;
                indices.Add(key, index);
                double scale = atEnd ? endScale : startScale;
                Vector3d origin = atEnd ? end : start;
                vertices.Add(new(origin + scale * (point.Y * left + point.Z * up)));
                return index;
            }

            EnclosedVector Enclose(Vector3d origin, double scale, Vector3d point) =>
                EnclosedVector.Point(origin) + (EnclosedVector.Point(left) * Interval.Point(point.Y)
                    + EnclosedVector.Point(up) * Interval.Point(point.Z)) * Interval.Point(scale);
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return new(GeometryStop.Cancelled, null, null);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return new(GeometryStop.NumericalFailure, null, null);
        }
    }
}
