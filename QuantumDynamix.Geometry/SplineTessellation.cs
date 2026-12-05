using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Geometry;

/// <summary>Geometric refinement criteria. Lengths are in metres and angles are in radians.</summary>
/// <remarks>The angle is tangent variation on a curve and normal variation on a surface.</remarks>
public readonly record struct TessellationSettings(double ChordTolerance, double? MaximumAngleRadians = null,
    double? MaximumEdgeLength = null);

/// <summary>A sampled spatial point and the parameter side used to evaluate it.</summary>
public readonly record struct CurvePointSample(double Parameter, EvaluationSide Side, Vector3d Position);

/// <summary>A sample at arc-length station, with the inverse map's numerical residual and error estimate.</summary>
public readonly record struct StationPointSample(double StationMetres, CurvePointSample Point,
    double StationResidualMetres, double EstimatedLengthErrorMetres);

/// <summary>A polyline edge with certified deviation and, when requested, tangent variation bounds.</summary>
public readonly record struct TessellatedCurveEdge(CurvePointSample Start, CurvePointSample End,
    double ChordErrorUpperBound, double? TangentAngleUpperBound);

/// <summary>Independent certified edges. An omitted interval is never represented by an implicit connecting edge.</summary>
public sealed class CurveTessellation
{
    internal CurveTessellation(List<TessellatedCurveEdge> edges, IEnumerable<GeometryRegion> missing, GeometryStop stop, int used)
    { Edges = edges.AsReadOnly(); UnresolvedRegions = Array.AsReadOnly(missing.ToArray()); Stop = stop; WorkUsed = used; }

    /// <summary>Gets the accepted edges in increasing parameter order.</summary>
    public IReadOnlyList<TessellatedCurveEdge> Edges { get; }

    /// <summary>Gets parameter regions lacking coverage.</summary>
    public IReadOnlyList<GeometryRegion> UnresolvedRegions { get; }

    /// <summary>Gets the termination status.</summary>
    public GeometryStop Stop { get; }

    /// <summary>Gets charged work.</summary>
    public int WorkUsed { get; }
}

/// <summary>A uniform observation of a scalar spline. Values are in the authored scalar unit.</summary>
public readonly record struct ScalarPointSample(double Parameter, EvaluationSide Side, double Value);

/// <summary>A scalar interpolation segment with an absolute value-unit error bound.</summary>
public readonly record struct TessellatedScalarEdge(ScalarPointSample Start, ScalarPointSample End, double ValueErrorUpperBound);

/// <summary>Certified piecewise-linear scalar interpolation and unresolved parameter coverage.</summary>
public sealed class ScalarTessellation
{
    internal ScalarTessellation(CurveTessellation source)
    {
        Edges = Array.AsReadOnly(source.Edges.Select(e => new TessellatedScalarEdge(
            new(e.Start.Parameter, e.Start.Side, e.Start.Position.X), new(e.End.Parameter, e.End.Side, e.End.Position.X),
            e.ChordErrorUpperBound)).ToArray());
        UnresolvedRegions = source.UnresolvedRegions; Stop = source.Stop; WorkUsed = source.WorkUsed;
    }

    /// <summary>Gets the accepted scalar segments.</summary>
    public IReadOnlyList<TessellatedScalarEdge> Edges { get; }
    /// <summary>Gets the uncovered parameter intervals.</summary>
    public IReadOnlyList<GeometryRegion> UnresolvedRegions { get; }
    /// <summary>Gets the termination status.</summary>
    public GeometryStop Stop { get; }
    /// <summary>Gets charged work.</summary>
    public int WorkUsed { get; }
}

/// <summary>Conforming surface mesh result. A mesh is returned when the full requested domain was certified.</summary>
public sealed class SurfaceTessellation
{
    internal SurfaceTessellation(TriangleMesh3d? mesh, GeometryStop stop, int used, IEnumerable<GeometryRegion> missing,
        double? deviation = null, double? angle = null)
    {
        Mesh = mesh; Stop = stop; WorkUsed = used; UnresolvedRegions = Array.AsReadOnly(missing.ToArray());
        TriangleErrorUpperBound = deviation; NormalAngleUpperBound = angle;
    }

    /// <summary>Gets the conforming mesh on success.</summary>
    public TriangleMesh3d? Mesh { get; }
    /// <summary>Gets termination status.</summary>
    public GeometryStop Stop { get; }
    /// <summary>Gets charged work.</summary>
    public int WorkUsed { get; }
    /// <summary>Gets regions without coverage.</summary>
    public IReadOnlyList<GeometryRegion> UnresolvedRegions { get; }
    /// <summary>Gets the conservative maximum same-parameter triangle deviation in metres on success.</summary>
    public double? TriangleErrorUpperBound { get; }
    /// <summary>Gets the conservative maximum normal variation within each output cell, if requested and established.</summary>
    public double? NormalAngleUpperBound { get; }
}

/// <summary>Uniform sampling and bounded Bézier tessellation of scalar, spatial and tensor-product splines.</summary>
public static class SplineTessellation
{
    /// <summary>Writes evenly spaced parameter observations including both endpoints. Observations imply no connectivity.</summary>
    public static void SampleUniform(SplineCurve3d curve, Span<CurvePointSample> destination,
        EvaluationSide side = EvaluationSide.Automatic, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        RequireSamples(destination.Length);
        for (int i = 0; i < destination.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            double p = Uniform(curve.Minimum, curve.Maximum, i, destination.Length);
            destination[i] = new(p, side, curve.Evaluate(p, side, 0).Position);
        }
    }

    /// <summary>Writes evenly spaced scalar parameter observations including both endpoints.</summary>
    public static void SampleUniform(ScalarSpline curve, Span<ScalarPointSample> destination,
        EvaluationSide side = EvaluationSide.Automatic, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        RequireSamples(destination.Length);
        Span<double> value = curve.Definition.Degree < 128 ? stackalloc double[curve.Definition.Degree + 1]
            : new double[curve.Definition.Degree + 1];
        for (int i = 0; i < destination.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            double p = Uniform(curve.Minimum, curve.Maximum, i, destination.Length);
            Check.Argument(p, curve.Minimum, curve.Maximum, side);
            int first = curve.Definition.EvaluateBasisInto(p, 0, side, value);
            double sum = 0;
            for (int j = 0; j < value.Length; j++) { sum += value[j] * curve.Coefficients[first + j]; }
            if (!double.IsFinite(sum)) { throw new ArithmeticException("The scalar value exceeds finite range."); }
            destination[i] = new(p, side, sum);
        }
    }

    /// <summary>Writes U-fast uniform surface parameter observations into a caller-owned buffer.</summary>
    public static void SampleUniform(SplineSurface3d surface, int uCount, int vCount, Span<Vector3d> destination,
        EvaluationSide uSide = EvaluationSide.Automatic, EvaluationSide vSide = EvaluationSide.Automatic,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        RequireSamples(uCount);
        RequireSamples(vCount);
        if ((long)uCount * vCount > destination.Length) { throw new ArgumentException("The destination is too short.", nameof(destination)); }
        for (int j = 0; j < vCount; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            double v = Uniform(surface.VAxis.Minimum, surface.VAxis.Maximum, j, vCount);
            for (int i = 0; i < uCount; i++)
            {
                double u = Uniform(surface.UAxis.Minimum, surface.UAxis.Maximum, i, uCount);
                destination[j * uCount + i] = surface.EvaluatePosition(u, v, uSide, vSide);
            }
        }
    }

    /// <summary>Writes uniform arc-length observations across an existing station map, including its endpoints.</summary>
    public static void SampleStations(ArcLengthMap arc, Span<StationPointSample> destination,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(arc);
        RequireSamples(destination.Length);
        for (int i = 0; i < destination.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            double s = Uniform(0, arc.Length, i, destination.Length);
            var hit = arc.Invert(s);
            EvaluationSide side = i == destination.Length - 1 ? EvaluationSide.Left : EvaluationSide.Right;
            destination[i] = new(s, new(hit.Parameter, side, arc.Curve.Evaluate(hit.Parameter, side, 0).Position),
                hit.StationResidual, hit.EstimatedLengthError);
        }
    }

    /// <summary>Subdivides a spatial curve to the requested conservative chord and optional angle and edge limits.</summary>
    public static CurveTessellation Tessellate(SplineCurve3d curve, TessellationSettings settings,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return Trace(new(curve.Minimum, curve.Maximum), settings, budget, cancellationToken,
            work => BezierEnclosures.Extract(curve, work),
            (span, isEnd) =>
            {
                double p = isEnd ? span.Domain.Maximum : span.Domain.Minimum;
                EvaluationSide side = isEnd && (p == curve.Maximum || curve.Definition.ContinuityAt(p) < 0)
                    ? EvaluationSide.Left : EvaluationSide.Right;
                return new(p, side, curve.Evaluate(p, side, 0).Position);
            });
    }

    /// <summary>Subdivides a scalar spline by conservative absolute function-value error.</summary>
    public static ScalarTessellation Tessellate(ScalarSpline curve, double valueTolerance,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return new(Trace(new(curve.Minimum, curve.Maximum), new(valueTolerance), budget, cancellationToken,
            work => BezierEnclosures.Extract(curve, work), (span, isEnd) => new(
                isEnd ? span.Domain.Maximum : span.Domain.Minimum, isEnd ? EvaluationSide.Left : EvaluationSide.Right,
                isEnd ? span.End.Middle : span.Start.Middle)));
    }

    private static CurveTessellation Trace(ParameterInterval full, TessellationSettings settings, GeometryBudget? budget,
        CancellationToken token, Func<GeometryWork, BoundedCurveSpan[]> extract,
        Func<BoundedCurveSpan, bool, CurvePointSample> sample)
    {
        CheckSettings(settings);
        var work = new GeometryWork(budget, token);
        var pending = new Stack<(BoundedCurveSpan Span, int Depth)>();
        var edges = new List<TessellatedCurveEdge>();
        var missing = new List<GeometryRegion>();
        GeometryRegion? current = new GeometryRegion(full);
        GeometryStop stop = GeometryStop.Complete;
        try
        {
            BoundedCurveSpan[] roots = extract(work);
            for (int i = roots.Length - 1; i >= 0; i--) { pending.Push((roots[i], 0)); }
            current = null;
            while (pending.TryPop(out var next))
            {
                var span = next.Span;
                current = span.Region;
                work.Charge(span.Controls.Length);
                CurvePointSample a = sample(span, false);
                CurvePointSample b = sample(span, true);
                double error = span.ChordDeviation(a.Position, b.Position);
                double? angle = settings.MaximumAngleRadians.HasValue ? span.TangentAngle() : null;
                if (error <= settings.ChordTolerance && AnglePass(angle, settings)
                    && EdgePass(a.Position, b.Position, settings.MaximumEdgeLength))
                { edges.Add(new(a, b, error, angle)); }
                else if (next.Depth >= work.Budget.MaximumDepth || !span.Domain.CanSplit)
                { missing.Add(span.Region); stop = GeometryStop.Unresolved; }
                else
                {
                    work.Charge((long)span.Controls.Length * span.Controls.Length);
                    var split = span.Split();
                    pending.Push((split.Right, next.Depth + 1));
                    pending.Push((split.Left, next.Depth + 1));
                }
                current = null;
            }
        }
        catch (GeometryHalt halt) { stop = halt.Stop; }
        catch (ArithmeticException) { stop = GeometryStop.NumericalFailure; }
        catch (ArgumentOutOfRangeException) { stop = GeometryStop.NumericalFailure; }

        if (current.HasValue) { missing.Add(current.Value); }
        missing.AddRange(pending.Select(e => e.Span.Region));
        missing.Sort((a, b) => a.U.Minimum.CompareTo(b.U.Minimum));
        return new(edges, missing, stop, work.Used);
    }

    /// <summary>Tessellates a complete tensor-product surface with synchronized splits across shared edges.</summary>
    /// <remarks>Uses a U-fast tensor grid with coherent boundary subdivision. Normal creases and texture seams can duplicate indices.</remarks>
    public static SurfaceTessellation Tessellate(SplineSurface3d surface, TessellationSettings settings,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default, int materialGroup = 0)
    {
        ArgumentNullException.ThrowIfNull(surface);
        CheckSettings(settings);
        var work = new GeometryWork(budget, cancellationToken);
        GeometryRegion all = new(new(surface.UAxis.Minimum, surface.UAxis.Maximum), new(surface.VAxis.Minimum, surface.VAxis.Maximum));
        try
        {
            BoundedSurfacePatch[] patches = BezierEnclosures.Extract(surface, work);
            while (true)
            {
                var cutsU = new HashSet<ParameterInterval>();
                var cutsV = new HashSet<ParameterInterval>();
                var corners = new SurfaceCell[patches.Length];
                var failed = new List<GeometryRegion>();
                double deviation = 0;
                double maxAngle = 0;
                for (int i = 0; i < patches.Length; i++)
                {
                    var patch = patches[i];
                    work.Charge(patch.ControlCount * 4L + 4L);
                    var cell = new SurfaceCell(
                        Corner(surface, patch, false, false), Corner(surface, patch, true, false),
                        Corner(surface, patch, false, true), Corner(surface, patch, true, true));
                    corners[i] = cell;
                    double error = patch.TriangleDeviation(cell.A.Position, cell.B.Position, cell.C.Position, cell.D.Position);
                    double? angle = settings.MaximumAngleRadians.HasValue ? patch.NormalAngle() : null;
                    deviation = System.Math.Max(deviation, error);
                    if (angle.HasValue) { maxAngle = System.Math.Max(maxAngle, angle.Value); }
                    if (error <= settings.ChordTolerance && AnglePass(angle, settings)
                        && cell.EdgePasses(settings.MaximumEdgeLength)) { continue; }

                    failed.Add(patch.Region);
                    bool canU = patch.DepthU < work.Budget.MaximumDepth && patch.U.CanSplit;
                    bool canV = patch.DepthV < work.Budget.MaximumDepth && patch.V.CanSplit;
                    if (canU) { cutsU.Add(patch.U); }
                    if (canV) { cutsV.Add(patch.V); }
                    if (!canU && !canV) { return new(null, GeometryStop.Unresolved, work.Used, [all]); }
                }

                if (failed.Count == 0)
                {
                    work.Charge(patches.Length * 12L);
                    TriangleMesh3d mesh = CreateMesh(corners, materialGroup);
                    return new(mesh, GeometryStop.Complete, work.Used, [], deviation,
                        settings.MaximumAngleRadians.HasValue ? maxAngle : null);
                }

                var refined = new List<BoundedSurfacePatch>();
                foreach (BoundedSurfacePatch patch in patches)
                {
                    bool splitU = cutsU.Contains(patch.U);
                    bool splitV = cutsV.Contains(patch.V);
                    if (splitU && splitV) { AddBoth(patch); }
                    else if (splitU || splitV) { AddSplit(patch, splitU); }
                    else { refined.Add(patch); }
                }
                patches = refined.ToArray();

                void AddBoth(BoundedSurfacePatch patch)
                {
                    work.Charge(patch.ControlCount * (long)patch.ControlCount);
                    var (a, b) = patch.Split(true);
                    AddSplit(a, false);
                    AddSplit(b, false);
                }

                void AddSplit(BoundedSurfacePatch patch, bool alongU)
                {
                    work.Charge(patch.ControlCount * (long)patch.ControlCount);
                    var (a, b) = patch.Split(alongU);
                    refined.Add(a);
                    refined.Add(b);
                }
            }
        }
        catch (GeometryHalt halt) { return new(null, halt.Stop, work.Used, [all]); }
        catch (ArithmeticException) { return new(null, GeometryStop.NumericalFailure, work.Used, [all]); }
        catch (ArgumentOutOfRangeException) { return new(null, GeometryStop.NumericalFailure, work.Used, [all]); }
    }

    private readonly record struct SurfaceCorner(double U, double V, EvaluationSide USide, EvaluationSide VSide,
        Vector3d Position, MeshVertex3d Vertex);

    private readonly record struct SurfaceCell(SurfaceCorner A, SurfaceCorner B, SurfaceCorner C, SurfaceCorner D)
    {
        internal bool EdgePasses(double? limit) => EdgePass(A.Position, B.Position, limit) && EdgePass(A.Position, C.Position, limit)
            && EdgePass(B.Position, C.Position, limit) && EdgePass(B.Position, D.Position, limit) && EdgePass(C.Position, D.Position, limit);
    }

    private static SurfaceCorner Corner(SplineSurface3d surface, BoundedSurfacePatch patch, bool right, bool top)
    {
        double u = right ? patch.U.Maximum : patch.U.Minimum;
        double v = top ? patch.V.Maximum : patch.V.Minimum;
        double su = Canonical(u, surface.UAxis);
        double sv = Canonical(v, surface.VAxis);
        EvaluationSide us = NormalSide(su, surface.UAxis, right);
        EvaluationSide vs = NormalSide(sv, surface.VAxis, top);
        SurfaceJet3d jet = surface.Evaluate(su, sv, us, vs);
        Vector3d p = surface.EvaluatePosition(su, sv,
            surface.UAxis.Definition.ContinuityAt(su) < 0 ? us : EvaluationSide.Automatic,
            surface.VAxis.Definition.ContinuityAt(sv) < 0 ? vs : EvaluationSide.Automatic);
        Vector3d? n = null;
        MeshTangent? t = null;
        if (jet.HasDerivative(1, 0) && jet.HasDerivative(0, 1))
        {
            Vector3d a = jet.Derivative(1, 0);
            Vector3d b = jet.Derivative(0, 1);
            if (a != Vector3d.Zero && b != Vector3d.Zero)
            {
                Vector3d unit = a.Normalized();
                Vector3d cross = Vector3d.Cross(unit, b.Normalized());
                if (cross != Vector3d.Zero) { n = cross.Normalized(); t = new(unit, 1); }
            }
        }
        var uv = new MeshUv((u - surface.UAxis.Minimum) / (surface.UAxis.Maximum - surface.UAxis.Minimum),
            (v - surface.VAxis.Minimum) / (surface.VAxis.Maximum - surface.VAxis.Minimum));
        return new(u, v, us, vs, p, new(p, n, t, uv));

        static double Canonical(double p, SplineSurfaceAxis axis) => axis.IsPeriodic && p == axis.Maximum ? axis.Minimum : p;
        static EvaluationSide NormalSide(double p, SplineSurfaceAxis axis, bool upper) =>
            axis.Definition.ContinuityAt(p) < 1 && p > axis.Minimum && p < axis.Maximum
            ? (upper ? EvaluationSide.Left : EvaluationSide.Right) : EvaluationSide.Automatic;
    }

    private static TriangleMesh3d CreateMesh(SurfaceCell[] cells, int material)
    {
        var indices = new Dictionary<(double U, double V, EvaluationSide US, EvaluationSide VS), int>();
        var vertices = new List<MeshVertex3d>();
        var triangles = new MeshTriangle[checked(cells.Length * 2)];
        for (int i = 0; i < cells.Length; i++)
        {
            SurfaceCell cell = cells[i];
            int a = Index(cell.A);
            int b = Index(cell.B);
            int c = Index(cell.C);
            int d = Index(cell.D);
            triangles[2 * i] = new(a, b, c, material);
            triangles[2 * i + 1] = new(b, d, c, material);
        }
        return new(vertices.ToArray(), triangles, null);

        int Index(SurfaceCorner corner)
        {
            var key = (corner.U, corner.V, corner.USide, corner.VSide);
            if (indices.TryGetValue(key, out int index)) { return index; }
            indices.Add(key, vertices.Count);
            vertices.Add(corner.Vertex);
            return vertices.Count - 1;
        }
    }

    internal static void CheckSettings(TessellationSettings settings)
    {
        if (!(settings.ChordTolerance > 0) || !double.IsFinite(settings.ChordTolerance)
            || settings.MaximumAngleRadians is double angle && (!(angle > 0) || angle > System.Math.PI)
            || settings.MaximumEdgeLength is double length && (!(length > 0) || !double.IsFinite(length)))
        { throw new ArgumentOutOfRangeException(nameof(settings)); }
    }

    private static bool AnglePass(double? angle, TessellationSettings settings) =>
        !settings.MaximumAngleRadians.HasValue || angle <= settings.MaximumAngleRadians;
    internal static bool EdgePass(Vector3d a, Vector3d b, double? max) => !max.HasValue
        || (EnclosedVector.Point(a) - EnclosedVector.Point(b)).Norm().High <= max.Value;
    internal static double Uniform(double a, double b, int i, int count) => i == count - 1 ? b
        : System.Math.FusedMultiplyAdd((double)i / (count - 1), b - a, a);
    private static void RequireSamples(int count)
    {
        if (count < 2) { throw new ArgumentOutOfRangeException(nameof(count), "At least two samples are required."); }
    }
}
