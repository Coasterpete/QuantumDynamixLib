using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Track;

/// <summary>A reusable mesh and placement transform in world metres, associated with a heartline station.</summary>
public readonly record struct TrackMeshInstance(GeometryChunkId Component, long PlacementIndex, double StationMetres,
    TriangleMesh3d Geometry, AffineTransform3d Placement);

/// <summary>An immutable region/component geometry chunk with separate sampled and certified error evidence.</summary>
public sealed class TrackMeshChunk
{
    internal TrackMeshChunk(GeometryChunkId id, TrackGeometryRegion region, TriangleMesh3d? mesh,
        TrackMeshInstance[] instances, double error, double? bound, GeometryRegion[] unresolved)
    {
        Id = id; Region = region; Mesh = mesh; Instances = Array.AsReadOnly(instances);
        ObservedDeviation = error; CertifiedDeviationUpperBound = bound; UnresolvedSweepCells = Array.AsReadOnly(unresolved);
    }
    /// <summary>Gets the stable authored identity.</summary>
    public GeometryChunkId Id { get; }
    /// <summary>Gets the originating station region.</summary>
    public TrackGeometryRegion Region { get; }
    /// <summary>Gets the FP64 sweep mesh for a swept component.</summary>
    public TriangleMesh3d? Mesh { get; }
    /// <summary>Gets repeated placements for an instanced component.</summary>
    public IReadOnlyList<TrackMeshInstance> Instances { get; }
    /// <summary>Gets the largest sampled point-to-corresponding-triangle deviation in metres.</summary>
    public double ObservedDeviation { get; }
    /// <summary>Gets the maximum bound if the full sweep was certified by the supplied provider.</summary>
    public double? CertifiedDeviationUpperBound { get; }
    /// <summary>Gets station/profile cells without a sufficient conservative triangle error bound.</summary>
    public IReadOnlyList<GeometryRegion> UnresolvedSweepCells { get; }
}

/// <summary>Atomically published immutable track geometry.</summary>
public sealed class TrackMeshSnapshot
{
    internal TrackMeshSnapshot(long revision, TrackMeshChunk[] chunks)
    { Revision = revision; Chunks = Array.AsReadOnly(chunks); }
    /// <summary>Gets the published request revision.</summary>
    public long Revision { get; }
    /// <summary>Gets the ordered geometry chunks.</summary>
    public IReadOnlyList<TrackMeshChunk> Chunks { get; }
}

/// <summary>Publication outcome of a revision-aware mesh build.</summary>
public enum TrackMeshStatus
{
    /// <summary>A complete visual snapshot was published. Per-chunk evidence states which sweep cells were certified.</summary>
    Published,
    /// <summary>A newer or equal requested revision superseded this build.</summary>
    Superseded,
    /// <summary>The caller cancelled the build.</summary>
    Cancelled,
    /// <summary>The work budget was exhausted.</summary>
    WorkLimit,
    /// <summary>A required profile tessellation did not establish coverage.</summary>
    UnresolvedProfile,
    /// <summary>The input geometry or evaluated frame was numerically unusable.</summary>
    InvalidGeometry
}

/// <summary>Outcome, reuse counts and current immutable publication.</summary>
public readonly record struct TrackMeshBuildResult(TrackMeshStatus Status, TrackMeshSnapshot? Snapshot, int ReusedChunks,
    int ReusedFrames, int EvaluatedFrames, int WorkUsed, string? Diagnostic = null);

/// <summary>Revision-aware generator for swept track profiles and repeated components.</summary>
public sealed class TrackMeshSession
{
    private readonly object gate = new();
    private long? requested;
    private Cache? published;

    /// <summary>Gets the last atomically published snapshot.</summary>
    public TrackMeshSnapshot? Current { get { lock (gate) { return published?.Snapshot; } } }

    /// <summary>Builds the requested station regions and publishes only if the revision is still current.</summary>
    /// <remarks>Supply an immutable input revision only if the geometry, station map, profiles and callbacks are frozen
    /// for that token. Reuse additionally requires the same source object and region/component/settings dependencies.</remarks>
    public TrackMeshBuildResult Build(long revision, RailGeometry track, TrackMeshDefinition style,
        IEnumerable<TrackGeometryRegion> regions, TrackMeshSettings settings, long? immutableInputRevision = null,
        GeometryBudget? budget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(track);
        ArgumentNullException.ThrowIfNull(style);
        ArgumentNullException.ThrowIfNull(regions);
        ArgumentNullException.ThrowIfNull(settings);
        TrackGeometryRegion[] array = regions.OrderBy(r => r.StartMetres).ThenBy(r => r.Id, StringComparer.Ordinal).ToArray();
        ValidateRegions(array, track.HeartlineLength);
        var work = new GeometryWork(budget, cancellationToken);
        Cache? earlier;
        lock (gate)
        {
            if (requested.HasValue && revision <= requested.Value) { return new(TrackMeshStatus.Superseded, published?.Snapshot, 0, 0, 0, 0); }
            requested = revision;
            earlier = published;
        }

        bool stableSource = earlier is not null && immutableInputRevision.HasValue
            && earlier.SourceRevision == immutableInputRevision && ReferenceEquals(earlier.Track, track);
        bool stableSettings = stableSource && ReferenceEquals(earlier!.Settings, settings);
        var chunks = new List<TrackMeshChunk>();
        var chunkCache = new Dictionary<GeometryChunkId, (object Component, TrackMeshChunk Chunk)>();
        var frames = new Dictionary<FrameKey, CurveFrame>();
        var profiles = new Dictionary<TrackSweepComponent, ProfileStrip[]>();
        int reused = 0;
        int reusedFrames = 0;
        int evaluatedFrames = 0;
        TrackMeshStatus status = TrackMeshStatus.Published;
        string? message = null;
        try
        {
            Check(0);
            foreach (TrackGeometryRegion region in array)
            {
                foreach (TrackSweepComponent component in style.Sweeps)
                {
                    Check(1);
                    GeometryChunkId id = new(region.Id, component.Id, component.RailBoundary);
                    if (Reuse(id, region, component)) { continue; }
                    if (!profiles.TryGetValue(component, out ProfileStrip[]? strips))
                    {
                        strips = MakeStrips(track, component, settings, work, cancellationToken);
                        profiles.Add(component, strips);
                    }
                    var chunk = Sweep(track, region, id, component, strips, settings, Frame, Check, work.Budget.MaximumDepth);
                    Add(id, component, chunk);
                }
                foreach (TrackRepeatedComponent component in style.Repeated)
                {
                    Check(1);
                    GeometryChunkId id = new(region.Id, component.Id);
                    if (Reuse(id, region, component)) { continue; }
                    Add(id, component, Place(track, region, id, component, Frame, Check));
                }
            }
            if (stableSource && reused > 0)
            {
                // Import the still-valid frames for retained chunks so a later component edit
                // can reuse them even after a revision with no corresponding geometry work.
                if (frames.Count == 0) { frames = earlier!.Frames; }
                else
                {
                    foreach (var item in earlier!.Frames)
                    {
                        Check(1);
                        frames.TryAdd(item.Key, item.Value);
                    }
                }
            }
            Check(0);
        }
        catch (SupersededBuild) { status = TrackMeshStatus.Superseded; }
        catch (GeometryHalt halt)
        {
            status = halt.Stop switch
            {
                GeometryStop.Cancelled => TrackMeshStatus.Cancelled,
                GeometryStop.WorkLimit => TrackMeshStatus.WorkLimit,
                GeometryStop.Unresolved => TrackMeshStatus.UnresolvedProfile,
                _ => TrackMeshStatus.InvalidGeometry
            };
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException
            or KeyNotFoundException)
        { status = TrackMeshStatus.InvalidGeometry; message = error.Message; }

        lock (gate)
        {
            if (requested != revision) { status = TrackMeshStatus.Superseded; }
            if (status == TrackMeshStatus.Published && cancellationToken.IsCancellationRequested)
            { status = TrackMeshStatus.Cancelled; }
            if (status == TrackMeshStatus.Published)
            {
                published = new(track, settings, immutableInputRevision, new(revision, chunks.ToArray()), chunkCache, frames);
            }
            return new(status, published?.Snapshot, reused, reusedFrames, evaluatedFrames, work.Used, message);
        }

        void Check(long amount)
        {
            work.Charge(amount);
            lock (gate) { if (requested != revision) { throw new SupersededBuild(); } }
        }

        bool Reuse(GeometryChunkId id, TrackGeometryRegion region, object component)
        {
            if (!stableSettings || !earlier!.Chunks.TryGetValue(id, out var candidate)
                || candidate.Chunk.Region != region || !ReferenceEquals(candidate.Component, component))
            { return false; }
            reused++;
            Add(id, component, candidate.Chunk);
            return true;
        }

        void Add(GeometryChunkId id, object component, TrackMeshChunk chunk)
        { chunks.Add(chunk); chunkCache.Add(id, (component, chunk)); }

        CurveFrame Frame(string? railId, double station, EvaluationSide side)
        {
            var key = new FrameKey(railId, station, side);
            if (frames.TryGetValue(key, out CurveFrame hit)) { reusedFrames++; return hit; }
            if (stableSource && earlier!.Frames.TryGetValue(key, out hit))
            { frames.Add(key, hit); reusedFrames++; return hit; }
            Check(1);
            CurveFrame frame = railId is null ? SpineFrame(track, station, side) : track.Evaluate(railId, station, side).SectionFrame;
            frames.Add(key, frame); evaluatedFrames++;
            return frame;
        }
    }

    private sealed record Cache(RailGeometry Track, TrackMeshSettings Settings, long? SourceRevision, TrackMeshSnapshot Snapshot,
        Dictionary<GeometryChunkId, (object Component, TrackMeshChunk Chunk)> Chunks, Dictionary<FrameKey, CurveFrame> Frames);
    private sealed class SupersededBuild : Exception;
    private readonly record struct FrameKey(string? Rail, double Station, EvaluationSide Side);
    private readonly record struct ProfilePoint(double U, EvaluationSide Side, Vector3d Start, Vector3d End,
        Vector3d StartTangent, Vector3d EndTangent);
    private readonly record struct ProfileStrip(ProfilePoint A, ProfilePoint B, ProfilePoint Midpoint);

    private static void ValidateRegions(TrackGeometryRegion[] regions, double length)
    {
        var ids = new HashSet<string>(StringComparer.Ordinal);
        double previous = 0;
        foreach (var r in regions)
        {
            if (string.IsNullOrWhiteSpace(r.Id) || !ids.Add(r.Id) ||
                !(r.StartMetres >= previous && r.EndMetres > r.StartMetres && r.EndMetres <= length))
            { throw new ArgumentException("Regions require unique IDs and disjoint, increasing station intervals.", nameof(regions)); }
            previous = r.EndMetres;
        }
    }

    private static CurveFrame SpineFrame(RailGeometry geometry, double station, EvaluationSide side)
    {
        TrackOffsetSample sample = geometry.EvaluateCenterline(null, station, side);
        Vector3d forward = sample.Curve.FirstDerivative.Normalized();
        Vector3d left = Vector3d.Cross(Vector3d.Cross(forward, sample.Frame.Left), forward).Normalized();
        return new(sample.Curve.Position, forward, left, Vector3d.Cross(forward, left));
    }

    private static ProfileStrip[] MakeStrips(RailGeometry track, TrackSweepComponent component, TrackMeshSettings settings,
        GeometryWork work, CancellationToken token)
    {
        SplineCurve3d start = component.Profile ?? track.Arrangement.GetRail(component.RailId!).CrossSection.Boundaries[component.RailBoundary];
        SplineCurve3d end = component.EndProfile ?? start;
        double[] cuts = Tessellate(start);
        if (!ReferenceEquals(start, end)) { cuts = cuts.Concat(Tessellate(end)).Distinct().Order().ToArray(); }
        work.Charge(cuts.Length * 3L);
        var strips = new ProfileStrip[cuts.Length - 1];
        for (int i = 0; i < strips.Length; i++)
        {
            double a = cuts[i], b = cuts[i + 1];
            EvaluationSide endSide = b == start.Maximum || start.Definition.ContinuityAt(b) < 1 || end.Definition.ContinuityAt(b) < 1
                ? EvaluationSide.Left : EvaluationSide.Right;
            strips[i] = new(At(a, EvaluationSide.Right), At(b, endSide),
                At(a * 0.5 + b * 0.5, EvaluationSide.Right));
        }
        return strips;

        ProfilePoint At(double u, EvaluationSide side)
        {
            var a = start.Evaluate(u, side, 1);
            var b = ReferenceEquals(start, end) ? a : end.Evaluate(u, side, 1);
            return new(u, side, a.Position, b.Position, a.FirstDerivative, b.FirstDerivative);
        }

        double[] Tessellate(SplineCurve3d curve)
        {
            int remaining = work.Budget.MaximumWork - work.Used;
            if (remaining < 1) { throw new GeometryHalt(GeometryStop.WorkLimit); }
            CurveTessellation result = SplineTessellation.Tessellate(curve, settings.Profile,
                new(remaining, work.Budget.MaximumDepth), token);
            work.Charge(result.WorkUsed);
            if (result.Stop != GeometryStop.Complete) { throw new GeometryHalt(result.Stop); }
            return result.Edges.Select(e => e.Start.Parameter).Append(curve.Maximum).ToArray();
        }
    }

    private static TrackMeshChunk Sweep(RailGeometry track, TrackGeometryRegion region, GeometryChunkId id,
        TrackSweepComponent component, ProfileStrip[] strips, TrackMeshSettings settings,
        Func<string?, double, EvaluationSide, CurveFrame> frame, Action<long> charge, int maxDepth)
    {
        var vertices = new List<MeshVertex3d>();
        var triangles = new List<MeshTriangle>();
        var indexed = new Dictionary<(double S, EvaluationSide SS, double V, EvaluationSide VS), int>();
        var missing = new List<GeometryRegion>();
        double observed = 0;
        double maxBound = 0;
        double[] breaks = track.Breakpoints.Concat(component.TransitionStations is ParameterInterval t ? [t.Minimum, t.Maximum] : [])
            .Where(s => s > region.StartMetres && s < region.EndMetres).Prepend(region.StartMetres).Append(region.EndMetres)
            .Distinct().Order().ToArray();
        var sided = track.Breakpoints.ToHashSet();
        for (int i = 1; i < breaks.Length; i++)
        {
            double a = breaks[i - 1], b = breaks[i];
            double pieces = System.Math.Ceiling((b - a) / settings.MaximumStationStep);
            if (!double.IsFinite(pieces) || pieces >= int.MaxValue) { throw new GeometryHalt(GeometryStop.WorkLimit); }
            charge((long)pieces);
            int count = (int)pieces;
            for (int k = 1; k <= count; k++)
            {
                double s0 = SplineTessellation.Uniform(a, b, k - 1, count + 1);
                double s1 = SplineTessellation.Uniform(a, b, k, count + 1);
                if (!(s0 < s1)) { throw new ArithmeticException("A track station segment is below binary64 resolution."); }
                Visit(new(s0, s1), k == count && (sided.Contains(s1) || s1 == track.HeartlineLength), 0);
            }
        }
        return new(id, region, new(vertices.ToArray(), triangles.ToArray(), id), [], observed,
            missing.Count == 0 ? maxBound : null, missing.ToArray());

        void Visit(ParameterInterval interval, bool leftAtEnd, int depth)
        {
            charge(strips.Length * 5L);
            EvaluationSide endSide = leftAtEnd ? EvaluationSide.Left : EvaluationSide.Right;
            CurveFrame a = Frame(interval.Minimum, EvaluationSide.Right);
            CurveFrame b = Frame(interval.Maximum, endSide);
            CurveFrame m = Frame(interval.Middle, EvaluationSide.Right);
            var cells = new Cell[strips.Length];
            bool refine = false;
            for (int i = 0; i < strips.Length; i++)
            {
                var strip = strips[i];
                var p = new ParameterInterval(strip.A.U, strip.B.U);
                MeshVertex3d aa = Vertex(a, interval.Minimum, strip.A), ba = Vertex(b, interval.Maximum, strip.A);
                MeshVertex3d ab = Vertex(a, interval.Minimum, strip.B), bb = Vertex(b, interval.Maximum, strip.B);
                Vector3d middle = Vertex(m, interval.Middle, strip.Midpoint).Position;
                Vector3d diagonal = ba.Position * 0.5 + ab.Position * 0.5;
                double sampled = (middle - diagonal).Length;
                double? bound = settings.ErrorBound?.Invoke(new(id, interval, p, aa.Position, ba.Position, ab.Position, bb.Position));
                if (bound.HasValue && (!(bound.Value >= 0) || !double.IsFinite(bound.Value)))
                { throw new ArithmeticException("A sweep bound must be a finite nonnegative distance."); }
                bool edgePass = SplineTessellation.EdgePass(aa.Position, ba.Position, settings.Profile.MaximumEdgeLength)
                    && SplineTessellation.EdgePass(ab.Position, bb.Position, settings.Profile.MaximumEdgeLength)
                    && SplineTessellation.EdgePass(aa.Position, ab.Position, settings.Profile.MaximumEdgeLength)
                    && SplineTessellation.EdgePass(ba.Position, bb.Position, settings.Profile.MaximumEdgeLength)
                    && SplineTessellation.EdgePass(ba.Position, ab.Position, settings.Profile.MaximumEdgeLength);
                cells[i] = new(aa, ba, ab, bb, sampled, edgePass ? bound : null);
                refine |= sampled > settings.SweepTolerance || bound > settings.SweepTolerance || !edgePass;
            }

            if (refine && depth < maxDepth && interval.CanSplit)
            {
                var split = interval.Bisect();
                Visit(split.Left, false, depth + 1);
                Visit(split.Right, leftAtEnd, depth + 1);
                return;
            }

            for (int i = 0; i < strips.Length; i++)
            {
                var strip = strips[i];
                Cell c = cells[i];
                if (c.Bound is double upper && upper <= settings.SweepTolerance)
                { maxBound = System.Math.Max(maxBound, upper); }
                else { missing.Add(new(interval, new(strip.A.U, strip.B.U))); }
                observed = System.Math.Max(observed, c.Sampled);
                int ia = Index(interval.Minimum, EvaluationSide.Right, strip.A, c.A);
                int ib = Index(interval.Maximum, endSide, strip.A, c.B);
                int ic = Index(interval.Minimum, EvaluationSide.Right, strip.B, c.C);
                int id = Index(interval.Maximum, endSide, strip.B, c.D);
                triangles.Add(component.ReverseWinding ? new(ia, ic, ib, component.MaterialGroup)
                    : new(ia, ib, ic, component.MaterialGroup));
                triangles.Add(component.ReverseWinding ? new(ib, ic, id, component.MaterialGroup)
                    : new(ib, id, ic, component.MaterialGroup));
            }
        }

        CurveFrame Frame(double s, EvaluationSide side) => frame(component.RailId, s, side).Banked(component.SectionRollRadians);

        MeshVertex3d Vertex(CurveFrame f, double station, ProfilePoint point)
        {
            double factor = component.TransitionStations is ParameterInterval t
                ? System.Math.Clamp((station - t.Minimum) / (t.Maximum - t.Minimum), 0, 1) : 0;
            Vector3d local = point.Start * (1 - factor) + point.End * factor + component.LocalOffset;
            Vector3d tangent = f.Transform(point.StartTangent * (1 - factor) + point.EndTangent * factor);
            Vector3d cross = Vector3d.Cross(f.Forward, tangent);
            Vector3d? normal = cross == Vector3d.Zero ? null : cross.Normalized();
            if (component.ReverseWinding && normal.HasValue) { normal = -normal.Value; }
            return new(f.Position + f.Transform(local), normal,
                normal.HasValue ? new MeshTangent(f.Forward, component.ReverseWinding ? -1 : 1) : null,
                new(station, point.U));
        }

        int Index(double s, EvaluationSide side, ProfilePoint profile, MeshVertex3d vertex)
        {
            var key = (s, side, profile.U, profile.Side);
            if (indexed.TryGetValue(key, out int i)) { return i; }
            indexed.Add(key, vertices.Count);
            vertices.Add(vertex);
            return vertices.Count - 1;
        }
    }

    private readonly record struct Cell(MeshVertex3d A, MeshVertex3d B, MeshVertex3d C, MeshVertex3d D, double Sampled, double? Bound);

    private static TrackMeshChunk Place(RailGeometry track, TrackGeometryRegion region, GeometryChunkId id,
        TrackRepeatedComponent component, Func<string?, double, EvaluationSide, CurveFrame> frame, Action<long> charge)
    {
        var instances = new List<TrackMeshInstance>();
        double first = System.Math.Max(0, System.Math.Floor((region.StartMetres - component.FirstStationMetres) / component.SpacingMetres));
        if (!double.IsFinite(first) || first >= 4_503_599_627_370_496)
        { throw new ArithmeticException("The station lattice index exceeds the exact binary64 integer range."); }
        double previous = -1;
        for (long i = (long)first; ; i++)
        {
            charge(1);
            double s = System.Math.FusedMultiplyAdd(i, component.SpacingMetres, component.FirstStationMetres);
            if (s > region.EndMetres || s == region.EndMetres && region.EndMetres != track.HeartlineLength) { break; }
            if (!(s > previous)) { throw new ArithmeticException("Repeated stations collapse at binary64 precision."); }
            previous = s;
            if (s < region.StartMetres) { continue; }
            CurveFrame f = frame(component.RailId, s, s == track.HeartlineLength ? EvaluationSide.Left : EvaluationSide.Right)
                .Banked(component.SectionRollRadians);
            Matrix3x3d rotation = new(f.Forward.X, f.Left.X, f.Up.X, f.Forward.Y, f.Left.Y, f.Up.Y,
                f.Forward.Z, f.Left.Z, f.Up.Z);
            instances.Add(new(id, i, s, component.Mesh,
                new(rotation * component.LocalOrientation.ToRotationMatrix(), f.Position + f.Transform(component.LocalOffset))));
        }
        return new(id, region, null, instances.ToArray(), 0, null, []);
    }
}
