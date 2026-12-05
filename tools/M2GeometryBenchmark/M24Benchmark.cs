#if ALPHA2_API
using System.Diagnostics;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;
using QuantumDynamix.Track;

internal static class M24Benchmark
{
    private const string Version = "m24-track-v1";
    private static readonly GeometryBudget Budget = new(6_000_000, 20);

    internal static void Run(int runs)
    {
        Console.WriteLine("fixture,nominal_length_m,station_length_m,operation,run,ms,allocated_bytes,vertices,triangles,instances,processed,unresolved,max_error");
        foreach (int length in new[] { 500, 1000, 2000, 3000, 5000 }) { RunLayout(length, runs); }
        using var process = Process.GetCurrentProcess();
        Console.Error.WriteLine($"Peak process working set bytes={process.PeakWorkingSet64}");
    }

    private static void RunLayout(int length, int runs)
    {
        const double gauge = 2.2;
        int controlCount = 17 + length / 140;
        Vector3d[] authored = Enumerable.Range(0, controlCount).Select(i =>
        {
            double x = (double)i / (controlCount - 1);
            return new Vector3d(x, 0.014 * System.Math.Sin(7 * System.Math.PI * x) + 0.002 * System.Math.Cos(12 * System.Math.PI * x),
                0.009 * System.Math.Sin(9 * System.Math.PI * x) + 0.004 * System.Math.Cos(3 * System.Math.PI * x));
        }).ToArray();
        SplineCurve3d unscaled = SplineCurve3d.Clamped(authored, 5);
        double scale = length / new ArcLengthMap(unscaled).Length;
        SplineCurve3d center = AffineTransform3d.Scale(scale).TransformCurve(unscaled);
        double stationLength = new ArcLengthMap(center).Length;
        double wave = 5 * System.Math.PI / stationLength;
        var bank = new CustomFunction(0, stationLength,
            (s, _) =>
            {
                double sn = System.Math.Sin(wave * s), cs = System.Math.Cos(wave * s);
                return new(0.26 * sn, 0.26 * wave * cs, -0.26 * wave * wave * sn, -0.26 * wave * wave * wave * cs);
            });
        var track = new HeartlineTrack(center, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, stationLength), bank);
        var section = new RailCrossSection([TrackProfiles.Circle(0.11)]);
        var rail = new RailGeometry(track, new([
            new("left", TrackOffsetProfile.Constant(new(0, gauge / 2, 0), stationLength), section, Zero()),
            new("right", TrackOffsetProfile.Constant(new(0, -gauge / 2, 0), stationLength), section, Zero())]),
            new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
        IScalarFunction Zero() => new CustomFunction(0, stationLength, (_, _) => new(0));

        var left = new TrackSweepComponent("left-rail", "left");
        var right = new TrackSweepComponent("right-rail", "right");
        var spine = new TrackSweepComponent("spine", profile: TrackProfiles.Circle(0.23),
            localOffset: new(0, 0, -0.4), endProfile: TrackProfiles.Circle(0.32),
            transitionStations: new(stationLength * 0.39, stationLength * 0.54), materialGroup: 2);
        var wider = new TrackSweepComponent("spine", profile: TrackProfiles.Circle(0.25),
            localOffset: new(0, 0, -0.4), endProfile: TrackProfiles.Circle(0.36),
            transitionStations: new(stationLength * 0.39, stationLength * 0.54), materialGroup: 2);
        var repeated = new List<TrackRepeatedComponent> { new("ties", Tie(gauge), 2.5, localOffset: new(0, 0, -0.22)) };
        if (length >= 2000) { repeated.Add(new("links", Tie(0.9), 4.25, 0.5, new(0, 0, -0.65), 0.35)); }
        var style = new TrackMeshDefinition([left, right, spine], repeated);
        var edited = new TrackMeshDefinition([left, right, wider], repeated);
        var sweepsOnly = new TrackMeshDefinition([left, right, spine]);
        var placementOnly = new TrackMeshDefinition([], repeated);
        var settings = new TrackMeshSettings(new(0.012), 8, 0.055);
        int regionCount = (int)System.Math.Ceiling(stationLength / 75);
        var regions = Enumerable.Range(0, regionCount).Select(i => new TrackGeometryRegion($"region-{i:000}",
            stationLength * i / regionCount, i == regionCount - 1 ? stationLength : stationLength * (i + 1) / regionCount)).ToArray();

        TrackMeshSnapshot existing = Require(new TrackMeshSession().Build(1, rail, style, regions, settings, budget: Budget));
        var session = new TrackMeshSession();
        _ = Require(session.Build(1, rail, style, regions, settings, 1, Budget));

        var boxes = existing.Chunks.Where(x => x.Mesh is not null).Select((x, i) => new SpatialItem<int>(i, x.Mesh!.Bounds!.Value, i)).ToArray();
        var spatial = new SpatialIndex3d<int>(boxes);
        var editBox = boxes[boxes.Length / 2] with { Bounds = boxes[boxes.Length / 2].Bounds.Expand(0.02) };
        var queryBoxes = boxes.Select(x => x.Bounds.Expand(0.2)).ToArray();
        var counts = new int[queryBoxes.Length];

        var curvePieces = Enumerable.Range(0, 8).Select(i =>
        {
            double u = 0.12 + 0.095 * i;
            return SplineCurveEditing.Trim(center, u, u + 0.012);
        }).ToArray();
        var obstacles = curvePieces.Select((piece, i) =>
        {
            Vector3d p = piece.Evaluate((piece.Minimum + piece.Maximum) * 0.5).Position;
            return new ClearanceObstacle($"obstacle-{i}", new(p + new Vector3d(-2, 2.5, 1), p + new Vector3d(2, 5.5, 2.5)));
        }).ToArray();
        var sweeps = curvePieces.Select((piece, i) => new ClearanceSweep($"sweep-{i}", piece, ClearanceEnvelope.Sphere(0.5))).ToArray();
        var limits = new ClearanceSettings(0.4, 0.05, 0.03, budget: Budget);
        SplineCurve3d circle = TrackProfiles.Circle(0.38);
        var patch = new SplineSurface3d(new(circle.Definition.Degree, circle.Definition.Knots), SplineSurfaceAxis.Clamped(2, 1),
            circle.ControlPoints.Concat(circle.ControlPoints.Select(p => p + new Vector3d(2, 0, 0))),
            circle.Definition.Weights.Concat(circle.Definition.Weights));

        for (int run = 0; run <= runs; run++)
        {
            int iteration = run;
            Measure("curve-tessellation", () =>
            {
                var result = SplineTessellation.Tessellate(center, new(0.025), Budget);
                if (result.Stop != GeometryStop.Complete) { throw new InvalidOperationException("Curve tessellation fixture failed."); }
                return new(Processed: result.Edges.Count, Error: result.Edges.Max(x => x.ChordErrorUpperBound));
            });
            Measure("surface-tessellation", () =>
            {
                var result = SplineTessellation.Tessellate(patch, new(0.01), Budget);
                if (result.Mesh is not TriangleMesh3d mesh) { throw new InvalidOperationException("Surface tessellation fixture failed."); }
                return new(mesh.Vertices.Count, mesh.Triangles.Count, Error: result.TriangleErrorUpperBound!.Value);
            });
            Measure("track-full", () => Snapshot(Require(new TrackMeshSession().Build(1, rail, style, regions, settings, budget: Budget)), 0));
            Measure("track-sweeps", () => Snapshot(Require(new TrackMeshSession().Build(1, rail, sweepsOnly, regions, settings, budget: Budget)), 0));
            Measure("track-placement", () => Snapshot(Require(new TrackMeshSession().Build(1, rail, placementOnly, regions, settings, budget: Budget)), 0));
            Measure("track-spine-edit", () =>
            {
                var result = session.Build(iteration + 2, rail, iteration % 2 == 0 ? edited : style, regions, settings, 1, Budget);
                if (result.ReusedChunks != regionCount * (2 + repeated.Count))
                { throw new InvalidOperationException("An unaffected region was regenerated."); }
                return Snapshot(Require(result), result.ReusedChunks);
            });
            Measure("bvh-build", () => new(Processed: new SpatialIndex3d<int>(boxes).Count));
            Measure("bvh-refit", () => new(Processed: spatial.Refit([editBox]).Count));
            Measure("bvh-overlap-batch", () =>
            {
                spatial.CountOverlaps(queryBoxes, counts);
                if (counts.Any(c => c < 1)) { throw new InvalidOperationException("BVH lost a source box."); }
                return new(Processed: queryBoxes.Length);
            });
            Measure("minimum-distance-batch", () =>
            {
                int unresolved = 0;
                double width = 0;
                for (int i = 0; i < curvePieces.Length - 1; i++)
                {
                    var result = SplineProximity.MinimumDistance(curvePieces[i], curvePieces[i + 1], 0.03, Budget);
                    if (result.Stop != GeometryStop.Complete) { unresolved++; }
                    else { width = System.Math.Max(width, result.UpperBound!.Value - result.LowerBound); }
                }
                return new(Processed: curvePieces.Length - 1, Unresolved: unresolved, Error: width);
            });
            Measure("clearance-batch", () =>
            {
                int unresolved = 0;
                double width = 0;
                for (int i = 0; i < sweeps.Length; i++)
                {
                    var result = GeometricClearance.Screen(sweeps[i], obstacles[i], limits);
                    if (result.Status is ClearanceStatus.Unresolved or ClearanceStatus.InvalidGeometry) { unresolved++; }
                    if (result.Search is { UpperBound: double upper } s) { width = System.Math.Max(width, upper - s.LowerBound); }
                }
                return new(Processed: sweeps.Length, Unresolved: unresolved, Error: width);
            });

            void Measure(string operation, Func<Counts> action)
            {
                long bytes = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                Counts result = action();
                double milliseconds = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
                long allocation = GC.GetAllocatedBytesForCurrentThread() - bytes;
                if (iteration > 0)
                {
                    Console.WriteLine($"{Version},{length},{stationLength:F6},{operation},{iteration},{milliseconds:F6},{allocation}," +
                        $"{result.Vertices},{result.Triangles},{result.Instances},{result.Processed},{result.Unresolved},{result.Error:R}");
                }
            }
        }
    }

    private static TrackMeshSnapshot Require(TrackMeshBuildResult result) =>
        result.Status == TrackMeshStatus.Published && result.Snapshot is not null ? result.Snapshot
            : throw new InvalidOperationException($"Track fixture failed: {result.Status}, {result.Diagnostic}");

    private static Counts Snapshot(TrackMeshSnapshot snapshot, int reused)
    {
        int vertices = 0, triangles = 0, instances = 0, uncertified = 0;
        double deviation = 0;
        foreach (var chunk in snapshot.Chunks)
        {
            vertices += chunk.Mesh?.Vertices.Count ?? 0;
            triangles += chunk.Mesh?.Triangles.Count ?? 0;
            instances += chunk.Instances.Count;
            uncertified += chunk.UnresolvedSweepCells.Count;
            deviation = System.Math.Max(deviation, chunk.ObservedDeviation);
        }
        return new(vertices, triangles, instances, reused, uncertified, deviation);
    }

    private static TriangleMesh3d Tie(double gauge) => new([new(new(-0.2, -gauge * 0.65, 0)), new(new(0.2, -gauge * 0.65, 0)),
        new(new(-0.2, gauge * 0.65, 0)), new(new(0.2, gauge * 0.65, 0))], [new(0, 1, 2, 3), new(1, 3, 2, 3)]);

    private readonly record struct Counts(int Vertices = 0, int Triangles = 0, int Instances = 0, int Processed = 0,
        int Unresolved = 0, double Error = 0);
}
#endif
