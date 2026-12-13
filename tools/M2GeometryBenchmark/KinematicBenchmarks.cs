#if ALPHA3_API && M4_API
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Operations;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;

internal static class KinematicBenchmarks
{
    private const int Samples = 384;

    internal static void Run(Action<string, int, Func<(long, double, double)>> measure)
    {
        var parent = new RigidPose3d(new(3, 1, -2), Quaterniond.FromAxisAngle(Vector3d.UnitY, -Math.PI / 2));
        var child = new RigidPose3d(new(1, 0, 0.2), parent.Orientation);
        var targets = new KinematicGuideTarget[Samples][];
        for (int i = 0; i < Samples; i++)
        {
            double angle = HingeAngle(i);
            targets[i] = [new(new(3, 0, 0.2), parent.Position + new Vector3d(2 * Math.Cos(angle), 2 * Math.Sin(angle), 0))];
        }
        // Retain every input, including historical refusals, for matched DLL comparisons.
        var hingeStatuses = new ArticulatedPlacementStatus[Samples];
        int hingeRuns = 0;
        double maxAcceptedMetres = 0;
        measure("hinge-fit-384", Samples, () => Fit(false));
        Console.WriteLine($"# hinge complete={hingeStatuses.Count(status => status == ArticulatedPlacementStatus.Complete)}, " +
            $"unresolved={hingeStatuses.Count(status => status == ArticulatedPlacementStatus.Unresolved)}, " +
            $"unresolved_indices={string.Join(' ', Enumerable.Range(0, Samples).Where(i => hingeStatuses[i] == ArticulatedPlacementStatus.Unresolved))}");
        Console.WriteLine($"# maximum accepted guide residual (m)={maxAcceptedMetres:R}");
        // Separately compare identical accepted coverage on the M4.S.1 intersection.
        measure("hinge-common-361", Samples - 23, () => Fit(true));

        const double heartRadius = 10, guideRadius = 9.5, wheelRadius = 0.2, reference = 4.123;
        var quadrature = new QuadratureSettings(1e-12, 1e-13);
        var curve = SplineCurve3d.Clamped([new(heartRadius, 0, 0), new(heartRadius, heartRadius, 0), new(0, heartRadius, 0)],
            2, [1, Math.Sqrt(0.5), 1]);
        var track = new HeartlineTrack(curve, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 16), lengthSettings: quadrature);
        double length = track.HeartlineStations.Length;
        var rail = new RailDefinition("inner", TrackOffsetProfile.Constant(new(0, 0.5, 0), length),
            new([SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1)]), new CustomFunction(0, length, (_, _) => new(0)));
        var geometry = new RailGeometry(track, new([rail]), new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
        var a = Bind("a", "start", "seam", 0, length / 2);
        var b = Bind("b", "seam", "end", length / 2, length);
        var route = new GeometryBackedRoute(new RideRoute("wheel", [new("a"), new("b")]), [a, b]);
        var path = new KinematicWheelPath(route, ["inner", "inner"], 1e-9, quadrature);
        var mounts = new RigidPose3d[Samples];
        for (int i = 0; i < Samples; i++)
        {
            double theta = Station(i) / heartRadius;
            mounts[i] = new(new(guideRadius * Math.Cos(theta), guideRadius * Math.Sin(theta), wheelRadius),
                Quaterniond.FromAxisAngle(Vector3d.UnitZ, theta + Math.PI));
        }
        measure("wheel-sample-384", Samples, Sample);

        static double HingeAngle(int i) => 0.1 + i * 0.001;
        static double Station(int i) => 1 + i * 0.031;
        DirectedTrackGeometry Bind(string id, string from, string to, double start, double end) =>
            new(new(id, from, to, end - start, [new(id, 0, end - start)], true), geometry, 0, start, end);

        (long, double, double) Fit(bool commonOnly)
        {
            long work = 0;
            double error = 0;
            for (int i = 0; i < Samples; i++)
            {
                if (commonOnly && i is >= 161 and <= 183) { continue; }
                var fit = KinematicHingePlacement.Fit(parent, child, targets[i], -1, 1, 0, 1e-8);
                work += fit.Evaluations;
                if (hingeRuns > 0 && fit.Status != hingeStatuses[i])
                { throw new InvalidOperationException($"Hinge fit {i} changed status between runs."); }
                hingeStatuses[i] = fit.Status;
                if (!commonOnly && fit.Status == ArticulatedPlacementStatus.Unresolved && fit.ChildWorldPose is null) { continue; }
                if (fit.AngleRadians is not double angle || fit.Status != ArticulatedPlacementStatus.Complete
                    || fit.ChildWorldPose is null || fit.MaximumGuideResidualMetres is not double residual || !(residual <= 1e-8))
                { throw new InvalidOperationException($"Hinge fit {i} failed with {fit.Status}."); }
                maxAcceptedMetres = Math.Max(maxAcceptedMetres, residual);
                error = Math.Max(error, Math.Abs(angle - HingeAngle(i)));
            }
            if (error > 1e-8) { throw new InvalidOperationException("Hinge angle exceeded its reference tolerance."); }
            hingeRuns++;
            return (work, error, 0);
        }

        (long, double, double) Sample()
        {
            double error = 0;
            for (int i = 0; i < Samples; i++)
            {
                double station = Station(i);
                var sample = path.Sample(station, reference, 0, mounts[i], -Vector3d.UnitZ, wheelRadius, 1e-9, 1e-9);
                if (sample is not { } accepted) { throw new InvalidOperationException($"Wheel sample {i} failed."); }
                double expected = (station - reference) / heartRadius * guideRadius / wheelRadius;
                error = Math.Max(error, Math.Abs(accepted.PhaseRadians - expected));
            }
            if (error > 1e-9) { throw new InvalidOperationException("Wheel phase exceeded its reference tolerance."); }
            return (Samples, error, 0);
        }
    }
}
#endif
