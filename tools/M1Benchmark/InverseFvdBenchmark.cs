using System.Diagnostics;
using System.Globalization;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;

internal static class InverseFvdBenchmark
{
    internal static void Run(string workload, int warmRuns)
    {
        using Process process = Process.GetCurrentProcess();
        Console.WriteLine("fixture,run,elapsed_ms,allocated_bytes,work,verified_samples,position_error_m,frame_error_rad,curvature_error_per_m,speed_error_m_per_s,roll_error_rad_per_s,force_error_m_per_s2");
        for (int run = 0; run <= warmRuns; run++)
        {
            long allocated = GC.GetAllocatedBytesForCurrentThread();
            long started = Stopwatch.GetTimestamp();
            (int work, InverseHeartlineFitErrors error) = workload == "inverse-fvd" ? Inverse() : Closure();
            double elapsed = Stopwatch.GetElapsedTime(started).TotalMilliseconds;
            allocated = GC.GetAllocatedBytesForCurrentThread() - allocated;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{workload},{run},{elapsed:R},{allocated},{work},{error.VerifiedSamples},{error.PositionMetres:R},{error.OrientationRadians:R},{error.CurvaturePerMetre:R},{error.SpeedMetresPerSecond:R},{error.RollRateRadiansPerSecond:R},{error.SpecificForceMetresPerSecondSquared:R}"));
        }
        process.Refresh();
        Console.WriteLine($"# peak working set bytes={process.PeakWorkingSet64}");
    }

    private static (int, InverseHeartlineFitErrors) Inverse()
    {
        const double speed = 10;
        const double distance = 100;
        double radius = 2 * distance / System.Math.PI;
        Vector3d gravity = new(0, 0, -10);
        var profiles = new InverseHeartlineProfiles(Constant(ProfileDomain.Distance, distance, speed * speed / radius),
            Constant(ProfileDomain.Distance, distance, 10), Constant(ProfileDomain.Distance, distance, 0));
        InverseHeartlineResult source = InverseHeartlineReconstructor.Reconstruct(new(profiles, RigidPose3d.Identity, speed, gravity),
            new() { MaximumStep = 2.5 });
        InverseHeartlineFitResult fitted = InverseHeartlineSpline.Fit(source, gravity, new());
        if (fitted.Status != InverseHeartlineFitStatus.Verified || !fitted.Errors.HasValue)
        { throw new InvalidOperationException($"{source.Status}, {fitted.Status}: {fitted.Message}"); }
        return (source.Evaluations, fitted.Errors.Value);
    }

    private static (int, InverseHeartlineFitErrors) Closure()
    {
        const double speed = 5;
        const double radius = 10;
        double exactDuration = 2 * System.Math.PI * radius / speed / 3;
        var initial = new HybridHeartlineStart(RigidPose3d.Identity, speed);
        var tolerances = new HybridHeartlineTolerances(ForceOnsetMetresPerSecondCubed: 1e-6);
        HybridHeartlineOptimizationResult optimized = HybridHeartlineOptimizer.Optimize((values, _) =>
            [Region("first", values[0]), Region("second", values[0]), Region("third", values[0])],
            [new OptimizationVariable(0.01, exactDuration - 0.02, exactDuration + 0.02)],
            [[exactDuration - 0.016], [exactDuration + 0.02]], initial, Vector3d.Zero, tolerances,
            options: new NonlinearOptimizationOptions { MaximumEvaluations = 250 });
        if (!optimized.IsFeasible) { throw new InvalidOperationException($"{optimized.Optimization.Status}: {optimized.Endpoint}"); }
        HybridHeartlineJoin seam = optimized.Endpoint!.Value;
        return (optimized.Optimization.Evaluations, new(seam.PositionMetres, seam.OrientationRadians, seam.CurvaturePerMetre!.Value,
            seam.SpeedMetresPerSecond, seam.RollRateRadiansPerSecond!.Value, seam.SpecificForceMetresPerSecondSquared!.Value, 2, 1));

        HybridHeartlineRegion Region(string id, double duration) => HybridHeartlineRegion.ForceAuthored(id,
            new(Constant(ProfileDomain.Time, duration, speed * speed / radius), Constant(ProfileDomain.Time, duration, 0),
                Constant(ProfileDomain.Time, duration, 0)), new() { MaximumStep = 0.2 });
    }

    private static ScalarTimeline Constant(ProfileDomain domain, double end, double value) =>
        new(domain, [FunctionSegment.Transition(0, end, value, value)]);
}
