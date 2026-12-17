using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Operations;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using QuantumDynamix.IO;
using MathBcl = System.Math;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

if (args is ["smoke"])
{
    ConsumerSmoke.Run();
    return;
}

if (args.Length is not (2 or 3) || args[0] is not ("preview" or "fit" or "mixed" or "first") || !int.TryParse(args[1], out int count) || count < 1)
{ throw new ArgumentException("Use 'smoke', 'preview|mixed|first <warm edits per window> [Distance|Time]' or 'fit <warm repetitions> [Distance|Time]'."); }
ProfileDomain? domain = args.Length == 2 ? null : args[2] switch
{
    "Distance" => ProfileDomain.Distance,
    "Time" => ProfileDomain.Time,
    _ => throw new ArgumentException("The profile domain must be Distance or Time.")
};
PreviewBenchmark.Run(count, domain, args[0]);

internal static class PreviewBenchmark
{
    internal const int Budget = 100_000_000;
    private static readonly double[] Bump = [0, 0, 0, 0, 256, -1024, 1536, -1024, 256];
    internal static readonly HeartlineReconstructionSettings Settings = new([1e-10])
    {
        PositionToleranceMetres = 2e-6, FrameAngleToleranceRadians = 2e-6, CurvatureTolerancePerMetre = 2e-7,
        UnbankedRollRateToleranceRadiansPerMetre = 2e-7, BankJoinToleranceRadians = 1e-10,
        StationMappingToleranceMetres = 1e-8, TimeMappingToleranceSeconds = 1e-8,
        MinimumForwardSpeedMetresPerSecond = 1e-4, MaximumStepMetres = 1, MaximumWork = 8_000_000
    };

    internal static void Run(int count, ProfileDomain? onlyDomain, string mode)
    {
        using Process process = Process.GetCurrentProcess();
        Console.Error.WriteLine($"{RuntimeInformation.OSDescription}, {RuntimeInformation.ProcessArchitecture}, {RuntimeInformation.FrameworkDescription}");
        PrintHash(typeof(FvdPreviewSession).Assembly);
        PrintHash(typeof(QuantumDynamix.Mathematics.MathFunction).Assembly);
        Console.WriteLine("domain,window_start_m,mode,iteration,status,accepted_start_m,accepted_end_m,reused_m,reconstruction_ms,consumer_ms,allocated_B,peak_working_set_B,work,failed_queries,fitting_ms,forward_verification_ms");

        foreach (ProfileDomain domain in new[] { ProfileDomain.Distance, ProfileDomain.Time })
        {
            if (onlyDomain is ProfileDomain selected && selected != domain) { continue; }
            int gen0 = GC.CollectionCount(0), gen1 = GC.CollectionCount(1), gen2 = GC.CollectionCount(2);
            TimeSpan pauses = GC.GetTotalPauseDuration();
            var fixture = new Fixture(domain);
            if (mode == "first")
            {
                Measure(new(), domain, new(0, 100), "cold", 0, fixture, 0, process);
                ReportGc(domain, gen0, gen1, gen2, pauses);
                continue;
            }
            if (mode == "mixed")
            {
                var mixed = new FvdPreviewSession();
                int[] order = [5, 3, 0, 3, 5, 0];
                for (int i = 1; i <= count; i++)
                {
                    int regionIndex = order[(i - 1) % order.Length];
                    var window = new FvdPreviewWindow(regionIndex * 100, (regionIndex + 1) * 100);
                    var measured = Measure(mixed, domain, window, "mixed", i, fixture, regionIndex, process);
                    if (!measured.Complete) throw new InvalidOperationException("Incomplete mixed preview");
                    long bytes = GC.GetTotalAllocatedBytes(true);
                    long start = Stopwatch.GetTimestamp();
                    var request = fixture.Edit(regionIndex, i % 2 == 1 ? 0.005 : 0.01);
                    var full = HeartlineReconstructor.Reconstruct(request, Settings);
                    var output = new ReconstructedHeartlineSample[401];
                    for (int j = 0; j < output.Length; j++) output[j] = full.Evaluate(window.StartMetres + j * 0.25);
                    double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
                    bytes = GC.GetTotalAllocatedBytes(true) - bytes;
                    process.Refresh();
                    Console.WriteLine($"{domain},{window.StartMetres},full,{i},Complete,0,600,0,,{ms:R},{bytes},{process.PeakWorkingSet64},{full.Diagnostics.WorkUsed},0,,");
                    GC.KeepAlive(output);
                    CheckFresh(mixed.Current, request, window, full);
                }
                ReportGc(domain, gen0, gen1, gen2, pauses);
                continue;
            }
            if (mode == "fit")
            {
                MeasureFit(domain, fixture, process, 0, "verified-fit-cold");
                for (int i = 1; i <= count; i++) { MeasureFit(domain, fixture, process, i, "verified-fit-warm"); }
                ReportGc(domain, gen0, gen1, gen2, pauses);
                continue;
            }
            foreach (int region in new[] { 0, 3, 5 })
            {
                var session = new FvdPreviewSession();
                var window = new FvdPreviewWindow(region * 100, (region + 1) * 100);
                var cold = new FvdPreviewSession();
                Measure(cold, domain, window, "cold", 0, fixture, region, process);
                var baseline = session.Submit(new(0, fixture.Edit(region, 0), Settings, new(0, 600), Budget));
                if (baseline.Status != FvdPreviewStatus.Complete) { throw new InvalidOperationException(baseline.Failure?.ToString()); }
                var acceptedTimes = new List<double>();
                int incomplete = 0;
                for (int run = 1; run <= count; run++)
                {
                    var measurement = Measure(session, domain, window, "warm", run, fixture, region, process);
                    if (measurement.Complete) { acceptedTimes.Add(measurement.Elapsed); } else { incomplete++; }
                }
                if (acceptedTimes.Count > 0)
                {
                    acceptedTimes.Sort();
                    Console.Error.WriteLine($"{domain} {window.StartMetres:F0}–{window.EndMetres:F0} m, {incomplete} incomplete, "
                        + $"p50 {Percentile(acceptedTimes, 0.50):F3} ms, p95 {Percentile(acceptedTimes, 0.95):F3} ms");
                }
                CheckFresh(session.Current, fixture.Edit(region, count % 2 == 1 ? 0.005 : 0.01), window);
            }
            MeasureFit(domain, fixture, process, 0, "verified-fit");
            ReportGc(domain, gen0, gen1, gen2, pauses);
        }
    }

    private static void ReportGc(ProfileDomain domain, int gen0, int gen1, int gen2, TimeSpan pauses) =>
        Console.Error.WriteLine($"{domain} GC {GC.CollectionCount(0) - gen0}/{GC.CollectionCount(1) - gen1}/{GC.CollectionCount(2) - gen2}, " +
            $"pauses {(GC.GetTotalPauseDuration() - pauses).TotalMilliseconds:F3} ms for entire series");

    private static (bool Complete, double Elapsed) Measure(FvdPreviewSession session, ProfileDomain domain,
        FvdPreviewWindow window, string mode, int run, Fixture fixture, int region, Process process)
    {
        long bytes = GC.GetTotalAllocatedBytes(precise: true);
        long start = Stopwatch.GetTimestamp();
        var request = fixture.Edit(region, run % 2 == 1 ? 0.005 : 0.01);
        var submission = new FvdPreviewRequest(run, request, Settings, window, Budget);
        long integration = Stopwatch.GetTimestamp();
        var result = session.Submit(submission);
        double reconstruction = Stopwatch.GetElapsedTime(integration).TotalMilliseconds;
        var samples = new ReconstructedHeartlineSample[401];
        int failures = 0;
        for (int i = 0; i < samples.Length; i++)
        {
            if (result.TryEvaluate(window.StartMetres + i * 0.25, EvaluationSide.Automatic, out samples[i]) != FvdPreviewQueryStatus.Sampled)
            { failures++; }
        }
        double consumer = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        long allocated = GC.GetTotalAllocatedBytes(precise: true) - bytes;
        process.Refresh();
        Console.WriteLine($"{domain},{window.StartMetres},{mode},{run},{result.Status},{result.Coverage?.Window.StartMetres},"
            + $"{result.Coverage?.Window.EndMetres},{result.ReusedThroughMetres},{reconstruction:R},{consumer:R},"
            + $"{allocated},{process.PeakWorkingSet64},{result.WorkUsed},{failures},,");
        return (result.Status == FvdPreviewStatus.Complete && failures == 0, consumer);
    }

    private static void CheckFresh(FvdPreviewResult? preview, HeartlineReconstructionRequest request, FvdPreviewWindow window, ReconstructedHeartline? reference = null)
    {
        if (preview?.Status != FvdPreviewStatus.Complete) { return; }
        var full = reference ?? HeartlineReconstructor.Reconstruct(request, Settings);
        double maxPosition = 0;
        for (int i = 0; i <= 400; i++)
        {
            double station = window.StartMetres + i * 0.25;
            Check(station, EvaluationSide.Automatic);
        }
        Check(window.StartMetres, EvaluationSide.Right);
        Check(window.EndMetres, EvaluationSide.Left);
        if (preview.Coverage!.Value.LeftAtStart) { Check(window.StartMetres, EvaluationSide.Left); }
        if (preview.Coverage.Value.RightAtEnd) { Check(window.EndMetres, EvaluationSide.Right); }

        Console.Error.WriteLine($"Maximum position difference (m) {maxPosition:R}");

        void Check(double station, EvaluationSide side)
        {
            var expected = full.Evaluate(station, side);
            if (preview.TryEvaluate(station, side, out var actual) != FvdPreviewQueryStatus.Sampled
                || (expected.UnbankedFrame.Position - actual.UnbankedFrame.Position).Length > 2e-5
                || (expected.UnbankedFrame.Forward - actual.UnbankedFrame.Forward).Length > 2e-5
                || (expected.BankedFrame.Up - actual.BankedFrame.Up).Length > 2e-5
                || MathBcl.Abs(expected.StationMetres - actual.StationMetres) > 2e-5
                || MathBcl.Abs(expected.BankRadians - actual.BankRadians) > 2e-5
                || MathBcl.Abs(expected.Motion.ElapsedSeconds - actual.Motion.ElapsedSeconds) > 2e-7
                || MathBcl.Abs(expected.Motion.HeartlineVelocityMetresPerSecond - actual.Motion.HeartlineVelocityMetresPerSecond) > 2e-6
                || MathBcl.Abs(expected.LateralCoordinateAccelerationMetresPerSecondSquared - actual.LateralCoordinateAccelerationMetresPerSecondSquared) > 5e-4
                || MathBcl.Abs(expected.VerticalCoordinateAccelerationMetresPerSecondSquared - actual.VerticalCoordinateAccelerationMetresPerSecondSquared) > 5e-4)
            { throw new InvalidOperationException($"Window comparison failed at {station:R} m ({side})."); }
            maxPosition = MathBcl.Max(maxPosition, (expected.UnbankedFrame.Position - actual.UnbankedFrame.Position).Length);
        }
    }

    private static void MeasureFit(ProfileDomain domain, Fixture fixture, Process process, int run, string mode)
    {
        double verificationMs = 0;
        using var listener = new ActivityListener
        {
            ShouldListenTo = source => source.Name == "QuantumDynamix.FVD",
            Sample = (ref ActivityCreationOptions<ActivityContext> _) => ActivitySamplingResult.AllData,
            ActivityStopped = activity => verificationMs += activity.Duration.TotalMilliseconds
        };
        ActivitySource.AddActivityListener(listener);
        long allocated = GC.GetTotalAllocatedBytes(precise: true);
        long start = Stopwatch.GetTimestamp();
        var request = fixture.Edit(3, 0.005);
        long reconstructionStart = Stopwatch.GetTimestamp();
        var full = HeartlineReconstructor.Reconstruct(request, Settings);
        double reconstructionMs = Stopwatch.GetElapsedTime(reconstructionStart).TotalMilliseconds;
        long fitStart = Stopwatch.GetTimestamp();
        var fit = HeartlineReconstructor.FitToTrack(full, new()
        {
            PositionToleranceMetres = 1e-3, TangentToleranceRadians = 1e-4, CurvatureTolerancePerMetre = 1e-5,
            BankedFrameToleranceRadians = 1e-4, BankRollToleranceRadians = 1e-4, StationDriftToleranceMetres = 1e-3,
            CoordinateAccelerationTolerancesMetresPerSecondSquared = new(0.005, 0.005, 0.005),
            MinimumContinuousKnotOrder = 2, MinimumParameterSpeed = 0.5,
            ArcLengthSettings = new(1e-8, 1e-10), FrameTransportToleranceRadians = 1e-7,
            MaximumVerificationSpacingMetres = 0.25, MaximumVerificationSamples = 200_000,
            MaximumControlPoints = 700, MaximumRefinementPasses = 14
        });
        double fittingMs = Stopwatch.GetElapsedTime(fitStart).TotalMilliseconds - verificationMs;
        double consumerMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        long bytes = GC.GetTotalAllocatedBytes(precise: true) - allocated;
        process.Refresh();
        Console.WriteLine($"{domain},300,{mode},{run},{(fit.Succeeded ? "Complete" : fit.Failure?.Code.ToString())},0,"
            + $"{full.LengthMetres:R},0,{reconstructionMs:R},{consumerMs:R},{bytes},{process.PeakWorkingSet64},"
            + $"{full.Diagnostics.WorkUsed},,{fittingMs:R},{verificationMs:R}");
        if (!fit.Succeeded) { Console.Error.WriteLine(fit.Failure); }
    }

    private static double Percentile(List<double> sorted, double p) => sorted[(int)MathBcl.Ceiling(sorted.Count * p) - 1];

    private static void PrintHash(Assembly assembly)
    {
        using var file = File.OpenRead(assembly.Location);
        Console.Error.WriteLine($"{assembly.GetName().Name} {Convert.ToHexString(SHA256.HashData(file))}");
    }

    internal sealed class Fixture
    {
        private readonly ProfileDomain domain;
        private readonly Region[] regions;
        private readonly ScalarTimeline bank;
        private readonly LongitudinalTrajectory trajectory;

        internal Fixture(ProfileDomain domain)
        {
            this.domain = domain;
            double maximum = domain == ProfileDomain.Distance ? 600 : 30;
            var motion = new Region(domain, 0, maximum, new Dictionary<string, ScalarTimeline>
            {
                ["motion"] = new(domain, [ScalarFunctions.Constant(0, maximum, 0)])
            });
            var acceleration = new LongitudinalAccelerationProfile([new(motion, "motion")], 0, [0, 0, 0, 0]);
            trajectory = domain == ProfileDomain.Distance
                ? acceleration.IntegrateDistance(20, new(1e-9, 1e-9, 32, 100_000) { UseAnalyticAccelerationPrimitives = true })
                : acceleration.IntegrateTime(new(0, 20), new(1e-9, 1e-9, 32, 100_000));
            bank = new(ProfileDomain.Distance, Enumerable.Range(0, 6)
                .Select(i => Segment(100 * i, 100 * (i + 1), -0.15, 0.30)));
            regions = Enumerable.Range(0, 6).Select(region => MakeRegion(region, 0)).ToArray();
        }

        internal HeartlineReconstructionRequest Edit(int region, double amount)
        {
            Region[] edited = (Region[])regions.Clone();
            edited[region] = MakeRegion(region, amount);
            return new(edited, "lateral", "vertical", trajectory, RigidPose3d.Identity, bank);
        }

        private Region MakeRegion(int index, double amount)
        {
            double width = domain == ProfileDomain.Distance ? 100 : 5;
            double start = width * index, end = width * (index + 1);
            return new(domain, start, end, new Dictionary<string, ScalarTimeline>
            {
                ["lateral"] = new(domain, [Segment(start, end, amount - 4, 8)]),
                ["vertical"] = new(domain, [Segment(start, end, 2, 0)])
            });
        }

        private static ScalarFunction Segment(double start, double end, double constant, double linear)
        {
            // Compose ((constant + linear*u) * 256*u^4*(1-u)^4) with the affine map to u.
            var coefficients = new double[Bump.Length + 1];
            for (int i = 0; i < Bump.Length; i++)
            {
                coefficients[i] += constant * Bump[i];
                coefficients[i + 1] += linear * Bump[i];
            }
            var shape = ScalarFunctions.Polynomial(0, 1, coefficients);
            return ScalarFunctions.Compose(shape, ScalarFunctions.Polynomial(start, end, [0, 1 / (end - start)]));
        }
    }
}

internal static class ConsumerSmoke
{
    internal static void Run()
    {
        var fixture = new PreviewBenchmark.Fixture(ProfileDomain.Distance);
        var session = new FvdPreviewSession();
        var preview = session.Submit(new(0, fixture.Edit(0, 0), PreviewBenchmark.Settings, new(0, 100), PreviewBenchmark.Budget));
        if (preview.Status != FvdPreviewStatus.Complete || !ReferenceEquals(preview, session.Current)
            || preview.TryEvaluate(50, EvaluationSide.Automatic, out var sample) != FvdPreviewQueryStatus.Sampled
            || MathBcl.Abs(sample.Motion.HeartlineVelocityMetresPerSecond - 20) > 1e-6)
        { throw new InvalidOperationException($"Public preview smoke check failed: {preview.Status} {preview.Failure}."); }

        var bodyState = new RigidBodyState(RigidPose3d.Identity, new(10, 0, 0), default);
        var drag = ParameterizedLoads.AerodynamicDrag(bodyState, default, default, 1.2, 0.5, 2);
        var empty = new RigidBodyMassProperties(100, Matrix3x3d.Identity);
        var loaded = FixedPassengerLoads.Combine(empty, default, [new(25, new(new(1, 0, 0), Quaterniond.Identity))]);
        double drive = TrackDeviceForceLaws.ForceLimitedPropulsion(7, 4, 5);
        if (loaded.Body.Mass != 125 || MathBcl.Abs(drag.Loads.Force.X + 60) > 1e-10 || drive != 5)
        { throw new InvalidOperationException("Load smoke check failed."); }

        var clock = new EngineeringSimulationClock<double>(0, 0.005, 0, 1);
        var run = clock.AdvanceTo(0.005, 2, (step, _) => new(1, new(step.Sequence, step.StartTimeSeconds,
            new(step.EndLimitSeconds, 1, EngineeringFidelity.LevelA,
                air: [new("chassis", EngineeringValue<Vector3d>.FromValue(drag.BodyPointVelocityRelativeToAir))])), 1));
        if (run.Status != EngineeringAdvanceStatus.ReachedTarget || !clock.TryRead(out var stepRecord))
        { throw new InvalidOperationException("Accepted-record smoke check failed."); }
        var header = EngineeringRecordJson.ReadHeader(EngineeringRecordJson.WriteHeader(new(1, "example", "model", "solver", default)));
        var copy = EngineeringRecordJson.ReadStep(EngineeringRecordJson.WriteStep(stepRecord!), header);
        if (copy.Snapshot.Air[0].RelativeVelocityMetresPerSecond.Value != drag.BodyPointVelocityRelativeToAir)
        { throw new InvalidOperationException("Interchange smoke check failed."); }

        var track = new HeartlineTrack(SplineCurve3d.Clamped([default, new(20, 0, 0)], 1), Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 20));
        var top = SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1);
        var rail = new RailDefinition("rail", TrackOffsetProfile.Constant(default, 20), new([top]), ScalarFunctions.Constant(0, 20, 0));
        var rails = new RailGeometry(track, new([rail]), new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
        var edgeA = new DirectedTrackGeometry(new("a", "start", "seam", 10, [new("A", 0, 10)]), rails, 1, 0, 10);
        var edgeB = new DirectedTrackGeometry(new("b", "seam", "end", 10, [new("B", 0, 10)]), rails, 1, 10, 20);
        var route = new GeometryBackedRoute(new("route", [new("a"), new("b")]), [edgeA, edgeB]);
        if (RailJunction.Validate(edgeA, TrackTravelDirection.Forward, edgeB, TrackTravelDirection.Forward,
            [new("rail", "rail", 1, 1)], new(1e-4, 1e-4, 1e-4)).Status != RailJunctionStatus.Aligned
            || route.Footprint(9, 11).Spans.Count != 2)
        { throw new InvalidOperationException("Directed geometry smoke check failed."); }

        var wheelState = new RigidBodyState(new(new(5, 0, 0.18), new(0.5, 0.5, 0.5, 0.5)), default, default);
        var contact = new WheelRailContactSystem(new([new(12, Matrix3x3d.Identity)], []), rails,
            [new("wheel", 0, RigidPose3d.Identity, new(0.18, 0.024, 0.1))],
            [new("patch", "rail", 0, 4.8, 5.2, 0.4, 0.6, RailMaterialSide.PositiveAreaVector)], [new("wheel", "patch")]);
        var support = ContactMultibodyIntegrator.StepFrictionlessMotion(contact, new([wheelState]), 0, 0.001,
            (_, _) => [new(new(0, 0, -12 * 9.81), default)], new(0.02, 0.1, 1e-5, 1e-5));
        if (support.ResolvedReactions is null || MathBcl.Abs(support.WorldContactImpulse.Z - 0.11772) > 1e-8)
        { throw new InvalidOperationException("Frictionless motion smoke check failed."); }

        var certified = ContactMultibodyIntegrator.CertifyCoulombImpulse(contact, new([wheelState]), 0, 0.001,
            (_, _) => [new(new(0, 0, -12 * 9.81), default)], new(0.02, 0.1, 1e-5, 1e-5), new(0.20), 100_000);
        if (certified.Status is not (CoulombImpulseStatus.ProvenUniqueMotion or CoulombImpulseStatus.BoundedMotion)
            || certified.PostImpulseVelocityState?.Bodies[0].Pose != wheelState.Pose
            || certified.WorldContactImpulse is not { } impulse || MathBcl.Abs(impulse.Z - 0.11772) > 1e-8)
        { throw new InvalidOperationException($"Coulomb certificate smoke check failed: {certified.Status} {certified.Diagnostic}."); }
        var interval = new AcceptedStepRecord(stepRecord!.Sequence, stepRecord.StartTimeSeconds, stepRecord.Snapshot,
            stepRecord.Events, stepRecord.ContactLoads,
            [new("train", default, EngineeringValue<Vector3d>.FromValue(impulse), default, default)]);
        var intervalCopy = EngineeringRecordJson.ReadStep(EngineeringRecordJson.WriteStep(interval), header);
        if (intervalCopy.ContactResultants[0].WorldImpulseNewtonSeconds.Value != impulse)
        { throw new InvalidOperationException("Contact resultant interchange smoke check failed."); }
        Console.WriteLine("Public FVD, loads, clock, records, directed geometry, frictionless contact and the frozen Coulomb certificate passed against the staged DLL pair.");
    }
}
