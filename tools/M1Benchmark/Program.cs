using System.Diagnostics;
using System.Reflection;
using System.Security.Cryptography;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

using System.Globalization;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
if (args[0] == "gpu-input")
{
    GpuReference.Run(args[1]);
    return;
}
if (args[0] is "inverse-fvd" or "closure")
{
    InverseFvdBenchmark.Run(args[0], int.Parse(args[1], CultureInfo.InvariantCulture));
    return;
}
bool timeAuthored = args[0] == "time";
bool acceleratingDistance = args[0] == "accelerating";
bool varyingDistance = args[0] == "varying";
bool traceTrajectoryColdRun = (acceleratingDistance || varyingDistance) && args.Length > 2;
bool useAnalyticDistance = traceTrajectoryColdRun && args[2] == "analytic";
if (traceTrajectoryColdRun && args[2] is not ("analytic" or "reference"))
{ throw new ArgumentException("Select analytic or reference for the distance acceleration benchmark."); }
int runs = int.Parse(args[1], CultureInfo.InvariantCulture);
var sdk = typeof(HeartlineReconstructor).Assembly;
Type? probe = sdk.GetType("M1Probe");
using var process = Process.GetCurrentProcess();

if (args[0] == "preview")
{
    string method = args.Length > 2 && args[2] == "analytic" ? "RunAnalytic" : "Run";
    sdk.GetType("M1PreviewExperiment", throwOnError: true)!.GetMethod(method)!.Invoke(null, [runs]);
    return;
}
Console.WriteLine("fixture,run,operation,ms,bytes,gen0,gen1,gen2,quadrature,basis,squared_speed,elapsed_time");
if (args[0] == "batch")
{
    RunBatch();
    return;
}
if (args[0] == "managed-solvers")
{
    RunManagedSolvers();
    return;
}
for (int run = 0; run <= runs; run++)
{
    const double duration = 15, acceleration = 0.2;
    double length = timeAuthored ? 262.5 : 600;
    double speed = timeAuthored ? 16 : 20;
    int waves = timeAuthored ? 4 : 6;
    double phase = 2 * System.Math.PI * waves / length;
    ProfileDomain domain = timeAuthored ? ProfileDomain.Time : ProfileDomain.Distance;
    var regions = new Region[waves];
    for (int i = 0; i < regions.Length; i++)
    {
        double s0 = length * i / waves;
        double s1 = length * (i + 1) / waves;
        double start = timeAuthored ? TimeAt(s0) : s0;
        double end = timeAuthored ? (i == waves - 1 ? duration : TimeAt(s1)) : s1;
        double localStart = s0;
        regions[i] = new(domain, start, end, new Dictionary<string, ScalarTimeline>
        {
            ["lateral"] = Timeline(domain, start, end, x => 4 * System.Math.Sin(phase * LocalStation(x))),
            ["vertical"] = Timeline(domain, start, end, x => 2 * System.Math.Sin(
                timeAuthored ? phase * LocalStation(x) * 2 + 0.3 : 2 * phase * LocalStation(x) + 0.3))
        });
        double LocalStation(double x) => timeAuthored ? x * speed + 0.5 * acceleration * x * x : x - localStart;
    }

    double maximum = timeAuthored ? duration : length;
    double authoredAcceleration = timeAuthored || acceleratingDistance ? acceleration : varyingDistance ? 0.05 : 0;
    double endAcceleration = varyingDistance ? 0.35 : authoredAcceleration;
    var longitudinal = new ScalarTimeline(domain, [FunctionSegment.Transition(0, maximum, authoredAcceleration, endAcceleration)]);
    var motionProfile = new LongitudinalAccelerationProfile(
        [new(new Region(domain, 0, maximum, new Dictionary<string, ScalarTimeline> { ["longitudinal"] = longitudinal }), "longitudinal")],
        -1, [0, 0, 0, 0]);
    var motion = Measure("trajectory-build", () => timeAuthored
        ? motionProfile.IntegrateTime(new(0, speed), new(1e-9, 1e-9, 32, 50_000))
        : motionProfile.IntegrateDistance(speed, new(1e-9, 1e-9, 32, 100_000)
        { UseAnalyticAccelerationPrimitives = useAnalyticDistance }), run);
    double checksum = Measure("trajectory-queries", () =>
    {
        double sum = 0;
        for (int i = 0; i < 4_096; i++)
        {
            var m = motion.Sample(maximum * (i + 0.375) / 4096);
            sum += m.HeartlineVelocityMetresPerSecond + m.ElapsedSeconds + m.HeartlineStationMetres;
        }
        return sum;
    }, run);
    if (acceleratingDistance || varyingDistance)
    {
        if (varyingDistance)
        {
            double maxVelocityError = 0, maxTimeError = 0;
            double slope = (endAcceleration - authoredAcceleration) / maximum;
            for (int i = 0; i <= 400; i++)
            {
                double s = maximum * i / 400;
                var sample = motion.Sample(s);
                double root = System.Math.Sqrt(speed * speed + 2 * authoredAcceleration * s + slope * s * s);
                double elapsed = System.Math.Log((System.Math.Sqrt(slope) * root + slope * s + authoredAcceleration)
                    / (System.Math.Sqrt(slope) * speed + authoredAcceleration)) / System.Math.Sqrt(slope);
                maxVelocityError = System.Math.Max(maxVelocityError, System.Math.Abs(sample.HeartlineVelocityMetresPerSecond - root));
                maxTimeError = System.Math.Max(maxTimeError, System.Math.Abs(sample.ElapsedSeconds - elapsed));
            }
            if (run > 0) { Console.WriteLine($"# linear acceleration analytic max speed={maxVelocityError:R} time={maxTimeError:R}"); }
        }
        if (run > 0) { Console.WriteLine($"# checksum={checksum:R}"); }
        continue;
    }
    var bank = Timeline(ProfileDomain.Distance, 0, length,
        s => 0.15 * System.Math.Sin(phase * (timeAuthored ? s : s % (length / waves)) + 0.2),
        timeAuthored ? null : Enumerable.Range(1, waves - 1).Select(i => length * i / waves).ToArray());
    var settings = new HeartlineReconstructionSettings([1e-10], null)
    {
        PositionToleranceMetres = 2e-6, FrameAngleToleranceRadians = 2e-6, CurvatureTolerancePerMetre = 2e-7,
        UnbankedRollRateToleranceRadiansPerMetre = 2e-7, BankJoinToleranceRadians = 1e-10,
        StationMappingToleranceMetres = 1e-8, TimeMappingToleranceSeconds = 1e-8,
        MinimumForwardSpeedMetresPerSecond = 1e-4, MaximumStepMetres = 1, MaximumWork = 8_000_000
    };
    var request = new HeartlineReconstructionRequest(regions, "lateral", "vertical", motion, RigidPose3d.Identity, bank);
    var source = Measure("reconstruction", () => HeartlineReconstructor.Reconstruct(request, settings), run);
    var fitSettings = new HeartlineFitSettings
    {
        PositionToleranceMetres = 3e-5, TangentToleranceRadians = 4e-6, CurvatureTolerancePerMetre = 4e-6,
        BankedFrameToleranceRadians = 3e-6, BankRollToleranceRadians = 3e-6, StationDriftToleranceMetres = 3e-5,
        CoordinateAccelerationTolerancesMetresPerSecondSquared = new(5e-4, 5e-4, 5e-4),
        MinimumContinuousKnotOrder = 2, MinimumParameterSpeed = 0.5, ArcLengthSettings = new(2e-9, 0),
        FrameTransportToleranceRadians = 1e-9, MaximumVerificationSpacingMetres = 0.3,
        MaximumVerificationSamples = 100_000, MaximumControlPoints = 512, MaximumRefinementPasses = 12
    };
    var fit = Measure("quintic-fit", () => HeartlineReconstructor.FitToTrack(source, fitSettings), run);
    if (!fit.Succeeded) { throw new InvalidOperationException(fit.Failure?.ToString()); }
    var curve = fit.Track!.Heartline;
    var map = Measure("arc-map", () => new ArcLengthMap(curve, fitSettings.ArcLengthSettings), run);
    checksum += Measure("arc-queries", () =>
    {
        double sum = 0;
        for (int i = 0; i < 4_096; i++)
        {
            double u = curve.Minimum + (curve.Maximum - curve.Minimum) * (i + 0.375) / 4096;
            sum += map.StationAt(u);
        }
        return sum;
    }, run);
    checksum += Measure("arc-inversions", () =>
    {
        double sum = 0;
        for (int i = 0; i < 4_096; i++) { sum += map.Invert(map.Length * (i + 0.375) / 4096).Parameter; }
        return sum;
    }, run);

    if (run > 0)
    {
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        void Add(double value) => hash.AppendData(BitConverter.GetBytes(value));
        void AddVector(Vector3d v) { Add(v.X); Add(v.Y); Add(v.Z); }
        foreach (double station in source.BoundaryStationsMetres) { Add(station); }
        foreach (double knot in curve.Definition.Knots) { Add(knot); }
        foreach (var p in curve.ControlPoints) { AddVector(p); }
        foreach (var node in map.Nodes) { Add(node.Parameter); Add(node.Station); }
        for (int i = 0; i <= 400; i++)
        {
            double s = source.LengthMetres * i / 400;
            foreach (var side in new[] { EvaluationSide.Left, EvaluationSide.Right })
            {
                var sample = source.Evaluate(s, side);
                AddVector(sample.UnbankedFrame.Position);
                AddVector(sample.UnbankedFrame.Forward);
                AddVector(sample.BankedFrame.Up);
                Add(sample.Motion.ElapsedSeconds);
                Add(sample.Motion.HeartlineVelocityMetresPerSecond);
                Add(sample.Motion.EstimatedAbsoluteError.ElapsedTimeSeconds);
                Add(fit.GetFittedStation(s));
            }
        }
        Console.WriteLine($"# SHA256={Convert.ToHexString(hash.GetHashAndReset())} checksum={checksum:R} work={source.Diagnostics.WorkUsed} passes={fit.Diagnostics.RefinementPasses} samples={fit.Diagnostics.VerificationSamples} controls={curve.Definition.ControlPointCount}");
        Console.WriteLine($"# position={fit.Diagnostics.MaximumPositionErrorMetres:R} tangent={fit.Diagnostics.MaximumTangentErrorRadians:R} curvature={fit.Diagnostics.MaximumCurvatureErrorPerMetre:R} station={fit.Diagnostics.MaximumStationDriftMetres:R} acceleration={fit.Diagnostics.MaximumCoordinateAccelerationErrorsMetresPerSecondSquared}");
    }

    double TimeAt(double s) => 2 * s / (speed + System.Math.Sqrt(speed * speed + 2 * acceleration * s));
}
process.Refresh();
Console.WriteLine($"# peak working set bytes={process.PeakWorkingSet64}");

T Measure<T>(string label, Func<T> action, int run)
{
    probe?.GetMethod("Reset")?.Invoke(null, null);
    long bytes = GC.GetAllocatedBytesForCurrentThread();
    int gen0 = GC.CollectionCount(0), gen1 = GC.CollectionCount(1), gen2 = GC.CollectionCount(2);
    long start = Stopwatch.GetTimestamp();
    T result = action();
    double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
    bytes = GC.GetAllocatedBytesForCurrentThread() - bytes;
    if (run > 0 || traceTrajectoryColdRun)
    {
        long[] data = (long[]?)probe?.GetMethod("Read")?.Invoke(null, null) ?? new long[13];
        Console.WriteLine($"{args[0]},{run},{label},{ms:F6},{bytes},{GC.CollectionCount(0) - gen0},{GC.CollectionCount(1) - gen1},{GC.CollectionCount(2) - gen2},{data[0]},{data[1]},{data[2]},{data[3]}");
        if (label == "quintic-fit")
        {
            double verifyMs = 1000.0 * data[4] / Stopwatch.Frequency;
            Console.WriteLine($"{args[0]},{run},forward-verification,{verifyMs:F6},{data[5]},{data[6]},{data[7]},{data[8]},{data[9]},{data[10]},{data[11]},{data[12]}");
        }
    }
    return result;
}

static ScalarTimeline Timeline(ProfileDomain domain, double start, double end, Func<double, double> value, double[]? boundaries = null) =>
    new(domain, [new CustomFunction(start, end, (x, _) => new(value(x), derivativeOrder: 0), boundaries)]);

void RunManagedSolvers()
{
    const int size = 48, systems = 128;
    var matrix = new double[size, size];
    var targets = new double[systems][];
    for (int row = 0; row < size; row++)
    {
        matrix[row, row] = 4;
        if (row > 0) { matrix[row, row - 1] = matrix[row - 1, row] = -1; }
    }
    for (int i = 0; i < systems; i++)
    {
        var rhs = new double[size];
        for (int row = 0; row < size; row++)
        {
            rhs[row] = 4 * Expected(i, row) - (row > 0 ? Expected(i, row - 1) : 0)
                - (row + 1 < size ? Expected(i, row + 1) : 0);
        }
        targets[i] = rhs;
    }
    var options = new LinearSolveOptions();
    double maximumError = 0;
    for (int run = 0; run <= runs; run++)
    {
        Measure("linear-spd-128x48", () =>
        {
            for (int i = 0; i < systems; i++)
            {
                var result = LinearSolvers.SolvePositiveDefinite(matrix, targets[i], options);
                if (result.Solution is not { } solution) { throw new InvalidOperationException($"Linear solve {i} failed: {result.Status}."); }
                for (int row = 0; row < size; row++)
                { maximumError = System.Math.Max(maximumError, System.Math.Abs(solution[row] - Expected(i, row))); }
            }
            return maximumError;
        }, run);
    }
    if (maximumError > 1e-11) { throw new InvalidOperationException("Linear solve exceeded its analytic reference tolerance."); }
    Console.WriteLine($"# maximum_error={maximumError:R}");
    static double Expected(int system, int row) => (row - system) / 16.0;
}

void RunBatch()
{
    const int count = 4096;
    var curve = SplineCurve3d.Clamped(Enumerable.Range(0, 256)
        .Select(i => new Vector3d(i, System.Math.Sin(i / 8.0), System.Math.Cos(i / 11.0))), 5,
        Enumerable.Range(0, 256).Select(i => 0.8 + 0.2 * (i % 5)));
    var map = new ArcLengthMap(curve, new QuadratureSettings(2e-9, 0));
    const BindingFlags nonPublic = BindingFlags.Instance | BindingFlags.NonPublic;
    Type curveType = typeof(SplineCurve3d);
    var batch = curveType.GetMethod("EvaluateBatch", BindingFlags.Public | nonPublic)!.CreateDelegate<CurveBatch>(curve);
    var scalar = curveType.GetMethod("Evaluate", nonPublic, [typeof(double), typeof(EvaluationSide), typeof(int)])!
        .CreateDelegate<CurveScalar>(curve);
    var invert = typeof(ArcLengthMap).GetMethod("InvertBatch", nonPublic)!.CreateDelegate<StationBatch>(map);
    double[] ordered = Enumerable.Range(0, count).Select(i => map.Length * (i + 0.375) / count).ToArray();
    double[] shuffled = Enumerable.Range(0, count).Select(i => ordered[(i * 2053) % count]).ToArray();
    var roots = new ArcLengthInversion[count];
    var expectedRoots = new ArcLengthInversion[count];
    var parameters = new double[count];
    var actual = new CurveJet3d[count];
    var expected = new CurveJet3d[count];
    for (int run = 0; run <= runs; run++)
    {
        foreach (var (label, input) in new[] { ("ordered", ordered), ("shuffled", shuffled) })
        {
            Measure($"invert-{label}-scalar", () =>
            {
                for (int i = 0; i < count; i++) { expectedRoots[i] = map.Invert(input[i]); }
                return 0;
            }, run);
            Measure($"invert-{label}-batch", () => { invert(input, roots); return 0; }, run);
            if (!roots.SequenceEqual(expectedRoots)) { throw new InvalidOperationException("Batch inversion differs."); }
            for (int i = 0; i < count; i++) { parameters[i] = roots[i].Parameter; }
            foreach (int order in new[] { 0, 1, 3 })
            {
                Measure($"jet-{label}-{order}-scalar", () =>
                {
                    for (int i = 0; i < count; i++) { expected[i] = scalar(parameters[i], EvaluationSide.Right, order); }
                    return 0;
                }, run);
                Measure($"jet-{label}-{order}-batch", () =>
                {
                    batch(parameters, actual, EvaluationSide.Right, order);
                    return 0;
                }, run);
                if (!actual.SequenceEqual(expected)) { throw new InvalidOperationException("Batch spline output differs."); }
            }
        }
    }
}

delegate CurveJet3d CurveScalar(double parameter, EvaluationSide side, int order);
delegate void CurveBatch(ReadOnlySpan<double> parameters, Span<CurveJet3d> destination, EvaluationSide side, int order);
delegate void StationBatch(ReadOnlySpan<double> stations, Span<ArcLengthInversion> destination);
