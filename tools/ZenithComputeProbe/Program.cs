using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Runtime.Intrinsics;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;
using Zenith.NET;
using Zenith.NET.DirectX12;
using Zenith.NET.Vulkan;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
if (args.Length is < 2 or > 4 || args[0] is not ("dx12" or "vulkan") || args[1] is not ("32" or "64" or "mixed"))
{
    Console.Error.WriteLine("Usage: ZenithComputeProbe dx12|vulkan 32|64|mixed [maxSamples] [repetitions]");
    return 2;
}

int maximum = args.Length >= 3 ? int.Parse(args[2], CultureInfo.InvariantCulture) : 262_144;
int repetitions = args.Length >= 4 ? int.Parse(args[3], CultureInfo.InvariantCulture) : 15;
if (maximum < 64 || maximum > 262_144 || repetitions < 1) throw new ArgumentOutOfRangeException(nameof(args));
var api = args[0] == "dx12" ? GraphicsApi.DirectX12 : GraphicsApi.Vulkan;
bool fp64 = args[1] == "64";
bool mixed = args[1] == "mixed";
using var cancellation = new CancellationTokenSource();
Console.CancelKeyPress += (_, eventArgs) => { eventArgs.Cancel = true; cancellation.Cancel(); };
GraphicsContext? context = null;
int exitCode = 0;
try
{
    var start = Stopwatch.GetTimestamp();
    bool validate = Environment.GetEnvironmentVariable("QUANTUM_ZENITH_VALIDATION") == "1";
    context = api == GraphicsApi.DirectX12
        ? GraphicsContext.CreateDirectX12(useValidationLayer: validate) : GraphicsContext.CreateVulkan(useValidationLayer: validate);
    if (validate)
        context.ValidationMessage += (_, message) => Console.Error.WriteLine($"{message.Severity}: {message.Message}");
    double setup = Elapsed(start);
    start = Stopwatch.GetTimestamp();
    string shaderText = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Spline.slang"))
        .Replace("REAL", fp64 ? "double" : "float", StringComparison.Ordinal)
        .Replace("ACCUM", fp64 || mixed ? "double" : "float", StringComparison.Ordinal);
    var shaderDescription = ZenithCompiler.CompileFromSource(api, shaderText, "EvaluatePositions");
    using Shader shader = context.CreateShader(shaderDescription);
    using ComputePipeline pipeline = context.CreateComputePipeline(new() { ComputeShader = shader });
    double compile = Elapsed(start);
    Console.WriteLine($"# {api},{args[1]},device={context.Capabilities.DeviceName},context_ms={setup:F6},compile_pipeline_ms={compile:F6},cpu_workers={Math.Min(8, Environment.ProcessorCount)},simd256={Vector256.IsHardwareAccelerated}");
    Console.WriteLine("samples,run,scalar_ms,batch_ms,simd_ms,parallel_ms,pack_ms,stage_ms,submit_wait_ms,host_readback_ms,verify_ms,verified_total_ms,resident_ms,upload_gpu_ms,dispatch_gpu_ms,readback_gpu_ms,max_error_m,simd_max_error_m,managed_bytes,working_set_bytes,logical_buffer_bytes");
    foreach (int count in new[] { 64, 256, 1024, 4096, 16384, 65536, 262144 })
    {
        if (count > maximum) continue;
        if (fp64) Measure<double>(context, pipeline, count, repetitions, 2e-11, cancellation.Token);
        else Measure<float>(context, pipeline, count, repetitions, 2e-5, cancellation.Token);
    }
    if (Environment.GetEnvironmentVariable("QUANTUM_ZENITH_EDGE_CASES") == "1")
    {
        if (fp64) ProbeEdgeCases<double>(context, pipeline, 2e-11, cancellation.Token);
        else ProbeEdgeCases<float>(context, pipeline, 2e-5, cancellation.Token);
    }
    if (Environment.GetEnvironmentVariable("QUANTUM_ZENITH_DERIVATIVES") == "1")
    {
        using Shader derivative = context.CreateShader(ZenithCompiler.CompileFromSource(api, shaderText, "EvaluateDerivatives"));
        using ComputePipeline derivativePipeline = context.CreateComputePipeline(new() { ComputeShader = derivative });
        if (fp64) VerifyDerivativeBatch<double>(context, derivativePipeline, maximum, 2e-11, 2e-9, cancellation.Token);
        else VerifyDerivativeBatch<float>(context, derivativePipeline, maximum, 2e-5, 2e-3, cancellation.Token);
    }
    if (args[1] == "32" && Environment.GetEnvironmentVariable("QUANTUM_ZENITH_SPATIAL") == "1")
        BoxPairProbe.Measure(context, shaderText, maximum, repetitions, cancellation.Token);
    if (Environment.GetEnvironmentVariable("QUANTUM_ZENITH_SURFACES") == "1")
    {
        if (fp64) SurfaceProbe.Measure<double>(context, shaderText, maximum, repetitions, 2e-11, 2e-9, cancellation.Token);
        else SurfaceProbe.Measure<float>(context, shaderText, maximum, repetitions, 2e-5, 5e-4, cancellation.Token);
    }
}
catch (OperationCanceledException)
{
    Console.Error.WriteLine("Cancelled between submissions. Completed submissions were synchronized before disposal.");
    exitCode = 3;
}
catch (Exception error)
{
    Console.Error.WriteLine($"{api} {args[1]} probe failed: {error}");
    exitCode = 1;
}
finally
{
    try { context?.Dispose(); }
    catch (Exception error)
    {
        Console.Error.WriteLine($"{api} device cleanup failed: {error}");
        exitCode = 1;
    }
}
return exitCode;

static void Measure<T>(GraphicsContext context, ComputePipeline pipeline, int count, int repetitions, double tolerance,
    CancellationToken cancellationToken) where T : unmanaged, IFloatingPointIeee754<T>
{
    const int degree = 5;
    const int controlsCount = 256;
    var points = Enumerable.Range(0, controlsCount)
        .Select(i => new Vector3d(0.1 * i, 0.8 * Math.Sin(i / 8.0), 0.6 * Math.Cos(i / 11.0))).ToArray();
    var weights = Enumerable.Range(0, controlsCount).Select(i => 0.75 + 0.125 * (i % 5)).ToArray();
    var curve = SplineCurve3d.Clamped(points, degree, weights);
    var parameters = new double[count];
    for (int i = 0; i < count; i++) parameters[i] = ((i * 2053L % count) + 0.375) / count;
    double[] knots = curve.Definition.Knots.ToArray();
    var homogeneous = new Vector256<double>[controlsCount];
    var inputs = new double[knots.Length + 4 * controlsCount + count];
    knots.CopyTo(inputs, 0);
    for (int i = 0; i < controlsCount; i++)
    {
        homogeneous[i] = Vector256.Create(points[i].X * weights[i], points[i].Y * weights[i], points[i].Z * weights[i], weights[i]);
        for (int part = 0; part < 4; part++) inputs[knots.Length + 4 * i + part] = homogeneous[i].GetElement(part);
    }
    parameters.CopyTo(inputs, knots.Length + 4 * controlsCount);
    var reference = new CurveJet3d[count];
    curve.EvaluateBatch(parameters, reference, EvaluationSide.Right, 0);
    var output = new CurveJet3d[count];
    var simd = new Vector3d[count];
    var inputBuffer = new T[inputs.Length];
    var outputBuffer = new T[3 * count];
    using var gpu = new GpuBatch<T>(context, pipeline, count, degree, controlsCount);

    int workers = Math.Min(8, Environment.ProcessorCount);
    var parallel = new ParallelOptions { MaxDegreeOfParallelism = workers, CancellationToken = cancellationToken };
    using Process process = Process.GetCurrentProcess();
    for (int run = -4; run < repetitions; run++)
    {
        cancellationToken.ThrowIfCancellationRequested();
        long mark = Stopwatch.GetTimestamp();
        for (int i = 0; i < count; i++) curve.EvaluateBatch(parameters.AsSpan(i, 1), output.AsSpan(i, 1), EvaluationSide.Right, 0);
        double scalar = Elapsed(mark);
        VerifyCpu(reference, output);

        mark = Stopwatch.GetTimestamp();
        curve.EvaluateBatch(parameters, output, EvaluationSide.Right, 0);
        double batch = Elapsed(mark);
        double simdTime = double.NaN;
        double simdError = double.NaN;
        if (Vector256.IsHardwareAccelerated)
        {
            mark = Stopwatch.GetTimestamp();
            EvaluateSimd(parameters, knots, homogeneous, degree, simd);
            simdTime = Elapsed(mark);
            simdError = VerifySimd(reference, simd);
        }
        mark = Stopwatch.GetTimestamp();
        Parallel.For(0, workers, parallel, worker =>
        {
            int first = count * worker / workers;
            int length = count * (worker + 1) / workers - first;
            curve.EvaluateBatch(parameters.AsSpan(first, length), output.AsSpan(first, length), EvaluationSide.Right, 0);
        });
        double parallelTime = Elapsed(mark);
        VerifyCpu(reference, output);

        long allocationStart = GC.GetAllocatedBytesForCurrentThread();
        long fullStart = Stopwatch.GetTimestamp();
        for (int i = 0; i < inputs.Length; i++) inputBuffer[i] = T.CreateChecked(inputs[i]);
        double pack = Elapsed(fullStart);
        mark = Stopwatch.GetTimestamp();
        gpu.PackStaging(inputBuffer);
        double stage = Elapsed(mark);
        mark = Stopwatch.GetTimestamp();
        cancellationToken.ThrowIfCancellationRequested();
        gpu.Run(transfer: true);
        double wait = Elapsed(mark);
        mark = Stopwatch.GetTimestamp();
        gpu.ReadResults(outputBuffer);
        double readback = Elapsed(mark);
        mark = Stopwatch.GetTimestamp();
        double error = VerifyGpu<T>(reference, outputBuffer, tolerance);
        double verify = Elapsed(mark);
        double full = Elapsed(fullStart);
        long allocation = GC.GetAllocatedBytesForCurrentThread() - allocationStart;
        (double gpuUpload, double gpuDispatch, double gpuReadback) = gpu.DeviceTimes();
        mark = Stopwatch.GetTimestamp();
        cancellationToken.ThrowIfCancellationRequested();
        gpu.Run(transfer: false);
        double resident = Elapsed(mark);
        if (run == -4)
        {
            cancellationToken.ThrowIfCancellationRequested();
            gpu.CopyResidentOutput();
            gpu.ReadResults(outputBuffer);
            VerifyGpu<T>(reference, outputBuffer, tolerance);
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (run >= 0)
        {
            process.Refresh();
            Console.WriteLine($"{count},{run},{scalar:F6},{batch:F6},{simdTime:F6},{parallelTime:F6},{pack:F6},{stage:F6},{wait:F6},{readback:F6},{verify:F6},{full:F6},{resident:F6},{gpuUpload:F6},{gpuDispatch:F6},{gpuReadback:F6},{error:G17},{simdError:G17},{allocation},{process.WorkingSet64},{gpu.LogicalBytes}");
        }
        else if (run == -4) Console.WriteLine($"# cold_samples={count},verified_total_ms={full:F6},resident_ms={resident:F6}");
    }
}

static void EvaluateSimd(double[] parameters, double[] knots, Vector256<double>[] homogeneous, int degree, Vector3d[] output)
{
    Span<Vector256<double>> local = stackalloc Vector256<double>[6];
    for (int index = 0; index < parameters.Length; index++)
    {
        double parameter = parameters[index];
        int low = degree;
        int high = homogeneous.Length;
        while (high - low > 1)
        {
            int middle = low + (high - low) / 2;
            if (parameter >= knots[middle]) low = middle;
            else high = middle;
        }
        homogeneous.AsSpan(low - degree, degree + 1).CopyTo(local);
        for (int level = 1; level <= degree; level++)
        {
            for (int i = degree; i >= level; i--)
            {
                int knot = low - degree + i;
                double width = knots[knot + degree + 1 - level] - knots[knot];
                double fraction = width == 0 ? 0 : (parameter - knots[knot]) / width;
                local[i] = local[i - 1] * (1 - fraction) + local[i] * fraction;
            }
        }
        Vector256<double> result = local[degree];
        double weight = result.GetElement(3);
        output[index] = new(result.GetElement(0) / weight, result.GetElement(1) / weight, result.GetElement(2) / weight);
    }
}

static void VerifyCpu(CurveJet3d[] reference, CurveJet3d[] candidate)
{
    for (int i = 0; i < reference.Length; i++)
        if (reference[i].Position != candidate[i].Position) throw new ArithmeticException($"CPU reference mismatch at {i}.");
}

static double VerifySimd(CurveJet3d[] reference, Vector3d[] candidate)
{
    double maximum = 0;
    for (int i = 0; i < reference.Length; i++)
    {
        double error = (reference[i].Position - candidate[i]).Length;
        maximum = Math.Max(maximum, error);
        if (!double.IsFinite(error) || error > 2e-11) throw new ArithmeticException($"SIMD mismatch at {i}: {error:G17} m.");
    }
    return maximum;
}

static double VerifyGpu<T>(CurveJet3d[] reference, T[] candidate, double tolerance) where T : unmanaged, IFloatingPointIeee754<T>
{
    double maximum = 0;
    for (int i = 0; i < reference.Length; i++)
    {
        var point = new Vector3d(double.CreateChecked(candidate[3 * i]), double.CreateChecked(candidate[3 * i + 1]),
            double.CreateChecked(candidate[3 * i + 2]));
        double error = (reference[i].Position - point).Length;
        maximum = Math.Max(maximum, error);
        if (!double.IsFinite(error) || error > tolerance) throw new ArithmeticException($"GPU mismatch at {i}: {error:G17} m, expected {reference[i].Position}, obtained {point}.");
    }
    return maximum;
}

static void ProbeEdgeCases<T>(GraphicsContext context, ComputePipeline pipeline, double tolerance, CancellationToken cancellationToken)
    where T : unmanaged, IFloatingPointIeee754<T>
{
    var points = Enumerable.Range(0, 8).Select(i => new Vector3d(0.2 * i, 0.5 * Math.Sin(i), 0.25 * Math.Cos(i))).ToArray();
    double[] knots = [0, 0, 0, 0, 0.25, 0.5, 0.5, 0.75, 1, 1, 1, 1];
    double[] elevatedWeights = [1e-5, 10, 1e3, 0.01, 3, 1e5, 0.125, 7];
    SplineCurve3d repeated = new(new SplineDefinition(3, knots, elevatedWeights), points);
    SplineCurve3d periodic = SplineCurve3d.Periodic(points, 3);
    SplineCurve3d constant = SplineCurve3d.Clamped(Enumerable.Repeat(new Vector3d(2, -3, 0.5), points.Length), 3);
    SplineCurve3d large = SplineCurve3d.Clamped(points.Select((p, i) => p + new Vector3d(1e16 + 2 * i, 0, 0)), 3);
    Check("repeated-knot-and-weights", repeated, [0, Math.BitDecrement(0.5), 0.5, Math.BitIncrement(0.5), 1], true);
    Check("periodic-seam", periodic, [periodic.Minimum, Math.BitIncrement(periodic.Minimum),
        Math.BitDecrement(periodic.Maximum), periodic.Maximum], true);
    Check("constant-degenerate-position", constant, [0, 0.1, 0.5, 1], true);
    Check("large-world-origin", large, [0, 0.1, 0.5, 0.9, 1], false);
    return;

    void Check(string name, SplineCurve3d curve, double[] sites, bool requireTolerance)
    {
        cancellationToken.ThrowIfCancellationRequested();
        int controls = curve.ControlPoints.Count;
        int degree = curve.Definition.Degree;
        int knotCount = curve.Definition.Knots.Count;
        var input = new T[knotCount + 4 * controls + sites.Length];
        for (int i = 0; i < knotCount; i++) input[i] = T.CreateChecked(curve.Definition.Knots[i]);
        for (int i = 0; i < controls; i++)
        {
            double weight = curve.Definition.Weights[i];
            Vector3d point = curve.ControlPoints[i];
            int start = knotCount + 4 * i;
            input[start] = T.CreateChecked(point.X * weight);
            input[start + 1] = T.CreateChecked(point.Y * weight);
            input[start + 2] = T.CreateChecked(point.Z * weight);
            input[start + 3] = T.CreateChecked(weight);
        }
        for (int i = 0; i < sites.Length; i++) input[knotCount + 4 * controls + i] = T.CreateChecked(sites[i]);
        using var gpu = new GpuBatch<T>(context, pipeline, sites.Length, degree, controls);
        var reference = new CurveJet3d[sites.Length];
        curve.EvaluateBatch(sites, reference, EvaluationSide.Automatic, 0);
        var output = new T[3 * sites.Length];
        gpu.PackStaging(input);
        cancellationToken.ThrowIfCancellationRequested();
        gpu.Run(transfer: true);
        cancellationToken.ThrowIfCancellationRequested();
        gpu.ReadResults(output);
        double error = VerifyGpu<T>(reference, output, double.PositiveInfinity);
        bool resolved = error <= tolerance;
        Console.WriteLine($"# edge={name},sites={sites.Length},max_error_m={error:G17},result={(resolved ? "within-tolerance" : "cpu-reference-required")}");
        if (requireTolerance && !resolved) throw new ArithmeticException($"{name} exceeds the probe tolerance {tolerance:G17} m.");
    }
}

static void VerifyDerivativeBatch<T>(GraphicsContext context, ComputePipeline pipeline, int count, double positionTolerance,
    double derivativeTolerance, CancellationToken cancellationToken) where T : unmanaged, IFloatingPointIeee754<T>
{
    const int degree = 5;
    const int controls = 256;
    var positions = Enumerable.Range(0, controls).Select(i => new Vector3d(0.1 * i, 0.8 * Math.Sin(i / 8.0), 0.6 * Math.Cos(i / 11.0))).ToArray();
    var weights = Enumerable.Range(0, controls).Select(i => 0.75 + 0.125 * (i % 5)).ToArray();
    var curve = SplineCurve3d.Clamped(positions, degree, weights);
    double[] knots = curve.Definition.Knots.ToArray();
    var parameters = new double[count];
    var input = new T[knots.Length + 4 * controls + count];
    for (int i = 0; i < knots.Length; i++) input[i] = T.CreateChecked(knots[i]);
    for (int i = 0; i < controls; i++)
    {
        int start = knots.Length + 4 * i;
        input[start] = T.CreateChecked(positions[i].X * weights[i]);
        input[start + 1] = T.CreateChecked(positions[i].Y * weights[i]);
        input[start + 2] = T.CreateChecked(positions[i].Z * weights[i]);
        input[start + 3] = T.CreateChecked(weights[i]);
    }
    for (int i = 0; i < count; i++)
    {
        parameters[i] = ((i * 2053L % count) + 0.375) / count;
        input[knots.Length + 4 * controls + i] = T.CreateChecked(parameters[i]);
    }
    var reference = new CurveJet3d[count];
    curve.EvaluateBatch(parameters, reference, EvaluationSide.Right, 1);
    var output = new T[6 * count];
    using var gpu = new GpuBatch<T>(context, pipeline, count, degree, controls, 6);
    cancellationToken.ThrowIfCancellationRequested();
    gpu.PackStaging(input);
    cancellationToken.ThrowIfCancellationRequested();
    gpu.Run(transfer: true);
    cancellationToken.ThrowIfCancellationRequested();
    gpu.ReadResults(output);
    double maxPosition = 0;
    double maxDerivative = 0;
    for (int i = 0; i < count; i++)
    {
        Vector3d position = Components(6 * i);
        Vector3d derivative = Components(6 * i + 3);
        maxPosition = Math.Max(maxPosition, (position - reference[i].Position).Length);
        maxDerivative = Math.Max(maxDerivative, (derivative - reference[i].FirstDerivative).Length);
    }

    Console.WriteLine($"# derivative_sites={count},max_position_error_m={maxPosition:G17},max_derivative_error_m_per_parameter={maxDerivative:G17}");
    if (!(maxPosition <= positionTolerance && maxDerivative <= derivativeTolerance))
        throw new ArithmeticException("Curve derivative qualification exceeds position or derivative tolerance.");
    return;

    Vector3d Components(int first) => new(double.CreateChecked(output[first]), double.CreateChecked(output[first + 1]),
        double.CreateChecked(output[first + 2]));
}

static double Elapsed(long start) => Stopwatch.GetElapsedTime(start).TotalMilliseconds;
