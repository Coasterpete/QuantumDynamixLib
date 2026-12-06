using System.Diagnostics;
using System.Numerics;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Surfaces;
using Zenith.NET;

internal static class SurfaceProbe
{
    internal static void Measure<T>(GraphicsContext context, string shaderText, int count, int repetitions,
        double positionTolerance, double partialTolerance, CancellationToken token) where T : unmanaged, IFloatingPointIeee754<T>
    {
        const int uDegree = 3;
        const int vDegree = 4;
        const int uCount = 33;
        const int vCount = 21;
        using Shader shader = context.CreateShader(ZenithCompiler.CompileFromSource(context.GraphicsApi, shaderText, "EvaluateSurface"));
        using ComputePipeline pipeline = context.CreateComputePipeline(new() { ComputeShader = shader });
        SplineSurfaceAxis uAxis = SplineSurfaceAxis.Clamped(uCount, uDegree);
        SplineSurfaceAxis vAxis = SplineSurfaceAxis.Clamped(vCount, vDegree);
        var controls = new Vector3d[uCount * vCount];
        var weights = new double[controls.Length];
        for (int j = 0; j < vCount; j++)
        {
            for (int i = 0; i < uCount; i++)
            {
                int index = j * uCount + i;
                controls[index] = new Vector3d(0.25 * i, 0.2 * j, 0.35 * Math.Sin(i / 7.0) * Math.Cos(j / 6.0));
                weights[index] = 0.75 + 0.125 * (index % 5);
            }
        }

        var surface = new SplineSurface3d(uAxis, vAxis, controls, weights);
        var parameters = new SurfaceParameter[count];
        for (int i = 0; i < count; i++)
            parameters[i] = new(((2053L * i % count) + 0.375) / count, ((4051L * i % count) + 0.625) / count);
        var reference = new SurfaceJet3d[count];
        surface.EvaluateBatch(parameters, reference);
        double[] input = Pack(uAxis, vAxis, controls, weights, parameters);
        var packed = new T[input.Length];
        var output = new T[9 * count];
        var gpuTimes = new double[repetitions];
        var residentTimes = new double[repetitions];
        uint vShape = (uint)((vCount << 8) | vDegree);
        using var gpu = new GpuBatch<T>(context, pipeline, count, uDegree, uCount, 9, input.Length, vShape);
        double maxPosition = 0;
        double maxU = 0;
        double maxV = 0;
        for (int run = -4; run < repetitions; run++)
        {
            token.ThrowIfCancellationRequested();
            long start = Stopwatch.GetTimestamp();
            for (int i = 0; i < input.Length; i++) packed[i] = T.CreateChecked(input[i]);
            gpu.PackStaging(packed);
            token.ThrowIfCancellationRequested();
            gpu.Run(transfer: true);
            gpu.ReadResults(output);
            (double position, double u, double v) = Verify(reference, output);
            double elapsed = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            maxPosition = Math.Max(maxPosition, position);
            maxU = Math.Max(maxU, u);
            maxV = Math.Max(maxV, v);

            start = Stopwatch.GetTimestamp();
            token.ThrowIfCancellationRequested();
            gpu.Run(transfer: false);
            double resident = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            if (run == -4)
            {
                token.ThrowIfCancellationRequested();
                gpu.CopyResidentOutput();
                gpu.ReadResults(output);
                (position, u, v) = Verify(reference, output);
                maxPosition = Math.Max(maxPosition, position);
                maxU = Math.Max(maxU, u);
                maxV = Math.Max(maxV, v);
            }
            token.ThrowIfCancellationRequested();
            if (run >= 0)
            {
                gpuTimes[run] = elapsed;
                residentTimes[run] = resident;
            }
        }

        Console.WriteLine($"# surface_sites={count},runs={repetitions},max_position_error_m={maxPosition:G17},max_u_error_m_per_parameter={maxU:G17},max_v_error_m_per_parameter={maxV:G17},verified_gpu_ms={Percentiles(gpuTimes)},resident_gpu_ms={Percentiles(residentTimes)}");
        if (!(maxPosition <= positionTolerance && maxU <= partialTolerance && maxV <= partialTolerance))
            throw new ArithmeticException("Surface position or first partial exceeds the probe tolerances.");
    }

    private static double[] Pack(SplineSurfaceAxis u, SplineSurfaceAxis v, Vector3d[] controls, double[] weights,
        SurfaceParameter[] sites)
    {
        int header = u.Knots.Count + v.Knots.Count;
        var packed = new double[header + 4 * controls.Length + 2 * sites.Length];
        for (int i = 0; i < u.Knots.Count; i++) packed[i] = u.Knots[i];
        for (int i = 0; i < v.Knots.Count; i++) packed[u.Knots.Count + i] = v.Knots[i];
        for (int i = 0; i < controls.Length; i++)
        {
            double weight = weights[i];
            int start = header + 4 * i;
            packed[start] = controls[i].X * weight;
            packed[start + 1] = controls[i].Y * weight;
            packed[start + 2] = controls[i].Z * weight;
            packed[start + 3] = weight;
        }
        int parameters = header + 4 * controls.Length;
        for (int i = 0; i < sites.Length; i++)
        {
            packed[parameters + 2 * i] = sites[i].U;
            packed[parameters + 2 * i + 1] = sites[i].V;
        }
        return packed;
    }

    private static (double Position, double U, double V) Verify<T>(SurfaceJet3d[] reference, T[] output)
        where T : unmanaged, IFloatingPointIeee754<T>
    {
        double position = 0;
        double u = 0;
        double v = 0;
        for (int i = 0; i < reference.Length; i++)
        {
            position = Math.Max(position, (Vector(9 * i) - reference[i].Position).Length);
            u = Math.Max(u, (Vector(9 * i + 3) - reference[i].Derivative(1, 0)).Length);
            v = Math.Max(v, (Vector(9 * i + 6) - reference[i].Derivative(0, 1)).Length);
        }
        return (position, u, v);

        Vector3d Vector(int index) => new(double.CreateChecked(output[index]), double.CreateChecked(output[index + 1]),
            double.CreateChecked(output[index + 2]));
    }

    private static string Percentiles(double[] values)
    {
        Array.Sort(values);
        double median = values[(int)Math.Ceiling(0.50 * values.Length) - 1];
        double tail = values[(int)Math.Ceiling(0.95 * values.Length) - 1];
        return $"{median:F6}/{tail:F6}";
    }
}
