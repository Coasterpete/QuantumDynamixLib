using System.Diagnostics;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using Zenith.NET;

internal static class BoxPairProbe
{
    internal static void Measure(GraphicsContext context, string shaderText, int count, int repetitions, CancellationToken token)
    {
        using Shader shader = context.CreateShader(ZenithCompiler.CompileFromSource(context.GraphicsApi, shaderText, "EvaluateBoxPairs"));
        using ComputePipeline pipeline = context.CreateComputePipeline(new() { ComputeShader = shader });
        var first = new AxisAlignedBox3d[count];
        var second = new AxisAlignedBox3d[count];
        for (int i = 0; i < count; i++)
        {
            double x = i % 113 == 0 ? 1e16 : 512 * Math.Cos(i);
            double width = i % 113 == 0 ? 4 : 1.25;
            var minimum = new Vector3d(x, Math.Sin(i), 0.125 * (i % 100));
            var maximum = minimum + new Vector3d(width, 0.75, 0.5);
            double secondX = (i % 4) switch
            {
                0 => x + width / 2,
                1 => maximum.X,
                2 => Math.BitIncrement(maximum.X),
                _ => maximum.X + 8
            };
            var secondMinimum = new Vector3d(secondX, minimum.Y + 0.1, minimum.Z + 0.1);
            first[i] = new(minimum, maximum);
            second[i] = new(secondMinimum, secondMinimum + new Vector3d(width, 0.5, 0.25));
        }

        var packed = new float[checked(12 * count)];
        var output = new float[count];
        var reference = new bool[count];
        var cpuMs = new double[repetitions];
        var gpuMs = new double[repetitions];
        var residentMs = new double[repetitions];
        using var gpu = new GpuBatch<float>(context, pipeline, count, 0, 0, 1, packed.Length);
        int possible = 0;
        int extra = 0;
        for (int run = -4; run < repetitions; run++)
        {
            token.ThrowIfCancellationRequested();
            long cpuStart = Stopwatch.GetTimestamp();
            for (int i = 0; i < count; i++) reference[i] = first[i].Overlaps(second[i]);
            double cpu = Stopwatch.GetElapsedTime(cpuStart).TotalMilliseconds;

            long fullStart = Stopwatch.GetTimestamp();
            for (int i = 0; i < count; i++)
            {
                Pack(first[i], packed, 12 * i);
                Pack(second[i], packed, 12 * i + 6);
            }
            gpu.PackStaging(packed);
            token.ThrowIfCancellationRequested();
            gpu.Run(transfer: true);
            gpu.ReadResults(output);
            (possible, extra) = Verify(reference, output);
            double full = Stopwatch.GetElapsedTime(fullStart).TotalMilliseconds;
            long residentStart = Stopwatch.GetTimestamp();
            token.ThrowIfCancellationRequested();
            gpu.Run(transfer: false);
            double resident = Stopwatch.GetElapsedTime(residentStart).TotalMilliseconds;
            if (run == -4)
            {
                token.ThrowIfCancellationRequested();
                gpu.CopyResidentOutput();
                gpu.ReadResults(output);
                Verify(reference, output);
            }
            token.ThrowIfCancellationRequested();
            if (run >= 0)
            {
                cpuMs[run] = cpu;
                gpuMs[run] = full;
                residentMs[run] = resident;
            }
        }
        Console.WriteLine($"# spatial_pairs={count},runs={repetitions},candidates={possible},extra={extra},missed=0,fp64_cpu_ms={Percentiles(cpuMs)},verified_gpu_ms={Percentiles(gpuMs)},resident_gpu_ms={Percentiles(residentMs)}");
    }

    private static (int Possible, int Extra) Verify(bool[] reference, float[] output)
    {
        int possible = 0;
        int extra = 0;
        for (int i = 0; i < output.Length; i++)
        {
            if (output[i] == 1)
            {
                possible++;
                if (!reference[i]) extra++;
            }
            else if (output[i] != 0 || reference[i])
            {
                throw new ArithmeticException($"Broad-phase pair {i} is invalid or was missed.");
            }
        }
        return (possible, extra);
    }

    private static void Pack(AxisAlignedBox3d box, float[] packed, int start)
    {
        packed[start] = RoundOut(box.Minimum.X, lower: true);
        packed[start + 1] = RoundOut(box.Minimum.Y, lower: true);
        packed[start + 2] = RoundOut(box.Minimum.Z, lower: true);
        packed[start + 3] = RoundOut(box.Maximum.X, lower: false);
        packed[start + 4] = RoundOut(box.Maximum.Y, lower: false);
        packed[start + 5] = RoundOut(box.Maximum.Z, lower: false);
    }

    private static float RoundOut(double value, bool lower)
    {
        float rounded = (float)value;
        if (!float.IsFinite(rounded)) throw new ArithmeticException("Input exceeds finite FP32 bounds.");
        return lower && (double)rounded > value ? MathF.BitDecrement(rounded) :
            !lower && (double)rounded < value ? MathF.BitIncrement(rounded) : rounded;
    }

    private static string Percentiles(double[] values)
    {
        Array.Sort(values);
        double median = values[(int)Math.Ceiling(0.50 * values.Length) - 1];
        double tail = values[(int)Math.Ceiling(0.95 * values.Length) - 1];
        return $"{median:F6}/{tail:F6}";
    }
}
