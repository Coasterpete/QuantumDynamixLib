using System.Diagnostics;
using System.Reflection;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;

internal static class GpuReference
{
    private delegate void EvaluatePositions(ReadOnlySpan<double> parameters, Span<CurveJet3d> output,
        EvaluationSide side, int order);

    internal static void Run(string destination)
    {
        var controls = Enumerable.Range(0, 256)
            .Select(i => new Vector3d(0.1 * i, 0.8 * System.Math.Sin(i / 8.0), 0.6 * System.Math.Cos(i / 11.0))).ToArray();
        var weights = Enumerable.Range(0, 256).Select(i => 0.75 + 0.125 * (i % 5)).ToArray();
        var curve = SplineCurve3d.Clamped(controls, 5, weights);
        var batch = typeof(SplineCurve3d).GetMethod("EvaluateBatch", BindingFlags.Instance | BindingFlags.NonPublic)!
            .CreateDelegate<EvaluatePositions>(curve);

        Console.WriteLine("samples,run,cpu_ms,alloc_bytes");
        foreach (int count in new[] { 64, 256, 1024, 4096, 16384, 65536, 262144 })
        {
            double[] parameters = Enumerable.Range(0, count)
                .Select(i => ((i * 2053L % count) + 0.375) / count).ToArray();
            var jets = new CurveJet3d[count];
            for (int run = -4; run < 25; run++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                batch(parameters, jets, EvaluationSide.Right, 0);
                double milliseconds = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
                long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                if (run >= 0) { Console.WriteLine($"{count},{run},{milliseconds:F6},{bytes}"); }
            }

            using var output = new BinaryWriter(File.Create(Path.Combine(destination, $"input_{count}.bin")));
            foreach (double knot in curve.Definition.Knots) { output.Write(knot); }
            for (int i = 0; i < controls.Length; i++)
            {
                output.Write(controls[i].X * weights[i]);
                output.Write(controls[i].Y * weights[i]);
                output.Write(controls[i].Z * weights[i]);
                output.Write(weights[i]);
            }
            foreach (double parameter in parameters) { output.Write(parameter); }
            foreach (CurveJet3d jet in jets)
            {
                output.Write(jet.Position.X);
                output.Write(jet.Position.Y);
                output.Write(jet.Position.Z);
            }
        }
    }
}
