using System.Diagnostics;
using System.Globalization;
using System.Runtime.InteropServices;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;
#if ALPHA2_API
using QuantumDynamix.Splines.Surfaces;
#endif

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
const string FixtureVersion = "m2-geometry-v1";
const int Samples = 4096;
int runs = args.Length >= 2 ? int.Parse(args[1], CultureInfo.InvariantCulture) : 30;
bool legacy = args.Length >= 1 && args[0] == "legacy";
if (runs < 1) { throw new ArgumentOutOfRangeException(nameof(runs)); }
#if ALPHA3_API
#if M4_API
if (args.Length > 0 && args[0] == "kinematics")
{
    VehicleBenchmark.Run(runs, kinematicsOnly: true);
    return;
}
#endif
if (args.Length > 0 && args[0] == "vehicle")
{
    VehicleBenchmark.Run(runs);
    return;
}
if (args.Length > 0 && args[0] == "contact-train")
{
    ArticulatedContactBenchmark.Run(runs);
    return;
}
if (args.Length > 0 && args[0] == "structure")
{
    StructuralBenchmark.Run(runs);
    return;
}
#endif
#if ALPHA2_API
if (args.Length > 0 && args[0] == "track")
{
    M24Benchmark.Run(runs);
    return;
}
#endif

Console.WriteLine("fixture,operation,length_m,controls,samples,run,ms,allocated_bytes,checksum");
double[] parameters = Enumerable.Range(0, Samples).Select(i => i / (Samples - 1.0)).ToArray();
foreach (int length in new[] { 500, 1000, 2000, 3000, 5000 })
{
    int count = length / 4 + 1;
    var points = Enumerable.Range(0, count).Select(i =>
    {
        double x = i * (double)length / (count - 1);
        return new Vector3d(x, 18 * System.Math.Sin(x / 29) + 5 * System.Math.Cos(x / 8),
            9 * System.Math.Sin(x / 20) + 6 * System.Math.Cos(x / 51));
    }).ToArray();
    double[] weights = Enumerable.Range(0, count).Select(i => 1 + (i % 9) / 16.0).ToArray();
    var curve = SplineCurve3d.Clamped(points, 5, weights);
    double Single()
    {
        double checksum = 0;
        foreach (double parameter in parameters) { checksum += Fingerprint(curve.Evaluate(parameter)); }
        return checksum;
    }
#if ALPHA2_API
    if (!legacy)
    {
        var jets = new CurveJet3d[Samples];
        double Batch()
        {
            curve.EvaluateBatch(parameters, jets);
            double checksum = 0;
            foreach (var jet in jets) { checksum += Fingerprint(jet); }
            return checksum;
        }
        double Insertion()
        {
            var inserted = SplineCurveEditing.InsertKnot(curve, 0.371, 2);
            return inserted.ControlPoints.Count + inserted.Definition.Weights[3];
        }
        if (Single() != Batch()) { throw new InvalidOperationException("The curve batch changed the fingerprint."); }
        var edited = SplineCurveEditing.InsertKnot(curve, 0.371, 2);
        for (int i = 0; i < 129; i++)
        {
            double u = i / 128.0;
            if ((curve.Evaluate(u).Position - edited.Evaluate(u).Position).Length > 1e-10)
            { throw new InvalidOperationException("Knot insertion exceeded the fixture tolerance."); }
        }
        Measure("curve-single", length, count, Samples, Single, -1);
        Measure("curve-batch", length, count, Samples, Batch, -1);
        Measure("insert-two", length, count, 2, Insertion, -1);
        for (int run = 1; run <= runs; run++)
        {
            if (run % 2 == 0) { Measure("curve-single", length, count, Samples, Single, run); }
            Measure("curve-batch", length, count, Samples, Batch, run);
            if (run % 2 != 0) { Measure("curve-single", length, count, Samples, Single, run); }
            Measure("insert-two", length, count, 2, Insertion, run);
        }
        continue;
    }
#endif
    Measure("curve-single", length, count, Samples, Single, -1);
    for (int run = 1; run <= runs; run++) { Measure("curve-single", length, count, Samples, Single, run); }
}

#if ALPHA2_API
if (!legacy)
{
    const int uCount = 32;
    const int vCount = 24;
    var controls = from j in Enumerable.Range(0, vCount)
                   from i in Enumerable.Range(0, uCount)
                   select new Vector3d(i * 2, j * 3, 4 * System.Math.Sin(i * 0.31) * System.Math.Cos(j * 0.57));
    var surface = new SplineSurface3d(SplineSurfaceAxis.Clamped(uCount, 5), SplineSurfaceAxis.Clamped(vCount, 5),
        controls, Enumerable.Range(0, uCount * vCount).Select(i => 1 + (i % 7) / 8.0));
    SurfaceParameter[] patch = Enumerable.Range(0, Samples).Select(i => new SurfaceParameter((i % 64) / 63.0, (i / 64) / 63.0)).ToArray();
    var destination = new SurfaceJet3d[patch.Length];
    double SurfaceBatch()
    {
        surface.EvaluateBatch(patch, destination);
        double checksum = 0;
        foreach (var jet in destination) { checksum += jet.Position.Z + jet.Derivative(1, 1).Z * 1e-5; }
        return checksum;
    }
    double SurfaceSingle()
    {
        double checksum = 0;
        foreach (var coordinate in patch)
        {
            var jet = surface.Evaluate(coordinate.U, coordinate.V);
            checksum += jet.Position.Z + jet.Derivative(1, 1).Z * 1e-5;
        }
        return checksum;
    }
    if (SurfaceSingle() != SurfaceBatch()) { throw new InvalidOperationException("The surface batch changed the fingerprint."); }
    Measure("surface-single", 0, uCount * vCount, Samples, SurfaceSingle, -1);
    Measure("surface-batch", 0, uCount * vCount, Samples, SurfaceBatch, -1);
    for (int run = 1; run <= runs; run++)
    {
        if (run % 2 == 0) { Measure("surface-single", 0, uCount * vCount, Samples, SurfaceSingle, run); }
        Measure("surface-batch", 0, uCount * vCount, Samples, SurfaceBatch, run);
        if (run % 2 != 0) { Measure("surface-single", 0, uCount * vCount, Samples, SurfaceSingle, run); }
    }
}
#endif

using var process = Process.GetCurrentProcess();
Console.Error.WriteLine($"{RuntimeInformation.FrameworkDescription}, {RuntimeInformation.OSDescription}, {RuntimeInformation.ProcessArchitecture}");
Console.Error.WriteLine($"Peak process working set: {process.PeakWorkingSet64} bytes");

static double Fingerprint(CurveJet3d jet) => jet.Position.X + jet.FirstDerivative.Y * 1e-3
    + jet.SecondDerivative.Z * 1e-6 + jet.ThirdDerivative.Z * 1e-9;

static void Measure(string operation, int length, int controls, int samples, Func<double> action, int run)
{
    long before = GC.GetAllocatedBytesForCurrentThread();
    long start = Stopwatch.GetTimestamp();
    double checksum = action();
    double milliseconds = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
    long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
    if (run >= 0)
    {
        Console.WriteLine($"{FixtureVersion},{operation},{length},{controls},{samples},{run},{milliseconds:F6},{bytes},{checksum:R}");
    }
}
