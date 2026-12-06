#if ALPHA3_API
using System.Diagnostics;
using System.Runtime.InteropServices;
using QuantumDynamix.Math;
using QuantumDynamix.Supports;

internal static class StructuralBenchmark
{
    internal static void Run(int runs)
    {
        const int cells = 500;
        const double stiffness = 200e9 * 0.01;
        using Process process = Process.GetCurrentProcess();
        Console.Error.WriteLine($"{RuntimeInformation.OSDescription}; {RuntimeInformation.ProcessArchitecture}; "
            + $"{RuntimeInformation.FrameworkDescription}; {Environment.ProcessorCount} logical processors available");
        Console.WriteLine("fixture,free_dof,nodes,members,phase,run,ms,verification_ms,allocated_bytes,peak_working_set_bytes,iterations,backward_error,maximum_displacement_error_m,maximum_reaction_error_n");

        var nodes = new List<StructuralNode>(4 * cells);
        var members = new List<StructuralMember>(3 * cells);
        var loads = new List<StructuralNodeLoad>(2 * cells);
        for (int cell = 0; cell < cells; cell++)
        {
            string a = $"{cell}-a", b = $"{cell}-b", c = $"{cell}-c", d = $"{cell}-d";
            nodes.Add(new(a, new(0, cell, 0), StructuralDofs.All));
            nodes.Add(new(b, new(1, cell, 0), StructuralDofs.Y | StructuralDofs.Z));
            nodes.Add(new(c, new(2, cell, 0), StructuralDofs.Y | StructuralDofs.Z));
            nodes.Add(new(d, new(3, cell, 0), StructuralDofs.All));
            members.Add(Bar(a, b));
            members.Add(Bar(b, c));
            members.Add(Bar(c, d));
            loads.Add(new(b, new(100 + cell % 17, 0, 0), default));
            loads.Add(new(c, new(-30 + cell % 7, 0, 0), default));
        }
        var model = new StructuralModel(nodes, members);
        StructuralLoadTerm[] terms = [new(new("distributed benchmark loads", loads))];
        var elapsed = new double[runs];
        for (int run = 0; run <= runs; run++)
        {
            long allocationStart = GC.GetAllocatedBytesForCurrentThread();
            long timeStart = Stopwatch.GetTimestamp();
            StructuralAnalysisResult result = StructuralAnalysis.Solve(model, terms);
            double solveMs = Stopwatch.GetElapsedTime(timeStart).TotalMilliseconds;
            long allocated = GC.GetAllocatedBytesForCurrentThread() - allocationStart;
            if (result.Status != StructuralAnalysisStatus.Solved || result.FreeDegrees != 2 * cells
                || result.LinearSolve?.BackwardError is not double backward || backward > 1e-12)
            { throw new InvalidOperationException($"Structural fixture did not qualify: {result.Status}."); }

            long verifyStart = Stopwatch.GetTimestamp();
            double worstDisplacement = 0, worstReaction = 0;
            for (int cell = 0; cell < cells; cell++)
            {
                double fb = loads[2 * cell].ForceNewtons.X;
                double fc = loads[2 * cell + 1].ForceNewtons.X;
                double ub = (2 * fb + fc) / (3 * stiffness);
                double uc = (fb + 2 * fc) / (3 * stiffness);
                Check(ub, result.Nodes[4 * cell + 1].TranslationMetres.X, ref worstDisplacement);
                Check(uc, result.Nodes[4 * cell + 2].TranslationMetres.X, ref worstDisplacement);
                Check(-ub * stiffness, result.Nodes[4 * cell].ReactionForceNewtons.X, ref worstReaction);
                Check(-uc * stiffness, result.Nodes[4 * cell + 3].ReactionForceNewtons.X, ref worstReaction);
            }
            if (result.ForceResidualNewtons!.Value.Length > 1e-6 || result.MomentResidualNewtonMetres!.Value.Length > 1e-4)
            { throw new InvalidOperationException("Net structural equilibrium exceeds the benchmark zero limits."); }
            double verification = Stopwatch.GetElapsedTime(verifyStart).TotalMilliseconds;
            if (run > 0) { elapsed[run - 1] = solveMs; }
            process.Refresh();
            string phase = run == 0 ? "cold" : "warm";
            Console.WriteLine($"alpha3-structural-paired-bars-v1,{result.FreeDegrees},{nodes.Count},{members.Count},{phase},"
                + $"{run},{solveMs:R},{verification:R},{allocated},{process.PeakWorkingSet64},{result.LinearSolve.Iterations},"
                + $"{backward:R},{worstDisplacement:R},{worstReaction:R}");
        }
        Array.Sort(elapsed);
        Console.Error.WriteLine($"{runs} warm runs, median {Median(elapsed):F3} ms, p95 {elapsed[(int)System.Math.Ceiling(0.95 * runs) - 1]:F3} ms");
    }

    private static StructuralMember Bar(string a, string b) => new($"{a}:{b}", a, b,
        StructuralMemberKind.AxialTruss, new(200e9, 80e9), new(0.01));

    private static double Median(double[] sorted) => sorted.Length % 2 == 1 ? sorted[sorted.Length / 2]
        : (sorted[sorted.Length / 2 - 1] + sorted[sorted.Length / 2]) / 2;

    private static void Check(double expected, double actual, ref double worst)
    {
        double error = System.Math.Abs(expected - actual);
        if (error > 1e-8 * System.Math.Abs(expected))
        { throw new InvalidOperationException($"Structural fixture error {error:R} exceeds the accepted relative bound."); }
        worst = System.Math.Max(worst, error);
    }
}
#endif
