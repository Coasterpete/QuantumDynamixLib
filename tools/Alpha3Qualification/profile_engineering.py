"""Generate an instrumented SDK build in artifacts. The installed SDK stays uninstrumented."""

import argparse
import os
from pathlib import Path
import re
import subprocess
from xml.sax.saxutils import quoteattr

CONTACT = [
    ("Physics/ContactMultibodyIntegrator", "Complete contact step", r"private static ContactStepResult StepCore\([^{]+\{"),
    ("Physics/ContactMultibodyIntegrator", "Travel checks and samples", r"for \(int sample = 1; sample <= settings\.TravelSamples; sample\+\+\).*?(?=\n        MultibodyState accepted)"),
    ("Physics/ContactMultibodyIntegrator", "Position projection", r"private static MultibodyState ProjectPositions\([^{]+\{"),
    ("Physics/ContactMultibodyIntegrator", "State advance and copying", r"private static MultibodyState Advance\([^{]+\{"),
    ("Physics/ConstraintAssembly", "Bilateral assembly and rank", r"internal ConstraintAssembly\([^{]+\{"),
    ("Physics/ContactConstraintSolve", "Normal and bilateral active-set solve", r"internal ContactConstraintSolve\([^{]+\{"),
    ("Physics/ContactConstraintSolve", "Effective mass assembly", r"internal static \(double\[,] Response, double\[,] Matrix\) EffectiveMass\([^{]+\{"),
    ("Physics/ContactConstraintSolve", "Contact momentum validation", r"for \(int body = 0; body < system\.Bodies\.Count; body\+\+\)\s*\{\s*Vector3d linear = \(ConstraintAssembly\.Get.*?(?=\n        if \(momentumError)"),
    ("Physics/ConstrainedLinearAlgebra", "Scaled Cholesky factorization", r"internal ConstraintCholesky\([^{]+\{"),
    ("Physics/ConstrainedLinearAlgebra", "Factored solve and scaled residual", r"(?:internal void Solve\(ReadOnlySpan<double> rhs, Span<double> scaledSolution,[^{]+\{|internal double\[\] Solve\(double\[\] rhs, out double error\)\s*\{(?!\s*double\[\] solution = new))"),
    ("Physics/CoulombContactIteration", "Coupled friction iteration", r"internal static \(ContactConstraintSolve Normal, Vector3d\[\] Tangents\) Solve\([^{]+\{"),
    ("Physics/WheelRailContactGeometry", "Contact geometry query", r"public static WheelRailGeometryResult Query\([^{]+\{"),
    ("Track/RailGeometry", "Rail surface and spline evaluation", r"public RailSurfaceSample EvaluateSurface\([^{]+\{"),
    ("Track/RailGeometry", "Rail station frame and spline", r"public RailSample Evaluate\([^{]+\{"),
    ("Track/RailGeometry", "Rail section profile and surface mapping", r"(?:private|internal) static RailSurfaceSample Surface\([^{]+\{"),
]
PREVIEW = [
    ("FVD/HeartlineReconstructionIntegrator", "Frame and displacement integration", r"internal void Advance\([^{]+\{"),
    ("FVD/HeartlineRotationPiece", "Displacement quadrature", r"internal \(Vector3d Displacement, double Error\) Displacement\([^{]+\{"),
    ("FVD/HeartlineReconstructionInputs", "Target frame rate and profile evaluation", r"internal ReconstructionTarget Target\(double station, EvaluationSide side, ReconstructionWork work,\s*ref[^{]+\{"),
    ("FVD/HeartlineMotionMap", "Station and motion mapping", r"internal MappedMotion AtStation\([^{]+\{"),
    ("FVD/HeartlineSplineConversion", "Spline fitting", r"internal HeartlineFitResult Fit\(\)\s*\{"),
    ("FVD/HeartlineFitVerification", "Independent fitted-track verification", r"internal bool Verify\(ref int samples\)\s*\{"),
]
PUBLIC_PREVIEW = PREVIEW + [
    ("FVD/HeartlinePreviewSession", "Window submission and publication", r"internal HeartlinePreviewResult Submit\([^{]+\{"),
    ("FVD/ReconstructedHeartline", "Single consumer sample", r"public ReconstructedHeartlineSample Evaluate\([^{]+\{"),
    ("Track/LongitudinalTrajectory", "Longitudinal trajectory sampling", r"internal LongitudinalMotionSample Sample\([^{]+\{"),
    ("Track/TrajectoryWork", "Trajectory quadrature", r"internal QuadratureResult Integrate\([^{]+\{"),
]
KINEMATICS = [
    ("Vehicles/ArticulatedPathPlacement", "Chord placement", r"private static ArticulatedPlacementResult Place\([^{]+\{"),
    ("Vehicles/KinematicHingePlacement", "Hinge fitting", r"public static KinematicHingeResult Fit\([^{]+\{"),
    ("Vehicles/KinematicWheelPath", "Wheel sample", r"public KinematicWheelSample\? Sample\([^{]+\{"),
    ("Geometry/ArcLengthMap", "Arc-length inversion", r"private ArcLengthInversion Invert\([^{]+\{"),
    ("Geometry/ArcLengthMap", "Arc-length quadrature", r"private QuadratureResult IntegrateSpan\([^{]+\{"),
    ("Track/TrackDistanceMap", "Derived rail distance quadrature", r"private QuadratureResult Integrate\([^{]+\{"),
    ("Geometry/RotationMinimizingFrames", "Transported frame lookup", r"public CurveFrame Evaluate\([^{]+\{"),
]
ENTRANCE = [
    ("Physics/ExactCoulombComparisonRefinement", "Comparison refinement", r"private \(Rational Linear, Rational Angular, Rational Impulse, int Bases\)\? RefineComparison\([^{]+\{"),
    ("Physics/ExactCoulombComparisonRefinement", "Comparison box radius", r"private double ComparisonBoxRadius\([^{]+\{"),
    ("Physics/ExactCoulombComparisonRefinement", "Exact basis inversion", r"private static Rational\[\]\[\]\? InvertComparisonBasis\([^{]+\{"),
    ("Physics/ExactCoulombComparisonRefinement", "Impulse enclosures", r"private Rational RefineComparisonImpulse\([^{]+\{"),
]
OPERATIONS = [
    ("Operations/EngineeringSimulationClock", "Engineering simulation advance", r"private EngineeringAdvanceResult Advance\([^{]+\{"),
    ("Operations/RideOperations", "Phased ride operations", r"internal PhasedState Advance\([^{]+\{"),
    ("Telemetry/EngineeringRecords", "Accepted record construction", r"public AcceptedStepRecord\([^{]+?contactResultants\)\s*\{"),
    ("IO/EngineeringRecordJson", "Step record deserialization", r"public static AcceptedStepRecord ReadStep\([^{]+\{"),
]
PROBE = r"""
using System;
using System.Diagnostics;
using System.Threading;
internal static class EngineeringProfile
{
    private static readonly string[] Names = ["outside", LABELS];
    private static readonly long[] Time = new long[Names.Length], Exclusive = new long[Names.Length];
    private static readonly long[] Bytes = new long[Names.Length], ExclusiveBytes = new long[Names.Length];
    private static readonly long[] Calls = new long[Names.Length];
    [ThreadStatic] private static int parent;
    static EngineeringProfile() => AppDomain.CurrentDomain.ProcessExit += (_, _) =>
    {
        string? path = Environment.GetEnvironmentVariable("QUANTUM_ENGINEERING_PROFILE");
        using var file = path is null ? null : System.IO.File.CreateText(path);
        var output = file ?? Console.Error;
        output.WriteLine("phase,calls,inclusive_ms,exclusive_ms,inclusive_bytes,exclusive_bytes");
        for (int i = 1; i < Names.Length; i++)
            output.WriteLine(FormattableString.Invariant(
                $"{Names[i]},{Calls[i]},{1000.0 * Time[i] / Stopwatch.Frequency:F3},{1000.0 * Exclusive[i] / Stopwatch.Frequency:F3},{Bytes[i]},{ExclusiveBytes[i]}"));
        output.WriteLine(FormattableString.Invariant(
            $"GC collections {GC.CollectionCount(0)}/{GC.CollectionCount(1)}/{GC.CollectionCount(2)}. GC pauses {GC.GetTotalPauseDuration().TotalMilliseconds:F3} ms."));
    };
    internal static Scope Measure(int phase) => new(phase);
    internal readonly struct Scope : IDisposable
    {
        private readonly int phase, previous;
        private readonly long start, before;
        internal Scope(int phase)
        {
            this.phase = phase;
            previous = parent;
            parent = phase;
            before = GC.GetAllocatedBytesForCurrentThread();
            start = Stopwatch.GetTimestamp();
        }
        public void Dispose()
        {
            long ticks = Stopwatch.GetTimestamp() - start;
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            parent = previous;
            Interlocked.Increment(ref Calls[phase]);
            Interlocked.Add(ref Time[phase], ticks);
            Interlocked.Add(ref Exclusive[phase], ticks);
            Interlocked.Add(ref Exclusive[previous], -ticks);
            Interlocked.Add(ref Bytes[phase], allocated);
            Interlocked.Add(ref ExclusiveBytes[phase], allocated);
            Interlocked.Add(ref ExclusiveBytes[previous], -allocated);
        }
    }
}
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("workload", choices=["contact", "preview", "fit", "public-preview", "kinematics", "entrance", "operations"])
    parser.add_argument("label")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.label):
        parser.error("Supply a plain artifact label")
    repo = Path(__file__).resolve().parents[2]
    out = repo / "artifacts" / "alpha3-performance" / f"profile-{args.label}"
    out.mkdir(parents=True, exist_ok=True)
    contact = args.workload == "contact"
    public_preview = args.workload == "public-preview"
    hooks = {"contact": CONTACT, "public-preview": PUBLIC_PREVIEW, "kinematics": KINEMATICS,
             "entrance": ENTRANCE, "operations": OPERATIONS}.get(args.workload, PREVIEW)
    if args.workload == "entrance":
        source = "Physics/ExactCoulombCertificate"
        if "private static Rational MultiplyReduced(" in (repo / f"QuantumDynamix.{source}.cs").read_text(encoding="utf-8-sig"):
            hooks = hooks + [(source, "Cross-cancelled products", r"private static Rational MultiplyReduced\([^{]+\{"),
                             (source, "Exact sums", r"public static Rational operator \+\(Rational a, Rational b\)\s*\{")]
        else:
            hooks = hooks + [(source, "Rational normalization", r"private Rational\(BigInteger n, BigInteger d\)\s*\{")]
    files = {}
    for index, (key, name, pattern) in enumerate(hooks, 1):
        source = f"QuantumDynamix.{key}.cs"
        contents = files.get(source, (repo / source).read_text(encoding="utf-8-sig"))
        if not contact or name not in ("Travel checks and samples", "Contact momentum validation"):
            replacement = lambda hit: hit[0] + f"\n        using var profile{index} = EngineeringProfile.Measure({index});"
        else:
            replacement = lambda hit: f"{{ using var profile{index} = EngineeringProfile.Measure({index});\n{hit[0]}\n}}"
        files[source], changed = re.subn(pattern, replacement, contents, flags=re.S)
        if changed != 1:
            raise ValueError(f"{source}: expected one profiler hook for {name}, found {changed}")
    labels = [name for _, name, _ in hooks]
    if args.workload == "preview":
        experiment = (repo / "tools/M1Benchmark/PreviewExperiment.cs.txt").read_text(encoding="utf-8-sig")
        experiment = experiment.replace('string label = varied ?', 'if (!varied) { continue; } string label = varied ?')
        experiment = experiment.replace('            var rapid = Prepare(fixture);', '            if (varied) { continue; } var rapid = Prepare(fixture);')
        experiment = experiment.replace('last = Measure(label, operation, i,',
            'using var editProfile = EngineeringProfile.Measure(7); last = Measure(label, operation, i,')
        files["PreviewExperiment.cs.txt"] = experiment
        files["Probe.cs.txt"] = (repo / "tools/M1Benchmark/Probe.cs.txt").read_text(encoding="utf-8-sig")
        labels.append("Prepared varied edit")
    elif args.workload == "fit":
        files["Probe.cs.txt"] = (repo / "tools/M1Benchmark/Probe.cs.txt").read_text(encoding="utf-8-sig")
    files["EngineeringProfile.cs.txt"] = PROBE.replace("LABELS", ", ".join(f'"{name}"' for name in labels))
    items = []
    for source, contents in files.items():
        target = out / Path(source.removesuffix(".txt")).name
        target.write_text(contents, encoding="utf-8")
        if not source.endswith(".txt"):
            items.append(f"<Compile Remove={quoteattr(source)}/>")
        items.append(f"<Compile Include={quoteattr(str(target))}/>")
    targets = out / "Instrument.targets"
    targets.write_text("""<Project><ItemGroup Condition="'$(MSBuildProjectName)' == 'QuantumDynamixLib'">"""
        + "\n".join(items) + "</ItemGroup></Project>", encoding="utf-8")
    if args.workload in ("entrance", "operations"):
        test = ("FullyQualifiedName~ProductionCoulombCertificateDoesNotPublishUnprovedEntranceReactions"
                if args.workload == "entrance" else "FullyQualifiedName~BetaOperatingTimelineTests|FullyQualifiedName~EngineeringRecordTests")
        runtime = os.environ | {"QUANTUM_ENGINEERING_PROFILE": str(out / "phases.csv")}
        subprocess.run(["dotnet", "test", "QuantumDynamix.Tests/QuantumDynamix.Tests.csproj", "-c", "Release",
            "--artifacts-path", str(out / "sdk"), f"-p:CustomAfterMicrosoftCommonTargets={targets}",
            "--filter", test,
            "--results-directory", str(out), f"--logger=trx;LogFileName={args.workload}.trx"], cwd=repo, env=runtime, check=True)
        print((out / "phases.csv").read_text())
        return
    runner = "M2GeometryBenchmark" if contact or args.workload == "kinematics" else "BetaQualification" if public_preview else "M1Benchmark"
    sdk = out / "sdk/bin/QuantumDynamixLib/release"
    subprocess.run(["dotnet", "build", "QuantumDynamixLib.csproj", "-c", "Release", "--artifacts-path", str(out / "sdk"),
        f"-p:CustomAfterMicrosoftCommonTargets={targets}", "-v", "quiet"], cwd=repo, check=True)
    references = [f"-p:SdkDirectory={sdk}"] if public_preview else [f"-p:SdkBinaries={sdk}", "-p:Alpha3Api=true"]
    if args.workload == "kinematics":
        references.append("-p:M4Api=true")
    subprocess.run(["dotnet", "build", f"tools/{runner}/{runner}.csproj", "-c", "Release", "--artifacts-path",
        str(out / "runner"), *references, "-v", "quiet"], cwd=repo, check=True)
    runtime = os.environ.copy()
    runtime["QUANTUM_CONTACT_PROFILE_CASE"] = "8-pull"
    assembly = out / f"runner/bin/{runner}/release/{runner}.dll"
    if public_preview:
        for domain in ("Distance", "Time"):
            prefix = out / domain.lower()
            with prefix.with_suffix(".csv").open("w") as result, prefix.with_suffix(".phases.csv").open("w") as phases:
                subprocess.run(["dotnet", str(assembly), "preview", "4", domain], cwd=repo, env=runtime,
                    stdout=result, stderr=phases, check=True)
            print(prefix.with_suffix(".phases.csv").read_text())
        return
    with (out / "fixture.csv").open("w") as result, (out / "phases.csv").open("w") as phases:
        fixture = {"contact": "contact-train", "preview": "preview", "kinematics": "kinematics"}.get(args.workload, "distance")
        subprocess.run(["dotnet", str(assembly),
            fixture, "1" if contact else "2"],
            cwd=repo, env=runtime, stdout=result, stderr=phases, check=True)
    print((out / "phases.csv").read_text())


if __name__ == "__main__":
    main()
