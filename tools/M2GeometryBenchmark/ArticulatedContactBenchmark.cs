#if ALPHA3_API
using System.Diagnostics;
using System.Runtime.InteropServices;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;
using MathBcl = System.Math;

internal static class ArticulatedContactBenchmark
{
    private const double Gravity = 9.81;
    private const double Radius = 0.2;
    private const double InitialSpeed = 1;
    private const double ChassisMass = 4;
    private const double WheelMass = 1;
    private const double WheelAxialInertia = 0.02;
    private const double Pull = 20;
    private const double StepSeconds = 0.001;
    private const int Steps = 20;

    internal static void Run(int runs)
    {
        using Process process = Process.GetCurrentProcess();
        if (OperatingSystem.IsWindows() && (process.ProcessorAffinity.ToInt64() & 4) != 0)
        { process.ProcessorAffinity = new nint(4); }
        string affinity = OperatingSystem.IsWindows() ? $"0x{process.ProcessorAffinity.ToInt64():X}" : "platform default";
        Console.Error.WriteLine($"{RuntimeInformation.OSDescription}; {RuntimeInformation.ProcessArchitecture}; {RuntimeInformation.FrameworkDescription}; affinity {affinity}");
        Console.WriteLine("fixture,chassis,bodies,joints,phase,run,ms,verification_ms,allocated_bytes,peak_working_set_bytes,accepted_steps,accepted_seconds,accepted_geometry_evaluations,normal_set_iterations,max_weight_error_n,max_normal_error_n,max_traction_error_n,max_gap_m,max_joint_gap_m,max_joint_slip_m_per_s,max_speed_error_m_per_s,max_spin_error_rad_per_s,status,diagnostic");
        foreach (int chassis in new[] { 2, 4, 8 })
        {
            bool profileOnly = Environment.GetEnvironmentVariable("QUANTUM_CONTACT_PROFILE_CASE") == "8-pull";
            if (profileOnly && chassis != 8) { continue; }
            Fixture fixture = Prepare(chassis);
            if (!profileOnly) { Measure(fixture, tractive: false); }
            Measure(fixture, tractive: true);
        }

        void Measure(Fixture fixture, bool tractive)
        {
            string name = tractive ? "alpha3-articulated-rolling-pull-v1" : "alpha3-articulated-coast-v1";
            var warm = new List<double>(runs);
            double firstMs = 0;
            for (int run = 0; run <= runs; run++)
            {
                var metrics = new Metrics();
                long startAllocated = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                try { Advance(fixture, tractive, metrics); }
                catch (ContactSolveException error) { metrics.Failure = $"{error.Failure}: {error.Message}"; }
                double elapsed = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
                long allocated = GC.GetAllocatedBytesForCurrentThread() - startAllocated;
                process.Refresh();
                string status = metrics.Failure is null ? "Complete" : "Unresolved";
                string diagnostic = metrics.Failure?.Replace("\"", "\"\"").Replace('\r', ' ').Replace('\n', ' ') ?? "";
                Console.WriteLine($"{name},{fixture.Chassis.Length},{fixture.Contact.Dynamics.Bodies.Count},{2 * fixture.Chassis.Length - 1},"
                    + $"{(run == 0 ? "first" : "warm")},{run},{elapsed:R},{metrics.VerificationMs:R},{allocated},{process.PeakWorkingSet64},"
                    + $"{metrics.Steps},{metrics.Steps * StepSeconds:R},{metrics.GeometryEvaluations},{metrics.NormalSetIterations},"
                    + $"{metrics.WeightError:R},{metrics.NormalError:R},{metrics.TractionError:R},{metrics.Gap:R},{metrics.JointGap:R},"
                    + $"{metrics.JointSlip:R},{metrics.SpeedError:R},{metrics.SpinError:R},{status},\"{diagnostic}\"");
                if (run == 0) { firstMs = elapsed; }
                else if (metrics.Failure is null) { warm.Add(elapsed); }
            }
            warm.Sort();
            string times = warm.Count > 0
                ? $"{Median(warm):F3} ms p50, {warm[(int)MathBcl.Ceiling(0.95 * warm.Count) - 1]:F3} ms p95"
                : "no statistically reportable complete runs";
            Console.Error.WriteLine($"{name}, {fixture.Chassis.Length} chassis: {firstMs:F3} ms first, {warm.Count}/{runs} complete warm runs, {times}");
        }
    }

    private static Fixture Prepare(int count)
    {
        const double length = 38;
        const double spacing = 3;
        const double station0 = 5;
        Quaterniond bearingFrame = new(0.5, 0.5, 0.5, 0.5); // local +X axle maps exactly to world +Y
        var components = new List<VehicleComponentDefinition>();
        var bodies = new List<VehicleBodyDefinition>();
        var attachments = new List<VehicleAttachmentDefinition>();
        var connectors = new List<VehicleConnectorDefinition>();
        var seeds = new List<VehicleConnectorInitialState>();
        var mounts = new List<VehicleWheelMount>();
        var patches = new List<RailContactPatch>();
        var pairs = new List<WheelRailPair>();
        var factors = new Dictionary<string, double>(StringComparer.Ordinal);
        for (int i = 0; i < count; i++)
        {
            string chassis = $"chassis-{i}", wheel = $"wheel-{i}", bearing = $"bearing-{i}";
            double scale = 1 + i / 8.0;
            factors.Add(wheel, scale);
            components.Add(new(chassis, VehicleComponentKind.Car, chassis, [wheel]));
            components.Add(new(wheel, VehicleComponentKind.Wheel, wheel));
            bodies.Add(new(chassis, new(ChassisMass * scale, Matrix3x3d.Diagonal(1 * scale, 2 * scale, 3 * scale))));
            bodies.Add(new(wheel, new(WheelMass * scale, Matrix3x3d.Diagonal(WheelAxialInertia * scale, 0.03 * scale, 0.04 * scale))));
            attachments.Add(new($"bearing-frame-{i}", chassis, new(default, bearingFrame)));
            attachments.Add(new($"wheel-frame-{i}", wheel, RigidPose3d.Identity));
            connectors.Add(new(bearing, VehicleConnectorKind.Revolute, $"bearing-frame-{i}", $"wheel-frame-{i}"));
            seeds.Add(VehicleConnectorInitialState.Revolute(bearing, 0, InitialSpeed / Radius));
            mounts.Add(new(wheel, $"wheel-frame-{i}", new(Radius, 0.08, 0.4)));

            if (i + 1 < count)
            {
                string pin = $"coupler-{i}";
                attachments.Add(new($"positive-pin-{i}", chassis, new(new(spacing / 2, 0, 0), Quaterniond.Identity)));
                attachments.Add(new($"negative-pin-{i + 1}", $"chassis-{i + 1}", new(new(-spacing / 2, 0, 0), Quaterniond.Identity)));
                connectors.Add(new(pin, VehicleConnectorKind.Spherical, $"positive-pin-{i}", $"negative-pin-{i + 1}"));
                seeds.Add(VehicleConnectorInitialState.Spherical(pin, Quaterniond.Identity, default));
            }

            double station = station0 + spacing * i;
            string patch = $"top-{i}";
            patches.Add(new(patch, "rail", 0, station - 1.1, station + 1.1, 0, 1, RailMaterialSide.PositiveAreaVector));
            pairs.Add(new(wheel, patch));
        }

        var line = SplineCurve3d.Clamped([Vector3d.Zero, new(length, 0, 0)], 1);
        var track = new HeartlineTrack(line, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, length));
        var section = SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1);
        var rail = new RailDefinition("rail", TrackOffsetProfile.Constant(default, length), new([section]),
            new CustomFunction(0, length, (_, _) => new(0)));
        var geometry = new RailGeometry(track, new([rail]), new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
        var root = new RigidBodyState(new(new(station0, 0, Radius), Quaterniond.Identity), new(InitialSpeed, 0, 0), default);
        var definition = new TrainDefinition("scaling-train", components, bodies, attachments, connectors, mounts);
        VehicleAssembly assembly = VehicleAssembly.Initialize(definition, "chassis-0", root, seeds);
        WheelRailContactSystem contact = assembly.CreateWheelRailContactSystem(geometry, patches, pairs);
        int[] chassisIndices = Enumerable.Range(0, count).Select(i => assembly.GetBodyIndex($"chassis-{i}")).ToArray();
        int[] bearings = Enumerable.Range(0, count).Select(i => assembly.GetConnectorIndex($"bearing-{i}").Index).ToArray();
        var coast = assembly.Dynamics.Bodies.Select(body => new RigidBodyLoads(new(0, 0, -body.Mass * Gravity), default)).ToArray();
        RigidBodyLoads[] traction = (RigidBodyLoads[])coast.Clone();
        for (int i = 0; i < count; i++)
        { traction[chassisIndices[i]] = new(new(Pull * factors[$"wheel-{i}"], 0, coast[chassisIndices[i]].Force.Z), default); }
        var search = new ContactGeometrySettings(positionTolerance: 1e-11, tangencyTolerance: 1e-10);
        return new(assembly.InitialState, contact, coast, traction, chassisIndices, bearings, factors,
            new ContactSolverSettings(0.5, 0.2, 0.02, 0.05, geometry: search), new CoulombFrictionSettings(0.4, 2000));
    }

    private static void Advance(Fixture fixture, bool tractive, Metrics metrics)
    {
        const double effectiveSpinMass = WheelAxialInertia / (Radius * Radius);
        double acceleration = tractive ? Pull / (ChassisMass + WheelMass + effectiveSpinMass) : 0;
        double wheelWeight = (ChassisMass + WheelMass) * Gravity;
        double fullWeight = wheelWeight * fixture.Factors.Values.Sum();
        RigidBodyLoads[] loads = tractive ? fixture.Traction : fixture.Coast;
        Func<double, MultibodyState, IReadOnlyList<RigidBodyLoads>> evaluateLoads = (_, _) => loads;
        MultibodyState state = fixture.Initial;
        for (int step = 0; step < Steps; step++)
        {
            ContactStepResult result = tractive
                ? ContactMultibodyIntegrator.StepWithFriction(fixture.Contact, state, step * StepSeconds, StepSeconds,
                    evaluateLoads, fixture.Settings, fixture.Friction)
                : ContactMultibodyIntegrator.Step(fixture.Contact, state, step * StepSeconds, StepSeconds,
                    evaluateLoads, fixture.Settings);

            long verification = Stopwatch.GetTimestamp();
            bool coverage = result.AcceptedContacts.Count == fixture.Chassis.Length
                && result.ContactImpulses.Count == fixture.Chassis.Length;
            if (!coverage)
            {
                metrics.Failure = $"Expected {fixture.Chassis.Length} matched patches, found {result.AcceptedContacts.Count} accepted contacts and {result.ContactImpulses.Count} impulses.";
                return;
            }

            double support = 0;
            foreach (WheelRailContactImpulse contact in result.ContactImpulses)
            {
                double factor = fixture.Factors[contact.Geometry.WheelId];
                support += contact.AverageForce.Z;
                metrics.NormalError = MathBcl.Max(metrics.NormalError, MathBcl.Abs(contact.AverageForce.Z - wheelWeight * factor));
                metrics.TractionError = MathBcl.Max(metrics.TractionError, MathBcl.Abs(contact.AverageForce.X + effectiveSpinMass * acceleration * factor));
            }
            metrics.WeightError = MathBcl.Max(metrics.WeightError, MathBcl.Abs(support - fullWeight));
            foreach (WheelRailContactSample contact in result.AcceptedContacts)
            {
                metrics.Gap = MathBcl.Max(metrics.Gap, MathBcl.Abs(contact.Gap));
                metrics.GeometryEvaluations += contact.Evaluations;
            }
            metrics.JointGap = MathBcl.Max(metrics.JointGap, result.Diagnostics.MaximumJointGap);
            metrics.JointSlip = MathBcl.Max(metrics.JointSlip, result.Diagnostics.MaximumJointSlip);
            metrics.NormalSetIterations += result.Diagnostics.ActiveSetIterations;
            double expectedSpeed = InitialSpeed + (step + 1) * StepSeconds * acceleration;
            for (int i = 0; i < fixture.Chassis.Length; i++)
            {
                double actualSpeed = result.State.Bodies[fixture.Chassis[i]].LinearVelocity.X;
                double spin = RevoluteJointKinematics.Evaluate(fixture.Contact.Dynamics, result.State, fixture.Bearings[i]).AngularRate;
                metrics.SpeedError = MathBcl.Max(metrics.SpeedError, MathBcl.Abs(actualSpeed - expectedSpeed));
                metrics.SpinError = MathBcl.Max(metrics.SpinError, MathBcl.Abs(spin - expectedSpeed / Radius));
            }

            metrics.VerificationMs += Stopwatch.GetElapsedTime(verification).TotalMilliseconds;
            if (metrics.WeightError > fixture.Chassis.Length * 1e-6 || metrics.NormalError > 1e-6
                || metrics.TractionError > 2e-5 || metrics.Gap > 1e-8 || metrics.JointGap > 1e-10
                || metrics.JointSlip > 1e-10 || metrics.SpeedError > 1e-7 || metrics.SpinError > 5e-7)
            {
                metrics.Failure = $"Analytical force, gap, speed, or spin verification failed at accepted step {step + 1}.";
                return;
            }
            metrics.Steps++;
            state = result.State;
        }
    }

    private static double Median(List<double> sorted) => sorted.Count % 2 == 1 ? sorted[sorted.Count / 2]
        : (sorted[sorted.Count / 2 - 1] + sorted[sorted.Count / 2]) / 2;

    private sealed record Fixture(MultibodyState Initial, WheelRailContactSystem Contact, RigidBodyLoads[] Coast,
        RigidBodyLoads[] Traction, int[] Chassis, int[] Bearings, Dictionary<string, double> Factors,
        ContactSolverSettings Settings, CoulombFrictionSettings Friction);

    private sealed class Metrics
    {
        internal int Steps, GeometryEvaluations, NormalSetIterations;
        internal double VerificationMs, WeightError, NormalError, TractionError, Gap, JointGap, JointSlip, SpeedError, SpinError;
        internal string? Failure;
    }
}
#endif
