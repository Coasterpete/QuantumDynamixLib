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
#if M4_API
using QuantumDynamix.Operations;
#endif

internal static class VehicleBenchmark
{
    private const double AvailableSimulatedSeconds = 4;
    private const double LevelCStepSeconds = 0.001;

    internal static void Run(int runs, bool kinematicsOnly = false)
    {
        Process process = Process.GetCurrentProcess();
        if (OperatingSystem.IsWindows()) { process.ProcessorAffinity = new nint(1); }
        Console.WriteLine($"# framework={RuntimeInformation.FrameworkDescription}, os={RuntimeInformation.OSDescription}, clock={Stopwatch.Frequency}");
        Console.WriteLine("fixture,items,run,ms,allocated_bytes,work,maximum_error,simulated_seconds");

        HeartlineTrack track = VariedTrack();
        var simulator = new PrescribedPathSimulation(track,
            Enumerable.Range(0, 24).Select(i => new PrescribedPathCar(-3.5 * i, 200 + 5 * i)), new(0, 0, -9.81));
        if (!kinematicsOnly)
        {
            Measure("level-a-varied-24-cars", 24, Prescribed);
            Measure("level-b-varied-32x12", 384, () => Articulated());
        }
#if M4_API
        var guide = new RailDefinition("guide", TrackOffsetProfile.Constant(default, 400),
            new([SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1)]), new CustomFunction(0, 400, (_, _) => new(0)));
        var geometry = new RailGeometry(track, new([guide]), new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
        var entry = Bind("entry", "start", "seam", 0, 120);
        var exit = Bind("exit", "seam", "finish", 120, geometry.HeartlineLength);
        var rideRoute = new RideRoute("benchmark", [new("entry"), new("exit")]);
        var prepared = new GeometryBackedRoute(rideRoute, [entry, exit]);
        Measure("level-b-route-preparation", 2, () =>
        {
            var fresh = new GeometryBackedRoute(rideRoute, [entry, exit]);
            return (2, System.Math.Abs(fresh.LengthMetres - geometry.HeartlineLength), 0);
        });
        Measure("level-b-directed-32x12", 384, () => Articulated(prepared));
        if (kinematicsOnly)
        {
            var bracket = new TrailingAxleBranch[1];
            Measure("directed-reused-bracket-32x12", 384, () => Articulated(prepared, bracket));
            KinematicBenchmarks.Run((fixture, count, action) => Measure(fixture, count, action));
            Console.WriteLine($"# peak_working_set_bytes={process.PeakWorkingSet64}");
            return;
        }

        DirectedTrackGeometry Bind(string id, string from, string to, double a, double b) =>
            new(new(id, from, to, b - a, [new(id, 0, b - a)], true), geometry, 0, a, b);
#endif
        var contactOne = PrepareContact(1);
        Measure("level-c-flat-rigid-1-ms", 1, contactOne);
        foreach (int wheels in new[] { 4, 12 })
        {
            Measure("level-c-independent-wheel-scaling", wheels, PrepareContact(wheels), System.Math.Min(runs, 5));
        }
        foreach (int count in new[] { 128, 512, 2048 })
        {
            int itemCount = count;
            Measure("dynamic-clearance-build-query", itemCount, () => Clearance(itemCount));
        }
        Console.WriteLine($"# peak_working_set_bytes={process.PeakWorkingSet64}");

        (long, double, double) Prescribed()
        {
            const double step = 0.01;
            var state = new PrescribedPathState(0, 115, 10, TrackTravelDirection.Forward);
            double maxError = 0;
            int steps = (int)(AvailableSimulatedSeconds / step);
            for (int index = 0; index < steps; index++)
            {
                PrescribedPathStep accepted = simulator.Step(state, step);
                if (accepted.Status != PrescribedPathStepStatus.Advanced)
                { throw new InvalidOperationException($"Unexpected Level A status {accepted.Status}."); }
                double modeled = state.VelocityMetresPerSecond + step * accepted.InitialForces.AccelerationMetresPerSecondSquared;
                maxError = System.Math.Max(maxError, System.Math.Abs(modeled - accepted.State.VelocityMetresPerSecond));
                state = accepted.State;
            }
            return (steps * 24, maxError, state.TimeSeconds);
        }

        (long, double, double) Articulated(
#if M4_API
            GeometryBackedRoute? route = null, TrailingAxleBranch[]? bracket = null
#endif
        )
        {
            long work = 0;
            double largest = 0;
            for (int pose = 0; pose < 32; pose++)
            {
                double station = 105 + pose;
                for (int car = 0; car < 12; car++)
                {
#if M4_API
                    if (bracket is not null) { bracket[0] = new(station - 4, station - 2); }
#endif
                    ArticulatedPlacementResult result =
#if M4_API
                        route is not null ? ArticulatedPathPlacement.PlaceOnRoute(route, station, 3,
                            bracket ?? [new(station - 4, station - 2)], 1e-8) :
#endif
                        ArticulatedPathPlacement.Place(track, station, 3,
                        [new(station - 4, station - 2)], 1e-8);
                    if (result.Pose is not ArticulatedAxlePose accepted)
                    { throw new InvalidOperationException($"Unexpected Level B status {result.Status}."); }
                    largest = System.Math.Max(largest, System.Math.Abs((accepted.LeadingAxle - accepted.TrailingAxle).Length - 3));
                    work += result.Evaluations;
                    station = accepted.TrailingStationMetres;
                }
            }
            return (work, largest, 0);
        }

        Func<(long, double, double)> PrepareContact(int wheelCount)
        {
            const double length = 60;
            var line = SplineCurve3d.Clamped([Vector3d.Zero, new(length, 0, 0)], 1);
            var heartline = new HeartlineTrack(line, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, length));
            var profile = SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1);
            var rail = new RailDefinition("rail", TrackOffsetProfile.Constant(default, length), new([profile]),
                new CustomFunction(0, length, (_, _) => new(0)));
            var rails = new RailGeometry(heartline, new([rail]), new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
            var wheelPose = new RigidPose3d(default, Quaterniond.FromAxisAngle(Vector3d.UnitZ, System.Math.PI / 2));
            var mass = new RigidBodyMassProperties(2, Matrix3x3d.Diagonal(2, 3, 4));
            int[] indices = Enumerable.Range(0, wheelCount).ToArray();
            var system = new WheelRailContactSystem(new(Enumerable.Repeat(mass, wheelCount), []), rails,
                indices.Select(i => new WheelDefinition($"wheel-{i}", i, wheelPose, new(0.2, 0.08, 0.4))),
                indices.Select(i => new RailContactPatch($"top-{i}", "rail", 0, 3 + 4 * i, 7 + 4 * i,
                    0, 1, RailMaterialSide.PositiveAreaVector)),
                indices.Select(i => new WheelRailPair($"wheel-{i}", $"top-{i}")));
            var initial = new MultibodyState(indices.Select(i => new RigidBodyState(
                new(new(5 + 4 * i, 0, 0.2), Quaterniond.Identity), default, default)));
            RigidBodyLoads[] loads = Enumerable.Repeat(new RigidBodyLoads(new(0, 0, -20), default), wheelCount).ToArray();
            var settings = new ContactSolverSettings(0.5, 0.2, 0.02, 0.05);
            var friction = new CoulombFrictionSettings(0.5);
            return () =>
            {
                MultibodyState state = initial;
                double largest = 0;
                long work = 0;
                for (int i = 0; i < 20; i++)
                {
                    ContactStepResult result = ContactMultibodyIntegrator.StepWithFriction(system, state, i * LevelCStepSeconds,
                        LevelCStepSeconds, (_, _) => loads, settings, friction);
                    largest = System.Math.Max(largest, result.ContactImpulses.Max(contact => System.Math.Abs(contact.AverageForce.Z - 20)));
                    work += result.AcceptedContacts.Sum(contact => contact.Evaluations);
                    state = result.State;
                }
                if (largest > 1e-7) { throw new InvalidOperationException("Level C reference load changed."); }
                return (work, largest, 20 * LevelCStepSeconds);
            };
        }

        (long, double, double) Clearance(int count)
        {
            var envelope = ClearanceEnvelope.Sphere(0.4);
            var index = new ClearanceMotionIndex(Enumerable.Range(0, count).Select(i =>
            {
                Vector3d center = new(5.0 * i, i % 4 == 0 ? 0.1 : 2, 0);
                return new ClearanceMotion($"object-{i}", envelope, [new(0, center), new(4, center)]);
            }));
            var motion = new ClearanceMotion("vehicle", envelope, [new(0, new(1, 0, 0), 1), new(4, new(101, 0, 0), 101)]);
            var settings = new ClearanceSettings(0.2, 0, 1e-7, budget: new GeometryBudget(1000));
            var ids = new long[index.Count];
            SpatialOverlapCount candidates = index.FindCandidates(motion, settings, ids);
            long work = 0;
            for (int i = 0; i < candidates.Written; i++)
            {
                long id = ids[i];
                DynamicClearanceResult result = DynamicClearance.Screen(motion, index.GetMotion(id)!, new(0, 4), settings, 1e-6);
                work += result.WorkUsed;
                double offset = 5 * id - System.Math.Clamp(5 * id, 1, 101);
                double side = id % 4 == 0 ? 0.1 : 2;
                bool intersects = offset * offset + side * side < 0.8 * 0.8;
                var expected = intersects ? ClearanceStatus.DetectedInterference : ClearanceStatus.ResolvedClear;
                if (result.Status != expected)
                { throw new InvalidOperationException($"Expected {expected} for object {id}, found {result.Status}."); }
            }
            return (work, 0, 4);
        }

        void Measure(string fixture, int items, Func<(long Work, double Error, double Simulated)> action, int? runCount = null)
        {
            int gen0 = GC.CollectionCount(0), gen1 = GC.CollectionCount(1), gen2 = GC.CollectionCount(2);
            for (int run = 0; run <= (runCount ?? runs); run++)
            {
                long allocated = GC.GetAllocatedBytesForCurrentThread();
                long start = Stopwatch.GetTimestamp();
                var result = action();
                double milliseconds = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
                Console.WriteLine($"{fixture},{items},{run},{milliseconds:F6},{GC.GetAllocatedBytesForCurrentThread() - allocated}," +
                    $"{result.Work},{result.Error:R},{result.Simulated:R}");
            }
            if (kinematicsOnly)
            {
                Console.WriteLine($"# {fixture} GC={GC.CollectionCount(0) - gen0}/{GC.CollectionCount(1) - gen1}/{GC.CollectionCount(2) - gen2}");
            }
        }
    }

    private static HeartlineTrack VariedTrack()
    {
        var points = Enumerable.Range(0, 61)
            .Select(i => new Vector3d(5 * i, 3 * System.Math.Sin(i / 4.0), 2 * System.Math.Sin(i / 7.0))).ToArray();
        var curve = SplineCurve3d.Clamped(points, 3);
        return new(curve, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 400),
            new CustomFunction(0, 400, (s, _) => new(0.1 * System.Math.Sin(s / 25))));
    }
}
#endif
