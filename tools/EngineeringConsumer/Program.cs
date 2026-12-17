using QuantumDynamix.Engineering;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Operations;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;
using System.Diagnostics;

static T Get<T>(EngineeringResult<T> result) where T : class =>
    result.Value ?? throw new InvalidOperationException(result.Failure!.ToString());
static void Check(bool condition, string message)
{
    if (!condition) throw new InvalidOperationException(message);
}

static void Run(bool print)
{
    // Numerical fixture settings from the rail regressions.
    var checks = new RailValidationSettings(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8);
    var section = new RailCrossSection([SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1)]);
    var rails = new RailArrangement([TrackDesign.FixedRail("left",new(0,0.5,0),100,section),
        TrackDesign.FixedRail("right",new(0,-0.5,0),100,section)]);
    var track = Get(new TrackEditor().Build(TrackDesign.Straight("line", 100, rails), new(new(), 1e-8, checks, false)));
    var route = RoutePlan.Forward(track, true);
    var train = Consist.SingleCar("T", 250, 2, new SeatDesign("front", new(new(0.4, 0, 1.2), Quaterniond.Identity)));
    var drive = ServicePlan.Drive("launch", TrackDeviceKind.Launch, new(5), new(35), 2, 1000);
    var service = ServicePlan.Exclusive(drive) with { Reverse = ReverseRule.AllowOnEnabledEdges };
    var profile = new RunProfile("example", 1, EngineeringFidelity.LevelB, new(0, 0, -9.81), new(0), 0.125, 0, 1000);
    var placement = PlacementPlan.SingleChord(4, 1e-9);
    var model = Get(EngineeringModel.Prepare(route, train, service, profile, placement));
    var enabled = RunPlan.Enabled("on", MotionPlan.OnPath(new(10), 4), service);
    foreach (var run in new[] { enabled, enabled.WithoutDevice("launch", "off") })
    {
        var session = Get(model.Start(run));
        var direct = new PrescribedPathSimulation(track.Heartline, [new(-1, 250)], profile.WorldGravityMetresPerSecondSquared, new([drive]));
        var state = new PrescribedPathState(0, 10, 4, TrackTravelDirection.Forward);
        for (int i = 1; i <= 8; i++)
        {
            var report = session.AdvanceTo(new(i * 0.125), 10000);
            Check(report.Clock.Status == EngineeringAdvanceStatus.ReachedTarget, report.ToString());
            state = direct.Step(state, 0.125, deviceControls: _ => run.Controls[0].Control).State;
            var frame = session.Latest;
            Check(frame.Time.Seconds == state.TimeSeconds && frame.Position.Metres == state.StationMetres && frame.SignedSpeedMetresPerSecond == state.VelocityMetresPerSecond, "direct motion");
            var chord = ArticulatedPathPlacement.PlaceOnRoute(model.Route, state.StationMetres, 2, [new(state.StationMetres - 4, state.StationMetres)], 1e-9);
            var chassis = Get(frame.Chassis("car"));
            var seat = Get(frame.Seat("car", "front"));
            Check(chassis.WorldPose.Position.Equals(chord.Pose!.Value.BodyFrame.Position), "chord");
            Check(seat.WorldPose.Position.Equals(chassis.WorldPose.TransformPoint(new(0.4, 0, 1.2))), "offset");
            var f = seat.LocalSpecificForceMetresPerSecondSquared.Value;
            Check(f.HasValue && f.Value.X == (run.RunId == "on" ? 2 : 0) && f.Value.Z == 9.81, "sensor");
            Check(frame.Resultant("contact").Failure?.Code == Problem.Unavailable, "contact");
            if (print && i == 8) Console.WriteLine($"{run.RunId} {frame.Position.Metres} m, {frame.SignedSpeedMetresPerSecond} m/s, seat {seat.WorldPose.Position.X} m, vertical {f!.Value.Z} m/s²");
        }
    }
    Check(EngineeringModel.Prepare(route, train, service, profile with { Fidelity = EngineeringFidelity.LevelC }, placement).Failure?.Code == Problem.Unsupported, "Level C");
}

static void CheckMechanisms()
{
    var section = new RailCrossSection([SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1)]);
    var rails = new RailArrangement([TrackDesign.FixedRail("left", new(0, 0.5, 0), 20, section),
        TrackDesign.FixedRail("right", new(0, -0.5, 0), 20, section)]);
    var track = Get(new TrackEditor().Build(TrackDesign.Straight("line", 20, rails),
        new(new(), 1e-8, new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8), false)));
    var route = new RoutePlan("through", [
        new(new("a", "entry", "join", 10, [new("A", 0, 10)], true), track, new(0), new(10), TrackTravelDirection.Forward),
        new(new("b", "join", "exit", 10, [new("B", 0, 10)], true), track, new(10), new(20), TrackTravelDirection.Forward)],
        [new([new("left", "left", 1, 1), new("right", "right", 1, 1)], new(1e-4, 1e-4, 1e-4))]);
    var train = Consist.SingleCar("T", 250, 2, new SeatDesign("seat", RigidPose3d.Identity));
    var front = train.Bogies[0];
    var mount = new RigidPose3d(new(0, 0.5, 0.2), Quaterniond.FromAxisAngle(Vector3d.UnitZ, Math.PI / 2));
    var truck = front.Design with { Wheels = [new("roller", mount, -Vector3d.UnitZ, 0.2, 0)] };
    train = train with { Bogies = [front with { Design = truck }, train.Bogies[1]] };
    var profile = new RunProfile("guides", 1, EngineeringFidelity.LevelB, new(0, 0, -9.81), new(0), 0.125, 0, 1000);
    var builder = new RideBuilder(route, train, profile);
    var chord = PlacementPlan.SingleChord(4, 1e-9);
    Check(builder.Build(new(1, 1), chord).Failure?.Code == Problem.MissingGuide, "missing guide");
    var placement = chord with { Wheels = [new("front", "roller", ["left", "left"])], AlignmentToleranceRadians = 1e-9 };
    // The second pin must lie on positive attachment X, towards the rear.
    var rearward = Quaterniond.FromAxisAngle(Vector3d.UnitZ, Math.PI);
    var joint = new JointFit("car", "front", new(default, rearward), new(Vector3d.UnitX, rearward),
        true, [new(new(1, 1, 0), "front", Vector3d.UnitY)], -0.5, 0.5, 0);
    foreach (var plan in new[] { placement, placement with { Chords = [], Joints = [joint] } })
    {
        var model = Get(builder.Build(new(1, 1), plan));
        var session = Get(model.Start(new("forward", MotionPlan.OnPath(new(9), 2), [])));
        var report = session.AdvanceTo(new(1), 200000);
        Check(report.Clock.Status == EngineeringAdvanceStatus.ReachedTarget, report.ToString());
        var frame = session.Latest;
        var wheel = Get(frame.Wheel("front", "roller")).Sample;
        Check(frame.Visit.VisitIndex == 1 && frame.Blocks.All(b => b.Occupancy == BlockOccupancy.Occupied), "seam footprint");
        Check(Math.Abs(wheel.PhaseRadians - 10) < 1e-9, "wheel travel");
        Check(Math.Abs(Get(frame.Chassis("car")).WorldPose.Position.X - 10) < 1e-9, "midpoint");
    }
    Console.WriteLine("Chord, two-pin fit, wheel phase and two-block seam passed.");
    var shared = Consist.SingleCar("two", 250, 2, new SeatDesign("seat", RigidPose3d.Identity));
    var second = shared.Cars[0] with { Id = "second", FrontBogie = "rear", RearBogie = "last", MassStationOffsetMetres = -3 };
    shared = shared with { Cars = [shared.Cars[0], second], RearExtentMetres = 4,
        Bogies = [.. shared.Bogies, shared.Bogies[1] with { Id = "last", StationOffsetMetres = -4 }] };
    var tandem = chord with { Chords = [chord.Chords[0], chord.Chords[0] with { CarId = "second" }] };
    var blocked = new RideBuilder(route, shared, profile).Schedule(new RideBlockReservationEvent(0, 0, "two", "A"));
    var protectedModel = Get(blocked.Build(new(2, 1), tandem, EntryRule.RequireReservationAndClear));
    var restricted = Get(protectedModel.Start(new("restricted", MotionPlan.OnPath(new(9), 2), [])));
    var denied = restricted.AdvanceTo(new(1), 10000);
    Check(denied.Interruption?.Code == Problem.EntryDenied && restricted.Latest.Position.Metres == 10, "unreserved crossing");
    var before = restricted.Latest;
    restricted.AdvanceTo(new(1), 10000);
    Check(ReferenceEquals(before, restricted.Latest), "rejected publication");
    blocked.Schedule(new RideBlockReservationEvent(0, 1, "two", "B"));
    var allowed = Get(blocked.Build(new(3, 1), tandem, EntryRule.RequireReservationAndClear));
    var shuttle = Get(allowed.Start(new("reserved", MotionPlan.OnPath(new(9), 2), [])));
    Check(shuttle.AdvanceTo(new(1), 10000).Clock.Status == EngineeringAdvanceStatus.ReachedTarget, "reserved crossing");
    Check(Get(shuttle.Latest.Chassis("second")).WorldPose.Position.X == 8, "shared pin");
    Console.WriteLine("Shared bogie, reservation denial, atomic retry and accepted crossing passed.");
}

static void CheckRepeatedVisit()
{
    var section = new RailCrossSection([SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1)]);
    var rails = new RailArrangement([TrackDesign.FixedRail("left", new(0, 0.5, 0), 16, section),
        TrackDesign.FixedRail("right", new(0, -0.5, 0), 16, section)]);
    var visits = new List<Visit>();
    for (int i = 0; i < 4; i++)
    {
        var rotation = Quaterniond.FromAxisAngle(Vector3d.UnitZ, i * Math.PI / 2);
        var curve = SplineCurve3d.Clamped([rotation.Rotate(new(10, 0, 0)), rotation.Rotate(new(10, 10, 0)),
            rotation.Rotate(new(0, 10, 0))], 2, [1, Math.Sqrt(0.5), 1]);
        var track = Get(new TrackEditor().Build(new($"arc{i}", curve, Vector3d.UnitZ,
            TrackOffsetProfile.Constant(default, 16), null, rails, []),
            new(new(1e-12, 1e-13), 1e-8, new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8), false)));
        double length = track.Rails.HeartlineLength;
        var edge = new RideEdge(track.Id, $"n{i}", $"n{(i + 1) % 4}", length, [new($"block{i}", 0, length)]);
        visits.Add(new(edge, track, new(0), new(length), TrackTravelDirection.Forward));
    }
    double lap = visits.Sum(v => v.End.Metres);
    visits.Add(visits[0]);
    var seam = new Seam([new("left", "left", 1, 1), new("right", "right", 1, 1)], new(1e-4, 1e-4, 1e-4));
    var route = new RoutePlan("repeat", visits, [seam, seam, seam, seam]);
    var train = Consist.SingleCar("train", 250, 2, new SeatDesign("inside", new(Vector3d.UnitY, Quaterniond.Identity)));
    var profile = new RunProfile("circle", 1, EngineeringFidelity.LevelA, new(0, 0, -9.81), new(0), 0.125, 0, 1000);
    var model = Get(EngineeringModel.Prepare(route, train, ServicePlan.Exclusive(), profile));
    var acceleration = new ScalarTimeline(ProfileDomain.Time, [ScalarFunctions.Constant(0, 2, 0)]);
    var region = new Region(ProfileDomain.Time, 0, 2, new Dictionary<string, ScalarTimeline> { ["a"] = acceleration });
    var trajectory = new LongitudinalAccelerationProfile([new(region, "a")], 0, [0, 0, 0, 0])
        .IntegrateTime(new(lap - 1, 4), new(1e-9, 1e-9, 32, 100000));
    var session = Get(model.Start(new("lap", MotionPlan.Timed(trajectory, TrackTravelDirection.Forward), [])));
    var report = session.AdvanceTo(new(1), 10000);
    Check(report.Clock.Status == EngineeringAdvanceStatus.ReachedTarget, report.ToString());
    var seat = Get(session.Latest.Seat("car", "inside"));
    Check(seat.Location.VisitIndex == 4 && Math.Abs(seat.LocalSpecificForceMetresPerSecondSquared.Value!.Value.Y - 1.44) < 1e-8, "repeat");
    Console.WriteLine("Repeated circular visit and offset seat passed.");
}

var watch = Stopwatch.StartNew();
Run(true);
Console.WriteLine($"First invocation including console output {watch.Elapsed.TotalMilliseconds:F3} ms");
CheckMechanisms();
CheckRepeatedVisit();
if (args.Contains("--benchmark"))
{
    var samples = new double[100];
    var collections = Enumerable.Range(0, 3).Select(GC.CollectionCount).ToArray();
    long bytes = GC.GetAllocatedBytesForCurrentThread();
    for (int i = 0; i < samples.Length; i++)
    {
        watch.Restart();
        Run(false);
        samples[i] = watch.Elapsed.TotalMilliseconds;
    }
    long allocated = GC.GetAllocatedBytesForCurrentThread() - bytes;
    Array.Sort(samples);
    Console.WriteLine($"100 paired workflows, 1600 accepted steps plus direct comparisons. p50/p95/p99 ms {samples[49]:F4}/{samples[94]:F4}/{samples[98]:F4}, bytes/pair {allocated / 100}, GC {string.Join(",", collections.Select((n, i) => GC.CollectionCount(i) - n))}, peak {Process.GetCurrentProcess().PeakWorkingSet64}");
}
