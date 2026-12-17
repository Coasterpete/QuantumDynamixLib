# M5 engineering SDK · consolidated design for owner review

**Approved design record.** See the [implementation report](M5Implementation.md) for final names, restrictions and verification. These fragments preserve the original review syntax. Based on GitHub main `6de1d85` and the [M5 handoff](M5EngineeringHandoff.md). Approval covers the additive public surface below, its engineering rules and the verification work as one package. No change to either M4 exception, numerical tolerances, computational limits or existing contracts is implied.

## What a caller should see

Define a line once, bind it to a directed visit, place a train and ask for the accepted seat reading. Disable a drive by changing run controls. Neither operation should require editing the spline, cloning a rail map or mutating a previous result.

```csharp
// Design example. Inputs such as rails, settings and train are authored below or supplied by the caller.
var line = SplineCurve3d.Clamped([Vector3d.Zero, new(100, 0, 0)], 1);
var design = new TrackDesign("straight", line, Vector3d.UnitZ,
    TrackOffsetProfile.Constant(default, 100), null, rails, []);
var editor = new TrackEditor();
var built = editor.Apply(null, 1, design, settings, token);
if (!built.TryGet(out var track)) { Console.WriteLine(built.Failure); return; }

var edge = new RideEdge("out", "start", "end", 100, [new BlockSection("A", 0, 100)], true);
var route = new RoutePlan("test", [new Visit(edge, track, new(0), new(100),
    TrackTravelDirection.Forward)], []);
var service = new ServicePlan([], [drive], TrackDeviceOverlap.Exclusive,
    EntryRule.RequireKnownClear, ReverseRule.AllowOnEnabledEdges, []);
var model = new ModelDesign(new(1, 1), route, train, placement, service, profile);
var prepared = EngineeringModel.Prepare(model, token);
if (!prepared.TryGet(out var ride)) { Console.WriteLine(prepared.Failure); return; }

foreach (bool active in new[] { true, false })
{
    var run = new RunPlan(active ? "on" : "off", motion,
        [new DeviceSwitch(drive.Id, new TrackDeviceControl(true, active))]);
    var started = ride.Start(run, token);
    if (!started.TryGet(out var session)) { Console.WriteLine(started.Failure); continue; }
    var advance = session.AdvanceTo(new(1), workLimit, token);
    var frame = session.Latest;
    Console.WriteLine((advance.Clock.Status, frame.Time, frame.Chassis("car").Value));
    if (frame.Seat("car", "front").TryGet(out var seat))
    {
        var force = seat.LocalSpecificForceMetresPerSecondSquared;
        Console.WriteLine(force.Value is Vector3d f ? f.ToString() : force.Reason);
    }
    Console.WriteLine(frame.Resultant("contact").Failure); // unavailable for A/B
}
```

These are review fragments. See the [runnable consumer](../tools/EngineeringConsumer/Program.cs) for complete inputs and checks. A failed advance can leave a valid prefix. A valid seat can have an unavailable force channel.

## Reading the declarations

Add `QuantumDynamix.Engineering` in **QuantumDynamixLib.dll** using the existing source areas by responsibility. No new project, package or reference from Mathematics. The extra namespace keeps routine discovery short and avoids collisions with advanced types such as `TrainDefinition`. Compile against .NET 10. Preserve the [handbook](SDKProgrammingHandbook.md) entry points and existing namespaces.

The following C# outlines specify public members, omitting bodies, imports and repetitive visibility. All listed types and members are public. Classes without a listed constructor are SDK-created. Positional records have the shown construction and properties. Request records are **inputs**. Their lists can belong to a caller until submission returns. Freeze and validate the complete reachable graph on submission, including nested collections. Share verified immutable objects, copy mutable data, reject unfreezable functions or delegates for retained runs. No mutable array behind a castable read-only view. No promise of structural equality for record collections. Never use record equality as a cache key.

### Values, failures and identity

```csharp
readonly record struct TimePoint(double Seconds);
readonly record struct RoutePoint(double Metres);
readonly record struct HeartlinePoint(double Metres);
readonly record struct Revisions(long Model, long Topology);
enum Problem { InvalidInput, Unsupported, StaleRevision, InvalidGeometry, MissingGuide,
    Infeasible, Ambiguous, Conflict, EntryDenied, Unavailable, Cancelled,
    WorkExhausted, RecordingFull, NumericalFailure, UnknownId, InvalidState }
sealed record Issue(Problem Code, string Path, string Detail, string? KernelStatus,
    double? Residual, string? ResidualUnit, long WorkUsed);
sealed class Outcome<T> where T : class {
    T? Value { get; }
    Issue? Failure { get; }
    bool TryGet([NotNullWhen(true)] out T? value);
}
```

Small immutable structs separate coordinates that can all be 10.0 yet refer to different places. Seconds are absolute simulation time unless marked elapsed. Metres, kilograms, seconds, radians and newtons use binary64. Spline parameters and weights are dimensionless. Methods calculate, validate or change state. Properties read stored data. IDs are nonblank, ordinal and case-sensitive, unique per kind and owning scope. Use occurrence IDs for repeated parts, zero-based visit indices for repeated edges. Reject nonfinite inputs, unknown enum values, bad ranges and invalid default structs at entry. No sentinel zero.

Exactly one outcome arm is present. Use the existing `EngineeringValue<T>` for individual struct channels, including indeterminate and unresolved states. Keep kernel status, path including offending ID/index, measured residual with unit when available and actual work. Expected refusals return data. Null required object arguments are programmer errors. Never convert unexpected defects to valid states. No public virtual base classes or new plug-in interface in this proposal. A validated snapshot is the extension boundary.

### Continuous geometry and design work

```csharp
sealed record Marker(string Id, HeartlinePoint Station, EvaluationSide Side);
sealed record TrackDesign(string Id, SplineCurve3d Heartline, Vector3d InitialUp,
    TrackOffsetProfile SpineOffsets, IScalarFunction? BankRadians,
    RailArrangement Rails, IReadOnlyList<Marker> Markers);
sealed record GeometrySettings(QuadratureSettings Length, double FrameToleranceRadians,
    RailValidationSettings RailChecks, bool Closed);
sealed class PreparedTrack {
    string Id { get; }
    long Revision { get; }
    HeartlineTrack Heartline { get; }
    RailGeometry Rails { get; }
    IReadOnlyList<Marker> Markers { get; }
    Outcome<SectionSample> At(HeartlinePoint station, EvaluationSide side);
}
sealed record SectionSample(HeartlineTrackSample Track, IReadOnlyList<RailSample> Rails);
sealed class TrackEditor {
    TrackEditor();
    PreparedTrack? Current { get; }
    Outcome<PreparedTrack> Apply(long? expectedRevision, long nextRevision,
        TrackDesign design, GeometrySettings settings, CancellationToken token = default);
}
sealed record Visit(RideEdge Edge, PreparedTrack Track, HeartlinePoint Start,
    HeartlinePoint End, TrackTravelDirection Direction);
sealed record Seam(IReadOnlyList<RailJunctionMatch> Rails, RailJunctionTolerances Tolerances);
sealed record RoutePlan(string Id, IReadOnlyList<Visit> Visits, IReadOnlyList<Seam> Seams);
```

Use `SplineCurve3d.Clamped`, `Periodic` or an explicit spline definition and controls. Supply positive weights for NURBS. Keep [spline editing](M2SplineGeometry.md) for insertion, degree elevation, endpoint matching, joining and tolerance-controlled removal. Preserve its diagnostics. Replace the curve or bank by value, never edit a live track.

```csharp
var next = design with { Heartline = SplineCurveEditing.InsertKnot(line, 0.5),
                         BankRadians = bankProfile };
var edited = editor.Apply(track.Revision, 2, next, settings, token);
```

Initial up seeds rotation-minimizing frames. Null bank means zero bank. Offsets use banked forward, left and up. Compose each rail with `RailDefinition`, offsets, `RailCrossSection` boundaries/datums and section roll. Validate spacing, joins and closure with [rail geometry](../QuantumDynamix.Track/RailGeometry.cs). Markers retain metres and side. Resolve them again after edits, reject out-of-range positions. Existing parameter-anchored features keep their separate meaning. Individual rail length is never a substitute for heartline or route length.

One editor per track ID. Null expected revision means empty. Require increasing nonnegative submitted revisions. Admit only the latest submitted candidate still based on Current. Cancelled, failed or superseded candidates cannot displace it. Reuse only identical verified dependencies. Changes to curve/length invalidate station maps and downstream frames, rails, visit locations, wheel maps and placement. Bank changes invalidate banked frames and dependents. Rail-only edits retain unaffected heartline work. Revalidate downstream seams and features. If locality is uncertain rebuild the entire affected dependency. Hold only current and bounded in-flight work per editor. Old snapshots live as long as their consumers.

Use one seam per adjacent visit in order, explicitly unroll repetitions. Start and End bind edge coordinates before traversal reversal. Use [directed geometry](../QuantumDynamix.Operations/DirectedTrackGeometry.cs) and `GeometryBackedRoute.Locate` with explicit sides at junctions. Validate length, nodes, direction, shared edge consistency, correspondence, material side and frame. Reject gaps, incompatible closure and moving edges. Never silently wrap or transfer to another visit.

**Force-vector design stays typed through the existing public contracts.** No duplicate façade for each solver. Forward reconstruction uses `HeartlineReconstructor`, windowed work uses `FvdPreviewSession.Submit` and `TryEvaluate` within returned coverage. Inverse work uses `InverseHeartlineReconstructor` and `InverseHeartlineSpline.Fit`. Compose distance/time and geometry/force regions with `HybridHeartlineSession.Build`. Use `HybridHeartlineOptimizer.Optimize` for multivariable closure with caller variables, starts, residuals, constraints and existing budgets. Caller callbacks stay outside simulation. Inspect status, joins, reused regions and fit errors, then submit a successful independently checked spline through Apply. A preview is never automatic acceptance. Compare incremental against full rebuilds and independent samples. Estimated error, sampled agreement and a continuous bound are different evidence.

```csharp
var preview = previews.Submit(request, token);
var query = preview.TryEvaluate(stationMetres, side, out var sample);
var assembled = hybrids.Build(revision, regions, initial, gravity, tolerances, token);
// Only promote the selected fitted curve after checking its status, joins and fit.
```

### Vehicles, components and placement

```csharp
sealed record SeatDesign(string Id, RigidPose3d SensorInCar);
sealed record WheelDesign(string Id, RigidPose3d MountInBogie,
    Vector3d LocalTreadDirection, double RadiusMetres, double InitialPhaseRadians);
sealed record BogieDesign(string Id, RigidPose3d PinInBogie, IReadOnlyList<WheelDesign> Wheels);
sealed record CarDesign(string Id, double MassKilograms, RigidPose3d FrontPinInCar,
    RigidPose3d RearPinInCar, IReadOnlyList<SeatDesign> Seats);
sealed record CarUse(string Id, CarDesign Design, string FrontBogie, string RearBogie,
    double MassStationOffsetMetres);
sealed record BogieUse(string Id, BogieDesign Design, double StationOffsetMetres);
sealed record Consist(string Id, IReadOnlyList<CarUse> Cars, IReadOnlyList<BogieUse> Bogies,
    double RearExtentMetres, double FrontExtentMetres);
sealed record CoasterStyle(string Id, RailArrangement Rails,
    IReadOnlyList<CarDesign> Cars, IReadOnlyList<BogieDesign> Bogies);
readonly record struct AxleSearch(double NearestBehindMetres, double FarthestBehindMetres);
sealed record Chord(string CarId, IReadOnlyList<AxleSearch> Branches,
    int? PreferredBranch);
sealed record Guide(Vector3d PointInChildMetres, string BogieId, Vector3d PointInBogieMetres);
sealed record JointFit(string CarId, string ParentBogieId, RigidPose3d ParentAttachment,
    RigidPose3d ChildAttachment, bool CloseSecondPin, IReadOnlyList<Guide> Guides,
    double MinimumRadians, double MaximumRadians, double SeedRadians);
sealed record WheelGuide(string BogieId, string WheelId, IReadOnlyList<string> RailIdsByVisit);
sealed record PlacementPlan(IReadOnlyList<Chord> Chords, IReadOnlyList<JointFit> Joints,
    IReadOnlyList<WheelGuide> Wheels, double PositionToleranceMetres,
    double AlignmentToleranceRadians, int MaximumChordEvaluations,
    NonlinearOptimizationOptions HingeOptions, QuadratureSettings WheelLength);
```

A style is a caller-owned catalog. Pass its selected rails and components into the designs to freeze them on submission. No inherited behavior, hidden registry or live link to run state. Reusing a bogie design with two different IDs produces two placements. Referencing the **same occurrence** from adjacent cars produces one shared pin. Use an explicit car mass at its longitudinal offset in Level A. No additional implicit bogie mass or inferred inertia. Extents are nonnegative distances behind/ahead of the route reference. Require an authored conservative operational footprint valid over the admitted domain. Reject an unverified footprint for entry. It is not a clearance calculation.

```csharp
var pin = RigidPose3d.Identity;
var front = new SeatDesign("front", new(new(0.4, 0, 1.2), Quaterniond.Identity));
var car = new CarDesign("standard", 250, new(new(1,0,0), Quaterniond.Identity),
    new(new(-1,0,0), Quaterniond.Identity), [front]);
var truck = new BogieDesign("standard", pin, []);
var train = new Consist("T", [new CarUse("car", car, "a", "b", -1)],
    [new BogieUse("a", truck, 0), new BogieUse("b", truck, -2)], 2, 0);
// Level B on this straight. For a 10 m lead the trailing root is 8 m.
var placement = new PlacementPlan([new Chord("car", [new AxleSearch(0, 4)], null)],
    [], [], positionTolerance, alignmentTolerance, maxEvaluations, hingeOptions, wheelLength);
```

| Selected placement | Admission and rejection |
| --- | --- |
| Level A reference | Empty placement lists. A car follows the banked path frame at its mass offset. Bogie IDs describe the catalog only. No pin closure, independent wheel or load claim. |
| Level B chord | One chord per participating car. Start at the leading guide, use [PlaceOnRoute](../QuantumDynamix.Vehicles/ArticulatedPathPlacement.cs) and carry the branch through the run. Use pin separation as wheelbase and transform from the kernel frame to the authored car datum. Require compatible collinear pin geometry and validate both pins. Leading and trailing describe the authored body even when speed reverses. |
| Level B guided | Resolve bogies at authored offsets in directed frames, mapping each local pin frame onto its guide. Fit one bounded angle about attachment +X with [Fit](../QuantumDynamix.Vehicles/KinematicHingePlacement.cs), or use FitBetweenPins for two spherical pins and independent roll. Transform guide targets from their named bogies. Verify residuals at all required pins, guides and limits. |
| Rolling | One [wheel path](../QuantumDynamix.Vehicles/KinematicWheelPath.cs) per mounted wheel. Require complete per-visit rail correspondence, finite positive radius, unspun mount, signed tread direction and alignment. Use that wheel's signed guide travel from its initial location and phase. Missing or misaligned guides refuse required rolling. No slip, normal force or adhesion inference. |

For leading station L convert each search to `TrailingAxleBranch(L − far, L − near)`. Require 0 ≤ near < far, in-domain disjoint brackets in increasing station order and a single crossing per candidate. A 10 m lead and 0–4 m search give [6, 10] m. Preserve authored indices. Reject ambiguity, out-of-domain brackets or branch loss.

Choose exactly one placement per car at Level B. For chord chains the solved trailing station overrides the nominal bogie offset, seeding the next leading station. Guided fits can share already resolved parents. Refuse competing drivers, cyclic dependencies, missing leverage, impossible spacing and general coupled closure. No fitting by stretching a body. `TrainDefinition` and `VehicleAssembly` remain the independent advanced physical descriptions. No automatic physical conversion.

### Operations and motion

```csharp
enum EntryRule { RequireKnownClear, RequireReservationAndClear }
enum ReverseRule { Forbid, AllowOnEnabledEdges }
sealed record ServicePlan(IReadOnlyList<RideStation> Stations,
    IReadOnlyList<TrackDeviceDefinition> Devices, TrackDeviceOverlap Overlap,
    EntryRule Entry, ReverseRule Reverse, IReadOnlyList<RideOperationalEvent> Events);
sealed record DeviceSwitch(string Id, TrackDeviceControl Control);
sealed class MotionPlan {
    static MotionPlan OnPath(RoutePoint start, double signedSpeedMetresPerSecond,
        TrackTravelDirection departure, double otherForceNewtons);
    static MotionPlan Timed(LongitudinalTrajectory timeTrajectory,
        TrackTravelDirection departure);
}
sealed record RunPlan(string RunId, MotionPlan Motion, IReadOnlyList<DeviceSwitch> Controls);
```

```csharp
var drive = new TrackDeviceDefinition("launch", TrackDeviceKind.Launch, 5, 35,
    TrackDeviceDirections.Forward, ramp, TrackDeviceRequest.DeviceAcceleration, 1000);
var motion = MotionPlan.OnPath(new(10), 4, TrackTravelDirection.Forward, 0);
```

**OnPath** uses [PrescribedPathSimulation](../QuantumDynamix.Vehicles/PrescribedPathSimulation.cs) for fixed-offset masses on an open heartline. The path is prescribed. The drive can change speed and arrival times. Require one consistently mapped open coordinate for the full train and active devices, including across contiguous subedges. Require identity route-to-heartline mapping, with the full solver domain covered by the route. Permit reverse motion on it with signed velocity. Reject arbitrary disconnected, reordered or repeated coordinate maps for this solver. Never splice a new dynamics integrator across visits.

**Timed** uses an existing time-domain trajectory with elapsed zero at epoch and its scalar station interpreted as cumulative route coordinate. Map through each directed visit, including repeated edges. Require domain coverage, known monotone pieces and resolved boundary times. Preserve stops and permitted reversals only where established. Devices are evaluated for demand and engagement only, using the same mass and gravity mapping where defined. Never report demand as applied effort or change a prescribed timetable. Reject incompatible active force requests. Use OnPath for the enabled/disabled motion comparison. Keep distance-domain FVD on its existing supported domain.

- One simulated consist per session. Derive fixed `RideRouteGraph` from visits, stations and consist. Use existing station block linkage and minimum dwell. Replay dispatch, reservation, fault and reset through [RideOperations](../QuantumDynamix.Operations/RideOperations.cs). Derive localization from the accepted footprint. Reject contradictory external localization, moving-track and unsupported traffic commands.
- Use edge-local metres for `BlockSection`, route metres for device windows, explicit visit identity for each pass. Repeat a device on another visit by authoring another route interval with its own ID. Shared physical blocks retain identity across visits. Station regions follow their blocks. None requires a spline split.
- Validate one switch per device. Use train-reference engagement, direction masks, time origin, profile domain, sided endpoints and existing force limits. Transport uses TireDrive. ChainLift, CableLift, Launch, MagneticBrake, FrictionBrake, HoldingBrake and Custom retain their kernel meanings. No inferred motor, cable elasticity or brake heating. Preserve direct contributions, coordinate targets and specific-force targets separately.
- Exclusive conflicts reject the trial. SumContributions admits only independent DeviceAcceleration contributions allowed by the existing set, excluding holding brakes. Apply individual limits before the existing sum. Never arbitrate by collection order.
- Check full [footprint](../QuantumDynamix.Operations/GeometryBackedRoute.cs) and positive-length block overlap, including front entry and rear release in either direction. Require known clear of other occupants and conflicts, plus own reservation when selected. Own retained occupancy permits continued presence. Unknown always denies entry. Never create a braking force to enforce a policy.
- Resolve the earliest nominal limit, stop, path end, device/time breakpoint, visit seam, operational event or footprint crossing. Use the existing step's constant-acceleration event relation for OnPath and bounded inversion on verified monotone Timed pieces by proposed bracket bisection. Charge every evaluation to the work limit. Require a resolved crossing under existing trajectory error bounds, stopping at exact hits or adjacent representable times. If the side remains uncertain, refuse the step. Split at reversals first. Reject unisolated crossings or insufficient budget. Do not snap by a new epsilon. At ties sample arriving side, process existing event phases with stable authored order, check departure admission, then evaluate departing controls. Preserve distinct sided events. At rest use the selected departure direction. Reject uncertain departure, forbidden reversal or unauthorized entry before crossing. Halt at the last admissible state, without assigning zero speed to a moving train.

### Preparation, execution and restart

```csharp
sealed record RunProfile(string Id, long Version, EngineeringFidelity Fidelity,
    Vector3d WorldGravityMetresPerSecondSquared, TimePoint Epoch,
    double NominalStepSeconds, int RecordingCapacity, int MaximumEvents);
sealed record ModelDesign(Revisions Revision, RoutePlan Route, Consist Train,
    PlacementPlan Placement, ServicePlan Service, RunProfile Profile);
sealed class EngineeringModel {
    static Outcome<EngineeringModel> Prepare(ModelDesign design, CancellationToken token = default);
    Revisions Revision { get; }
    RunProfile Profile { get; }
    GeometryBackedRoute Route { get; }
    Outcome<EngineeringSession> Start(RunPlan run, CancellationToken token = default);
    Outcome<EngineeringSession> Restore(SessionCheckpoint checkpoint, string newRunId,
        CancellationToken token = default);
}
sealed class EngineeringSession {
    EngineeringFrame Latest { get; }
    bool IsPaused { get; }
    void Pause();
    void Resume();
    AdvanceReport AdvanceTo(TimePoint target, int workLimit, CancellationToken token = default);
    AdvanceReport AdvancePacedThrough(TimePoint target, int workLimit, CancellationToken token = default);
    bool TryRead([NotNullWhen(true)] out EngineeringFrame? frame);
    SessionCheckpoint Capture();
    Outcome<EngineeringSession> Restart(string newRunId, CancellationToken token = default);
}
readonly record struct WorkCounts(long StepAttempts, long EventEvaluations,
    long BoundaryEvaluations, long PlacementEvaluations, long WheelEvaluations);
sealed record AdvanceReport(EngineeringAdvanceResult Clock, Issue? Interruption, WorkCounts Work);
sealed class SessionCheckpoint {
    string SourceRunId { get; }
    Revisions Revision { get; }
    TimePoint Time { get; }
    long NextSequence { get; }
}
```

1. **Prepare** validates geometry, ordered topology, rails, rig, policy, model and profile. Model revision covers every design input. Topology revision covers graph and itinerary. Store ordered track ID/revision pairs per visit. Keep prepared maps owned by the immutable model, keyed by full binding, settings, traversal and guide identity. No process-wide cache. Prepare accepts only explicitly selected Level A or B. Level C returns Unsupported.
2. **Start** freezes controls, validates direction, trajectory, footprint and placement, resolves initial events and returns an epoch frame or a refusal. All runs have independent mutable clocks, replay cursors, recording queues, phases and branch choices. New design means new model. Existing sessions keep their pinned snapshot. No live rebinding.
3. **Advance** adapts [EngineeringSimulationClock](../QuantumDynamix.Operations/EngineeringSimulationClock.cs). Build motion, sided operations, placement, wheels, channels and interval record privately. Validate finite results, budgets, recorder capacity and cancellation before committing a complete step. Publish a single immutable frame reference with its matching accepted state. Never call application code during a trial. A failed trial publishes no events and changes no cursor, phase, branch, time or recorder entry. Earlier accepted steps in the same call survive.
4. **Bound work** by positive per-call work, finite event count, existing solver settings and fixed recorder capacity. Charge attempted steps, event replay including retries, localization evaluations and fit evaluations even on failure. Preflight indivisible kernel work against remaining allowance or refuse it. Keep separate counters for actual solver work. No hidden retry with larger budgets. Check cancellation between bounded calls and inside cancellable kernels. No hard real-time guarantee. Paced operation respects the existing clock's nominal boundaries. Compare at common accepted times with identical partitions.
5. **Concurrency** permits one writer and one recorder reader per session. Serialize capture with acceptance. Pause requests take effect at step boundaries. Read Latest without mutating the session. A second writer is an invalid operation. Capacity zero disables recording. Otherwise drain FIFO with TryRead. Backpressure leaves the pending step unaccepted. Retained frames survive draining. Managed objects require no disposal.
6. **Restore** accepts only checkpoints from this exact prepared model. Store epoch, tick, next sequence, last frame, motion, cumulative travel, controls, ordered event cursor, reservations, dwell, faults, pass, branch seeds, wheel phases, pause and effective profile. Fork with a distinct caller-supplied run ID, preserved source lineage and empty output queue. Restart returns a fresh session at epoch with original inputs. Neither changes the original. No checkpoint file format. Caller guarantees run ID uniqueness across independently created sessions.

```csharp
session.Pause();
var saved = session.Capture();
var fork = ride.Restore(saved, "verification", token);
if (fork.TryGet(out var replay))
{
    replay.Resume();
    var result = replay.AdvancePacedThrough(target, workLimit, token);
    Console.WriteLine(result.Clock.AcceptedTimeSeconds);
}
```

### Accepted results and queries

```csharp
readonly record struct TrackStamp(string TrackId, long Revision);
sealed record Origin(string RunId, string? ParentRunId, Revisions Revision,
    string RouteId, IReadOnlyList<TrackStamp> Visits, RunProfile Profile,
    long Sequence, TimePoint Time, EvaluationSide Side);
sealed record MotionReading(Origin Source, string BodyId, string? SeatId,
    GeometryRoutePosition Location, RigidPose3d WorldPose,
    EngineeringValue<Vector3d> WorldVelocityMetresPerSecond,
    EngineeringValue<Vector3d> WorldAngularVelocityRadiansPerSecond,
    EngineeringValue<Vector3d> WorldAccelerationMetresPerSecondSquared,
    EngineeringValue<Vector3d> WorldAngularAccelerationRadiansPerSecondSquared,
    EngineeringValue<Vector3d> LocalSpecificForceMetresPerSecondSquared);
sealed record WheelReading(Origin Source, string BogieId, string WheelId, KinematicWheelSample Sample);
sealed record GroupReading(Origin Source, EngineeringContactResultant Sample);
sealed record DeviceReading(TrackDeviceSample Sample, bool DemandOnly);
sealed class EngineeringFrame {
    Origin Source { get; }
    TimePoint Time { get; }
    RoutePoint Position { get; }
    GeometryRoutePosition Visit { get; }
    double TravelledMetres { get; }
    double SignedSpeedMetresPerSecond { get; }
    IReadOnlyList<DeviceReading> Devices { get; }
    IReadOnlyList<RideBlockState> Blocks { get; }
    IReadOnlyList<RideEventResult> Operations { get; }
    IReadOnlyList<EngineeringEvent> Events { get; }
    AcceptedStepRecord? Interval { get; }
    Outcome<MotionReading> Chassis(string carId);
    Outcome<MotionReading> Seat(string carId, string seatId);
    Outcome<WheelReading> Wheel(string bogieId, string wheelId);
    Outcome<GroupReading> Resultant(string groupId);
}
```

Time aliases Source.Time. Position follows the train reference. TravelledMetres accumulates absolute progress over monotone intervals, so reversing 3 m after advancing 10 m gives 13 m travelled and +7 m displacement. Each body reports its own reference visit. A seat inherits its carrier's visit, without projecting its world position back to a possibly intersecting track. Pose rotations map local to world. Use right-handed +X forward, +Y left, +Z up on the unbanked example. SensorInCar maps sensor to car including its authored rotation. Positive speed increases route metres. Reversal changes velocity without flipping the physical car.

Use the accepted side and same instant for every derivative. For Level A use [analytic frame rates](../QuantumDynamix.Track/TrackOffsetGeometry.cs). With heartline arc coordinate s, tangent T, frame rotation per metre k, signed speed v and signed acceleration a in that coordinate, world velocity is T v, acceleration is T a + T′ v², angular velocity is k v and angular acceleration is k a + k′ v². Map signs and side through the directed visit before evaluation. Use existing offset derivative algebra and bank derivatives only where defined. For Level B, a fitted pose alone provides no derivative. Admit exact translation on a verified straight constant-frame rigid chain with fixed offsets. For other fits publish only established quantities. No differencing display poses or substituting the reference path's acceleration.

For a rigid seat with world offset r use [PointTelemetry](../QuantumDynamix.Telemetry/PointTelemetry.cs). The proposed conventions are

- v_seat = v_car + ω × r
- a_seat = a_car + α × r + ω × (ω × r)
- f_sensor = R_sensor_to_worldᵀ (a_seat − g_world)

At rest with identity sensor and gravity (0, 0, −9.81) m/s² expect (0, 0, +9.81) m/s². With ω = (0, 0, 2) rad/s, α = 0 and r = (2, 0, 0) m, the added acceleration is (−8, 0, 0) m/s². For 10 m/s around a 20 m level circle the inward term is 5 m/s². A 2 m/s² tangential acceleration is separate. These are analytical checks, not measured SDK results.

Preserve sided events and [interval records](../QuantumDynamix.Telemetry/EngineeringRecords.cs). Interval is absent at epoch. Omit an advanced body entry if its required velocities are absent. Keep its pose on the high-level frame. No zero filling or invented impulse. Read interval impulses in N·s and grouped moments about the declared datum independently of constituent reactions. Unknown ID differs from an unavailable channel. A/B supply no contact load. Keep existing JSON contracts unchanged and test missing/nonfinite mandatory fields. No new interchange schema.

## Application boundaries

| Consumer | SDK exchange and responsibility |
| --- | --- |
| High-level C# scripts | Host validates commands between advances and owns permissions, scheduling and isolation. Read immutable frames or submit a replacement design. No script callback in numerical evaluation. |
| Scene hierarchy and audio | Application maps occurrence IDs to nodes and emitters. Reconcile events by run, sequence, phase and order on replay. Presentation interpolation never feeds accepted state. |
| Zenith.NET and shader core | Renderer owns buffers, camera-relative conversion, shader modules, materials and pipeline lifetime. CPU binary64 remains authoritative. Any future compute path needs matched end-to-end gain, independent parity, deterministic failure behavior and separate approval. |
| PDV Studio and engineering views | Display units, frames, residuals, missing channels, evidence and gaps. Keep preview overlays distinct from recorded intervals. |
| Terrain, infrastructure and reconstruction | Consume revision-pinned geometry and datums. Return proposed edits for validation. No SDK ownership of scenes, terrain databases or project formats. |

Existing advanced extension contracts remain available within their documented domains. New components compose immutable designs. A future external evaluator would need deterministic ordering, explicit work, cancellation, thread and storage ownership, and a failure boundary before admission. No new host or third-party dependency.

## Evidence required after approval

| Claim | Independent check and direct comparison |
| --- | --- |
| Consumer accessibility | Run a standalone net10.0 project with file references to the exact two staged DLLs and adjacent XML only. Build track, rails, route, vehicle, seat, device and block, run both switch states and reject Level C. Match initial state, every accepted boundary, effort, event, pose, channel validity and work against direct execution with identical inputs. |
| Geometry and authoring | Weighted and unweighted edits, sided knots, banking, stationary sections, closed seam, repeated and reverse visits, cancelled and superseded edits, invalidation and old snapshot retention. Compare full rebuild, preview, mixed-domain closure and independent fitted samples. Keep the 50 ms preview p95 objective visible. |
| Motion and operations | Straight, circular, offset and rotated sensors, nonzero angular acceleration, zero speed, reversal, coincident crossings, partial overlap, dwell, conflicting commands, missing reservation and unknown occupancy. Compare signed travel, per-wheel phase and both shared pins. Refuse bad guides, bad spacing, unsupported closure and indeterminate crossings. |
| Session integrity | Same partition offline and paced, different work slices, pause, restart, checkpoint continuation, stale model, queue saturation, cancellation during trials and forced exhaustion. Compare accepted prefix and next successful step including events and seeds. Distinguish lineage changes from numerical drift. |
| Distribution | Fresh Debug and Release, ordinary and extended replay, independent Python verification and archived digests, strict Alpha 1, precompiled Alpha 2/3, examples, additive inventory diff, dependencies, public XML and staged consumer. Check package entries and sources for private material before distribution. No release action. |
| Performance | Before optimizing, retain matched Release fixtures and environment, CPU/runtime/JIT, hashes, repetitions, cold process and warm p50/p95/p99, allocations, generation counts, peak working set, accepted seconds, failures, residuals and evaluation counts. Compare direct vs façade and before vs after with identical accepted coverage. Investigate copies, spans, contiguous loops, prepared maps, GC and JIT. Require parity evidence before SIMD. Keep broad production computation in M6. |

Retain reproducible commands, measured outcomes, failures and scope in one M5 report with updated handbook, XML, roadmap and M6 handoff. Preserve [M4 evidence](M4Completion.md) and [roadmap gates](DevelopmentRoadmap.md). The historical eccentric shared-bogie expectation and strict Alpha 1 fingerprint comparison remain owner decisions. No change to either comparator. Continuous representative Level C coverage remains **0 s in each of six M4 runs**. Frozen certificates do not qualify an evolving trajectory.

## Consolidated decision at review

The owner approved this design with convenience factories, validated builders and clearer public names. The decision covers the two motion modes, scoped Level B derivative availability, bounded monotone crossing rule, explicit device and block policies, sensor axes, revision ownership and extension limits. This authorizes one implementation and qualification effort on the local development branch. It does not authorize changing physical models, tolerances, historical expectations, distribution policy or Git publication. If a case cannot meet its evidence requirements, report the unsupported case and retain the last accepted state.
