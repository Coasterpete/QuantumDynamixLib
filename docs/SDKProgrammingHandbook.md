# QuantumDynamixLib

## SDK programming handbook

### Start with a complete engineering run

Use the [standalone consumer](../tools/EngineeringConsumer/Program.cs) with a matched Release pair. From the checkout root in PowerShell, run

```powershell
dotnet run --project tools/EngineeringConsumer -c Release "-p:SdkDirectory=$pwd/artifacts/m6/final/sdk" -- --benchmark
```

The project has two assembly references and no SDK project references. You can copy its project and Program.cs together and pass the absolute directory containing the DLLs and XML. Omit `--benchmark` for the checks alone. The fixture tolerances are numerical regression inputs. Choose settings for your own acceptance criteria.

Import `QuantumDynamix.Engineering`. Start with `TrackDesign.Straight` and `FixedRail`, or supply a continuous spline with a bank profile. In the following excerpt the caller supplies the rail arrangement and geometry settings.

```csharp
var editor = new TrackEditor();
var line = TrackDesign.Straight("line", 100, rails);
var result = editor.Build(line, settings);
if (!result.TryGet(out var track))
{
    Console.WriteLine(result.Failure);
    return;
}
var route = RoutePlan.Forward(track, allowsReverse: true);
var train = Consist.SingleCar("T", 250, 2, new SeatDesign("front", RigidPose3d.Identity));
var builder = new RideBuilder(route, train, profile).AddDevice(drive);
var prepared = builder.Build(new Revisions(1, 1), PlacementPlan.SingleChord(4, 1e-9));
```

The car occurrence is named `car`. Its front pin is at the route reference and its rear pin lies one wheelbase behind it on the straight. A 4 m search behind a 10 m lead brackets the 8 m root. The author must supply a unique crossing and a conservative train footprint. Shared bogies reuse an occurrence ID. For two-pin fits orient attachment +X toward the second pin. The example exercises both placements and computes wheel rotation from its individual guide travel.

Use `TrackEditor.Apply` with the current revision and a strictly newer submission number. Retain the same settings objects to reuse prepared geometry on marker edits. Replacing rails can reuse the heartline. Spline and bank edits rebuild affected geometry. Rebuild the route and model to adopt a new revision. Running sessions keep their snapshot. Use the existing spline and FVD operations below for edits and previews. Only submit independently checked fitted curves.

`MotionPlan.OnPath` integrates fixed-offset masses on an identity-mapped open path. A drive can change the speed. `MotionPlan.Timed` uses a time profile from elapsed zero and reports device demand only. Never add demand to a prescribed acceleration. Route distance increases through ordered visits. Reversing reduces position and increases travelled distance. Stops and device transitions can split a nominal tick. Station dwell and reservations use explicit operating events. Entry denial preserves the accepted prefix and supplies no physical braking model.

Check `AdvanceReport.Clock.Status` and accepted time before reading `Latest`. Drain a positive-capacity recorder with `TryRead` to prevent backpressure. Use a single writer. Capture and restore against the same prepared model with a distinct run ID. The restored session inherits pause state and starts with an empty output queue. Restart returns an independent run from the initial inputs.

#### Session cost and replay

A prepared model can share guides with the same ordered rail sequence. Wheel phase uses signed travel from the original reference. For example, a wheel of radius 0.2 m travelling 2 m along its guide turns 10 rad in magnitude. Axle alignment supplies the sign. A path with default bank and built-in constant offsets can retain one reference integral. Changed references still use their own distances. Rebuild the model for a new track revision.

In a commanded run, each trial starts from the last accepted operations state. Localization precedes commands at that time. The budget still counts the full logical history. With one starting localization, two updates and one reservation at the second update, the third frame has a logical count of four even though its `Operations` contains two entries. Capture and restore preserve this count. Check the interruption and accepted time before retrying.

Run the consumer with `--scale` for the 3 km line and circular revisit checks. The [M6 measurements](M6Implementation.md) separate preparation, accepted steps and checkpoint capture. A nominal integration interval describes simulation time. It cannot guarantee a wall-clock deadline.

Each chassis or seat query returns an `EngineeringResult<MotionReading>`. A successful pose can still have unavailable derivatives. Inspect each channel's validity and reason before accessing its nullable value. Sensor orientation maps local to world. Subtract world gravity before rotating acceleration into the sensor frame. For a radius of 10 m and speed of 4 m/s, angular speed is 0.4 rad/s. An inside seat at 9 m radius experiences 9 × 0.4² = 1.44 m/s² inward. The repeated-visit consumer checks this analytically. See the [M5 report](M5Implementation.md) for the tested domain and open gates.

Use the matching QuantumDynamixLib and QuantumDynamix.Mathematics DLLs from the same SDK distribution. Reference both in a .NET 10 console or application project. Keep the XML API files beside the DLLs for IntelliSense. Each example below is an independent Program.cs. The engineering SDK can be consumed by an application without changing the application’s UI framework or graphics device.

The SDK uses right-handed coordinates and FP64 arithmetic. Spatial positions are in metres. C# example parameters such as speed, angular rate, gravity, and force use the units named by their types and properties. Use local simulation coordinates when an absolute datum falls outside the resolution needed for clearances, attachment offsets, or small motions. For engineering calculations, check status, coverage, and residuals before consuming the result.

### Reference the compiled assemblies

Use this project item group to point a .NET project at the unpacked release. Set SdkBinaries to the directory containing both DLLs. The path is evaluated at build time. The .NET app deploys the DLL copies from its output directory at run time.

    <ItemGroup>
      <Reference Include="QuantumDynamixLib"
                 HintPath="$(SdkBinaries)/QuantumDynamixLib.dll" />
      <Reference Include="QuantumDynamix.Mathematics"
                 HintPath="$(SdkBinaries)/QuantumDynamix.Mathematics.dll" />
    </ItemGroup>

## Numerical solvers

Use a square solve when each row represents an equation and the solution is uniquely determined. Use pivoted QR for a least-squares fit. A successful result includes a solution and residual diagnostics. The backward error is the scaled size of the residual relative to the data and the candidate. It can be small for a sensitive system, so check the reciprocal-condition estimate when interpreting accuracy. For sparse structural systems, verify the reduced stiffness assumptions required by conjugate gradients.

~~~csharp
using QuantumDynamix.Mathematics;

double[,] a = { { 4, 1 }, { 1, 3 } };
LinearSolveResult solved = LinearSolvers.SolvePositiveDefinite(a, [6, 7]);
if (solved.Status != LinearSolveStatus.Success || solved.Solution is null)
    throw new InvalidOperationException(solved.Status.ToString());

Console.WriteLine($"{solved.Solution[0]:F3}, {solved.Solution[1]:F3}");
Console.WriteLine($"Backward error {solved.BackwardError:E3}");
~~~

The solution is (1, 2). The square brackets in [6, 7] create the two elements read as the right-hand side. The matrix and right-hand side must use compatible scales and units. [Numerical solver guide](Alpha3NumericalSolvers.md)

## Windowed force-vector preview

Keep the accepted track while drawing a preview. Inspect the revision, status and coverage before sampling. A newer submission can supersede work in progress. Budget exhaustion can leave only a prefix. First requests and edits that invalidate several regions can exceed 50 ms. Measure through consumption of all requested points and report preparatory work separately. Review the verified fit and its diagnostics before adopting geometry.

Create one `FvdPreviewSession` per editing lineage. Construct a `HeartlineReconstructionRequest` with the current regions, motion and bank inputs. Submit increasing revisions with a window in local heartline metres and a work limit. The SDK owns its checkpoints and uses unchanged inputs to reuse accepted history. A callback shared by multiple results must keep its captures immutable for those results' lifetimes.

```csharp
var submission = new FvdPreviewRequest(revision, request, settings,
    new FvdPreviewWindow(300, 400), workLimit: 100_000_000);
FvdPreviewResult result = previewSession.Submit(submission, cancellationToken);
if (result.Coverage is { } coverage &&
    result.TryEvaluate(coverage.Window.StartMetres, EvaluationSide.Right, out var sample)
        == FvdPreviewQueryStatus.Sampled)
{
    Console.WriteLine(sample.BankedFrame.Position);
}
```

`Current` can retain an earlier revision after a cancelled, invalid or failed submission. A budget-limited result may publish a shorter accepted prefix. Use the result's `Revision`, `Coverage`, and endpoint flags for display and retain the outcome of each query. Use a separate full reconstruction and `FitToTrack` when the workflow needs a forward-verified spline.

### Composed-profile performance fixture

The 600 m fixture has six 100 m regions and 20 m/s forward speed. Each region uses the normalized coordinate `u`, also expressible over five authored seconds. Let `b(u) = 256 u^4 (1-u)^4`. The two transverse inputs are banked **coordinate accelerations** in m/s². Lateral is `4 (2u-1) b(u) + edit b(u)` and vertical is `2 b(u)`. The tangential acceleration is zero. Bank in radians is `beta = 0.15 (2u-1) b(u)`. The unbanked left and up vectors `L` and `U` rotate to `Lb = cos(beta) L + sin(beta) U` and `Ub = -sin(beta) L + cos(beta) U`. In world axes the coordinate acceleration is `a = Lb * aL + Ub * aU`. Reconstruction uses this prescribed acceleration directly. For a specific-force comparison, use world gravity `g = (0, 0, -9.81) m/s²`, form `a - g`, and resolve it in the same banked forward/left/up axes. This transformation accounts for both gravity and bank.

The DLL-only runner edits early, middle and late windows with alternating `edit` values of 0.005 and 0.010 m/s². The 50 ms p95 objective covers request construction, public submission, and materialization of 401 samples per window. The CSV reports reconstruction time separately. For a full verified fit, it reports reconstruction, spline fitting outside the forward verification scopes, independent forward verification, and complete consumer latency. Fit verification timings use the `QuantumDynamix.FVD` activity `VerifyFittedHeartline`. Collect warm counts, failures, work, cumulative managed allocation and process peak working set alongside latency. [DLL-only runner](../tools/BetaQualification/Program.cs)

On the opt-in analytic distance path, recognized built-in constant acceleration uses the existing squared-speed and elapsed-time enclosures. With local distance `h`, the identity `v1² = v0² + 2 a h` yields `dt = 2 h / (v0 + v1)` for positive endpoint speeds. The time preview may reuse the result of the original two zero integrals for a built-in positive-zero acceleration after checking the panel domain, tolerances and available budget. It charges both panels. Authored callbacks and unsupported panels retain the regular quadrature. [Distance primitive](../QuantumDynamix.Track/AffineAccelerationPrimitive.cs) · [Preview work](../QuantumDynamix.Track/TrajectoryWork.cs)

The local Windows x64 run on .NET 10.0.15 compared the staged pair with the prior 779-case development pair. Both completed 100 warm edits per window and domain and returned all 401 samples per edit. Values below are p95 in milliseconds. Earlier comparable runs showed host timing variation, especially for time-authored windows. The 50 ms objective remains open for middle and late windows in this run.

| Authoring domain and window | Reference reconstruction | Candidate reconstruction | Reference consumer ready | Candidate consumer ready |
| --- | ---: | ---: | ---: | ---: |
| Distance, 0–100 m | 264.08 | 35.39 | 267.73 | 35.78 |
| Distance, 300–400 m | 294.16 | 50.88 | 305.59 | 54.34 |
| Distance, 500–600 m | 319.99 | 53.09 | 326.49 | 56.23 |
| Time, 0–100 m | 74.32 | 25.65 | 76.22 | 26.43 |
| Time, 300–400 m | 142.91 | 81.67 | 146.59 | 85.68 |
| Time, 500–600 m | 172.53 | 89.87 | 176.80 | 96.26 |

The late-window maximum managed allocation per warm edit fell from 152.22 MB to 26.28 MB for distance and from 56.99 MB to 29.94 MB for time. Maximum charged work in that window fell from 8,028,374 to 571,958 for distance and remained at 2,584,456 for time. In the four processes, the largest observed working set was 185.94 MB for the reference and 175.49 MB for the candidate.

The separate full 600 m verified-fit measurement is one invocation per pair and domain. Values are milliseconds.

| Domain and SDK | Reconstruction | Fitting | Independent forward verification | Complete consumer |
| --- | ---: | ---: | ---: | ---: |
| Distance, reference | 1,529.79 | 301.40 | 510.77 | 2,341.98 |
| Distance, candidate | 470.39 | 291.32 | 444.96 | 1,206.70 |
| Time, reference | 522.88 | 277.17 | 465.43 | 1,265.50 |
| Time, candidate | 575.54 | 311.28 | 454.20 | 1,341.05 |

The subsequent run used the 802-case DLL pair as the reference. An implicit built-in time edit can now reuse the prepared incoming piece at the edited region boundary when the longitudinal trajectory, banking, axis pins and incoming target still match. The session reevaluates the outgoing side. Revisions using caller-supplied callbacks retain their prior reuse rule. Tests compare all 401 consumer samples with a fresh window, including a mapped boundary with nonzero acceleration. [Time-edit tests](../QuantumDynamix.Tests/HeartlinePreviewTests.cs)

The instrumented 802 baseline counted 21,566 consumer sample calls in the time run, including the fit and verification work. Their inclusive time was 186 ms across the workload. Reconstructing frames and displacement used 4,188 ms inclusive, with 2,035 ms in target evaluations and 1,370 ms in station/motion mapping nested under those calls. The 100 m of repeated upstream integration in each later time window was the first target. The shared displacement panel already reuses node values. The measured data does not support changing its numerical rule or the sample count. [Instrumentation runner](../tools/Alpha3Qualification/profile_engineering.py)

The first matched 600-edit run after the change completed every warm window and sample. Millisecond p95 values are shown below. Distance work was unchanged and distance timing varied on the shared host.

| Domain and window | 802 reference reconstruction | Candidate reconstruction | 802 reference consumer ready | Candidate consumer ready |
| --- | ---: | ---: | ---: | ---: |
| Distance, 0–100 m | 23.25 | 38.30 | 23.55 | 38.74 |
| Distance, 300–400 m | 25.94 | 48.85 | 27.93 | 53.29 |
| Distance, 500–600 m | 48.02 | 62.95 | 51.24 | 67.54 |
| Time, 0–100 m | 36.09 | 34.46 | 37.11 | 35.21 |
| Time, 300–400 m | 90.33 | 47.12 | 96.03 | 52.85 |
| Time, 500–600 m | 94.94 | 58.30 | 98.71 | 62.01 |

The late time window resumed at 500 m instead of 400 m. Its first warm edit's work decreased from 2,584,456 to 1,397,305, and the maximum allocation across warm edits decreased from 29.95 MB to 19.08 MB. The middle window resumed at 300 m instead of 200 m, reducing the first warm edit's work from 2,317,098 to 1,196,070. Both middle and late time windows remain above the 50 ms objective in this run.

Seven warm fits per pair and domain were measured after a cold invocation. These are phase medians in milliseconds. The time consumer measurements overlap substantially, with ranges of 533–1,267 ms for the reference and 537–1,072 ms for the candidate.

| Domain and SDK | Reconstruction | Fitting | Independent forward verification | Complete consumer |
| --- | ---: | ---: | ---: | ---: |
| Distance, 802 reference | 230.64 | 73.38 | 173.21 | 473.97 |
| Distance, candidate | 232.40 | 66.68 | 176.00 | 472.77 |
| Time, 802 reference | 300.58 | 93.91 | 351.41 | 759.58 |
| Time, candidate | 307.11 | 96.52 | 343.39 | 791.97 |

A second run reversed the pair order and completed another 600 warm window edits per pair. The middle and late time consumer p95 values were 52.49 and 61.74 ms, compared with 104.92 and 126.64 ms for the 802 reference. Distance p95 values were 37.20, 62.27 and 63.90 ms, compared with 37.98, 58.65 and 67.37 ms with identical charged work. The middle and late windows in either domain remain above 50 ms in that run.

The matched timing record identifies the measured DLLs by hash. The candidate used here precedes the final frozen Coulomb verification build. Its SDK source checksums match the final staged SDK except for `FrozenCoulombRoot.cs`. [Benchmark artifact provenance](BetaCheckpoint.md#retained-evidence)

The reversed-order fit run repeated seven warm fits per mode. Values are phase medians in milliseconds. Distance full-fit medians differed by less than 2 ms in each run. Time full-fit medians were about 4% higher in the first candidate run and 6% higher in the reversed-order run. The absolute times and phase spread vary with the host, so these results leave a possible small full-fit regression open.

| Domain and SDK | Reconstruction | Fitting | Independent forward verification | Complete consumer |
| --- | ---: | ---: | ---: | ---: |
| Distance, 802 reference | 235.29 | 67.16 | 171.43 | 470.56 |
| Distance, candidate | 233.77 | 67.04 | 177.63 | 472.24 |
| Time, 802 reference | 307.13 | 75.94 | 282.80 | 758.85 |
| Time, candidate | 346.98 | 96.35 | 346.47 | 805.14 |

## Inverse force-vector design and hybrid regions

Inverse reconstruction solves for geometry from a requested rider-local specific force and an initial pose and speed. With rider rotation R mapping local vectors to world coordinates, coordinate acceleration equals gravity plus R times the local specific force. Positive bank uses the right-hand rule about the forward axis. Coordinate acceleration changes speed through its tangential component. Curvature comes from the perpendicular component divided by speed squared.

The inverse solver, prescribed-coordinate-acceleration reconstruction, and forward force evaluator have distinct inputs. In the example below, the 10 m/s² up target cancels world gravity, the 10 m/s² left target bends the path, and longitudinal specific force of zero leaves the speed at 10 m/s. The reconstructed path is a quarter circle of radius 10 m. A hybrid session carries accepted state from region to region and can reuse the preceding prefix when the revision and inputs permit it.

~~~csharp
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

double end = Math.PI / 2;
ScalarTimeline Constant(double value) => new(ProfileDomain.Time,
    [new CustomFunction(0, end, (_, _) => new ScalarJet(value))]);
var forces = new InverseHeartlineProfiles(
    Constant(10), Constant(10), Constant(0));
var request = new InverseHeartlineRequest(forces,
    RigidPose3d.Identity, 10, new(0, 0, -10));
var settings = new InverseHeartlineSettings { MaximumStep = 0.1 };
InverseHeartlineResult inverse =
    InverseHeartlineReconstructor.Reconstruct(request, settings);
if (inverse.Status != InverseHeartlineStatus.Completed)
    throw new InvalidOperationException(inverse.Message);
Console.WriteLine(inverse.Samples[^1].RiderPose.Position);

var session = new HybridHeartlineSession();
var region = HybridHeartlineRegion.ForceAuthored("turn", forces, settings);
var assembly = session.Build(1, [region], new(RigidPose3d.Identity, 10),
    new(0, 0, -10), new HybridHeartlineTolerances());
Console.WriteLine(assembly.Status);
~~~

A completed inverse integration supplies numerical sample states. A fitted track introduces separate fitting and verification error. Honor the reported verification sampling policy and any interval contracts required by callers. At zero speed, distance authoring leaves its forward domain. Treat a reverse traversal as a new initial-value problem with an explicit initial frame. [Inverse FVD and closure guide](Alpha3InverseFvd.md)

## Bounded optimization and track closure

Return equalities as residuals with target zero and inequalities as residuals that may be at most zero. Keep physical tolerances and optional design preferences explicit. The example minimizes the distance from its first parameter to 3 while enforcing that the first and second parameters sum to 4, with the first at most 2. The feasible optimum is (2, 2).

~~~csharp
using QuantumDynamix.Mathematics;

var problem = new NonlinearOptimizationProblem(
    [new(1, 0, 4), new(1, 0, 4)], 1, 1, 1,
    (x, residuals, equalities, inequalities) =>
    {
        residuals[0] = x[0] - 3;
        equalities[0] = x[0] + x[1] - 4;
        inequalities[0] = x[0] - 2;
        return true;
    });
var result = NonlinearOptimizer.Minimize(problem, [[1.0, 1.0]]);
if (!result.IsFeasible || result.Variables is null)
    throw new InvalidOperationException(result.Status.ToString());
Console.WriteLine($"{result.Variables[0]:F4}, {result.Variables[1]:F4}");
~~~

Track closure builds the candidate from adjustable parameters and compares the actual end states. Re-evaluate the position, frame, curvature, and motion residuals and any external hard constraint. A local solver may return a feasible candidate before it converges. A search can also finish with unresolved feasibility. Apply a verified candidate explicitly in your authoring code. [Closure API and independent checks](Alpha3InverseFvd.md)

## Fixed-load and device models

`FixedPassengerLoads.Combine` computes total mass and the center in the original car datum. It rotates each supplied centroidal inertia into car axes and adds the parallel-axis term about the loaded center. Pass a zero passenger inertia for a point mass. Use `ToCenterRelative` for each attachment point when initializing the loaded rigid body.

For `ParameterizedLoads.AerodynamicDrag`, provide a COM-relative application point in body metres and the world-space air velocity and density there. With world body-point velocity `vPoint`, world air velocity `vAir`, density `rho`, drag coefficient `Cd` and reference area `A`, the world force is **`F = -0.5 * rho * Cd * A * |vPoint - vAir| * (vPoint - vAir)`**. Compute the body-point velocity from COM translation plus `omega × arm`, and the COM moment from `arm × F`. The result reports power in the world and air-relative frames. Air-relative drag dissipates energy, while a tailwind can do positive world work on the body.

Use `RollingResistance` with a declared contact normal load and a coefficient curve versus speed. For a rotating wheel, apply the equivalent resisting torque using the effective rolling radius. Apply `BearingResistance` as opposite torques to the wheel and carrier from their signed relative rate. Keep rolling, bearing and contact slip work separately attributed. `TrackDeviceForceLaws` supplies a speed-magnitude magnetic brake, signed force limits, and a finite directional hold at a localized zero-speed event. Existing direct-request devices retain their original force profile behavior. All example parameters are fixture assumptions.

## Custom track devices and Level A motion

ScalarTimeline represents time- or distance-authored quantities. Spline profiles and custom analytic jets can provide values and derivatives. Sided evaluation defines the engagement condition at shared endpoints. When the traversal reverses, use the signed station speed in the chain rule for a distance-based onset. Bind an explicitly prescribed coordinate-acceleration request to a trajectory when authoring motion. When simulating a device, convert its request to force and apply the limit before computing achieved acceleration.

~~~csharp
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Track;

var profile = new ScalarTimeline(ProfileDomain.Distance,
    [new CustomFunction(0, 10, (_, _) => new ScalarJet(2))]);
var drive = new TrackDeviceDefinition("drive", TrackDeviceKind.Launch,
    0, 10, TrackDeviceDirections.Forward, profile,
    TrackDeviceRequest.CoordinateAcceleration, 1_000);
var devices = new TrackDeviceSet([drive]);
var at = new TrackDeviceInput(0, 5, 4, TrackTravelDirection.Forward,
    700, -500, -100);
TrackDeviceResult applied = devices.Evaluate(at);
Console.WriteLine($"Force {applied.AppliedDeviceForceNewtons:F0} N");
Console.WriteLine($"Achieved {applied.AchievedAccelerationMetresPerSecondSquared:F3} m/s²");
~~~

At 700 kg, the request needs 2,000 N to produce the desired 2 m/s² after external loads. The 1,000 N limit yields 400 N net, or about 0.571 m/s². In Level A, PrescribedPathSimulation evaluates the grade at every fixed-offset mass. Its force-held substep reports stops, open-path boundaries and authored device breakpoints. Re-evaluate forces at each event and refine the step where loads vary. [Operations and devices guide](Alpha3OperationsAndDevices.md)

## Train definitions and assembly

A logical car can refer to a bogie also used by another car. Define the bogie’s mass and inertia once and use its physical body ID in attachments and connectors. Attachments are COM-relative poses. The initializer traverses a connected acyclic graph, checks bilateral consistency, and checks the recovered world-state separation and relative angular rates. Use local coordinates if a large datum would erase an attachment offset.

~~~csharp
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using QuantumDynamix.Vehicles;

RigidPose3d AlongX(double x) => new(new(x, 0, 0), Quaterniond.Identity);
var mass = new RigidBodyMassProperties(200, Matrix3x3d.Diagonal(18, 24, 31));
var train = new TrainDefinition("two bodies",
    [new("car", VehicleComponentKind.Car, "body"),
     new("bogie", VehicleComponentKind.Bogie, "bogie")],
    [new("body", mass), new("bogie", mass)],
    [new("car-pin", "body", AlongX(1)), new("bogie-pin", "bogie", AlongX(-1))],
    [new("pin", VehicleConnectorKind.Spherical, "car-pin", "bogie-pin")]);
var root = new RigidBodyState(RigidPose3d.Identity, Vector3d.UnitX, default);
var result = VehicleAssembly.Initialize(train, "body", root,
    [VehicleConnectorInitialState.Spherical("pin", Quaterniond.Identity, default)]);
Console.WriteLine(result.InitialState.Bodies[result.GetBodyIndex("bogie")].Pose.Position);
~~~

The connector puts both attachment origins at X = 1 m. The bogie COM lies at X = 2 m because its local attachment is at X = −1 m. Locate bodies by stable ID each time you use a new assembly. [Shared bogie and assembled wheel examples](VehicleMechanicsFoundation.md)

## Prescribed and articulated path placement

For prescribed articulated positioning, give the trailing axle solve candidate station brackets for the wheelbase chord. The caller establishes the single-crossing condition in each bracket. A saved branch index preserves branch choice across compatible solves. Chain adjacent bodies using the first body’s trailing axle as the next leading axle. For a 2 m wheelbase on the straight, an 8 m leading axle places the trailing axle at 6 m.

~~~csharp
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;

var path = SplineCurve3d.Clamped([Vector3d.Zero, new(10, 0, 0)], 1);
var track = new HeartlineTrack(path, Vector3d.UnitZ,
    TrackOffsetProfile.Constant(default, 10));
var model = new PrescribedPathSimulation(track, [new(-1, 250)],
    new(0, 0, -9.81));
var start = new PrescribedPathState(0, 8, 2, TrackTravelDirection.Forward);
PrescribedPathStep step = model.Step(start, 0.1, otherForceNewtons: -50);
Console.WriteLine($"{step.Status} at {step.State.StationMetres:F3} m");

ArticulatedPlacementResult placement =
    ArticulatedPathPlacement.Place(track, 8, 2, [new(4, 8)], 1e-9);
if (placement.Pose is not ArticulatedAxlePose pose)
    throw new InvalidOperationException(placement.Status.ToString());
Console.WriteLine($"Trailing axle at {pose.TrailingStationMetres:F3} m");
~~~

[Train definition, shared bogie, and assembled wheel examples](VehicleMechanicsFoundation.md)

## Level C stationary-rail contact

Create one wheel body per independent spin degree of freedom and connect it through its bearing. Bind each tread to explicit smooth rail patches. The rigid step reports normal impulse and the accumulated world impulse in N·s. Divide by the actual step duration to compare average loads in N. The endpoint can also include numerical corrections. The compliant path supplies compression and force under its own law. The rigid friction path solves normal, bilateral, and tangential impulses on the same proposed step.

~~~csharp
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

var line = SplineCurve3d.Clamped([Vector3d.Zero, new(10, 0, 0)], 1);
var heart = new HeartlineTrack(line, Vector3d.UnitZ,
    TrackOffsetProfile.Constant(default, 10));
var top = SplineCurve3d.Clamped([new(0, -0.1, 0), new(0, 0.1, 0)], 1);
var rail = new RailDefinition("rail", TrackOffsetProfile.Constant(default, 10),
    new([top]), new CustomFunction(0, 10, (_, _) => new(0)));
var rails = new RailGeometry(heart, new([rail]),
    new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
var axle = Quaterniond.FromAxisAngle(Vector3d.UnitZ, Math.PI / 2);
var system = new WheelRailContactSystem(
    new([new(2, Matrix3x3d.Diagonal(2, 3, 4))], []), rails,
    [new("wheel", 0, new(default, axle), new(0.2, 0.08, 0.4))],
    [new("top", "rail", 0, 1, 9, 0, 1, RailMaterialSide.PositiveAreaVector)],
    [new("wheel", "top")]);
var body = new RigidBodyState(new(new(5, 0, 0.2), Quaterniond.Identity),
    new(0.01, 0, 0), default);
var step = ContactMultibodyIntegrator.StepWithFriction(system, new([body]),
    0, 0.01, (_, _) => [new(new(0, 0, -20), default)],
    new ContactSolverSettings(0.5, 0.2, 0.02, 0.05), new CoulombFrictionSettings(0.5));
Console.WriteLine(step.ContactImpulses[0].AverageForce);
~~~

This example uses one wheel on a flat stationary patch. The 20 N downward force produces 0.2 N·s of normal impulse over the 0.01 s step. A tangential impulse opposes the initial slip and spins the wheel. Refine the step and inspect the contact diagnostics for the configuration being studied.

Use `CertifyCoulombImpulse` to check the frozen impulse problem at a supplied pose. `ProvenUniqueMotion` establishes one exact velocity for the supplied rows. `BoundedMotion` carries a verified witness and maximum linear and angular velocity deviations that include publication rounding. A verified sliding root can be irrational and is enclosed outward. `MateriallyNonuniqueMotion` reports two verified solutions with motion separated beyond tolerance. The whole-system linear contact impulse is optional and has a separate bound. The call reports indeterminate individual reactions only where supported by evidence. On an unresolved or materially nonunique result, retain the accepted pose and velocity. A time-advancing caller also needs conservative coverage of candidate contacts and event order throughout the interval. [Certificate and limits](BetaLevelCVerification.md#approved-frozen-coulomb-certificate)

## Axial suspension

~~~csharp
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;

var damper = new AxialSuspension(Vector3d.UnitY, Vector3d.UnitY,
    restLengthMetres: 1, stiffnessNewtonsPerMetre: 10,
    dampingNewtonSecondsPerMetre: 2, minimumLengthMetres: 0.5,
    maximumLengthMetres: 3);
var a = new RigidBodyState(RigidPose3d.Identity, default, default);
var b = new RigidBodyState(new(new(2, 0, 0), Quaterniond.Identity),
    Vector3d.UnitX, default);
AxialSuspensionSample spring = damper.Evaluate(a, b);
Console.WriteLine($"{spring.LoadOnA.Force.X:F1} N toward B");
Console.WriteLine($"{spring.DissipatedPowerWatts:F1} W dissipated");
~~~

The spring produces 10 N from one metre of extension. A relative speed of 1 m/s adds 2 N and dissipates 2 W. Evaluate loads with matching body states at the solver’s requested time. Use timestep refinement and check contact work, coverage and load diagnostics for the actual fixture. [Stationary rail contact example](WheelRailContactExamples.md) · [Compliant contact guide](CompliantWheelRailContactFoundation.md)

## Passenger telemetry

Angular acceleration and centripetal acceleration change the force experienced by an offset seat. Relative point motion also changes the translational acceleration through the Coriolis term. Evaluate accepted state and accepted derivatives at the same time. Gravity is subtracted in world axes, then the result is projected into the seat axes. The local rate of specific force also includes rotation of those axes.

~~~csharp
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using QuantumDynamix.Telemetry;

var carrier = new RigidBodyState(RigidPose3d.Identity, default, new(0, 0, 2));
var derivative = new RigidBodyDerivative(default, default, default, default);
var seat = new PointMotionInBody(new(new(2, 0, 0), Quaterniond.Identity));
PointTelemetrySample sample = PointTelemetry.Evaluate(carrier, derivative,
    seat, new(0, 0, -10), new(0, 12));
Console.WriteLine(sample.LocalSpecificForce);

TelemetryCriterionSample[] loads = [new(0, 0), new(2, 4), new(6, 0)];
TelemetryExposure exposure = TelemetryExposureAnalysis.Measure(loads, 2);
Console.WriteLine($"{exposure.DurationAtOrAboveSeconds:F2} s");
~~~

Local acceleration from the rotation is −8 m/s² on X. The sample includes +10 m/s² of vertical specific force. The interpolated exposure spans t = 1 s through t = 4 s. Keep chronological order even when a shuttle revisits a station. Choose scalar criteria and interpolation explicitly and split data gaps into separate observation intervals.

## Continuous clearance

Provide continuous envelope motion or an independent bound on the departure from the supplied approximation. The example tests a moving sphere against a fixed sphere. The endpoints alone are clear. The interval contains a definite overlap at the midpoint. With boxes, enclosing and contained spheres account for arbitrary rotation. If those bounds cannot decide the outcome, use the reported coverage and ambiguity to request better geometric bounds.

~~~csharp
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;

var sphere = ClearanceEnvelope.Sphere(0.25);
var car = new ClearanceMotion("car", sphere,
    [new(0, new(-2, 0, 0), 0), new(2, new(2, 0, 0), 4)]);
var pier = new ClearanceMotion("pier", sphere,
    [new(0, Vector3d.Zero), new(2, Vector3d.Zero)]);
DynamicClearanceResult result = DynamicClearance.Screen(car, pier,
    new(0, 2), new ClearanceSettings(0.05, 0, 1e-8), 1e-6);
Console.WriteLine($"{result.Status} at {result.Witness?.TimeSeconds:F2} s");
~~~

The continuous result concerns the supplied shape and motion model. Use conservative physical sweep bounds before making claims about clearances to a real track envelope. The broad-phase index accepts caller-owned destination buffers and reports when more IDs exist than fit in the buffer.

## Independent clock and accepted records

`EngineeringSimulationClock<TState>` takes an immutable model checkpoint and a deterministic step function. The model localizes physical and scheduled events and returns an `AcceptedStepRecord` or an unresolved result. Use `AdvanceTo` for an explicit terminal simulation time. For display pacing, convert elapsed wall time to a simulation horizon and pass it to `AdvancePacedThrough`, which advances complete nominal intervals. Different presentation cadences then preserve the numerical step sequence. `Pause` and `Resume` retain accepted model state and its pending inputs. A recording buffer at capacity reports `RecordingBackpressure` before running another trial. Keep each dequeued batch until the external recorder confirms its write. A presentation consumer can read `Latest` independently and skip intermediate batches.

`EngineeringSnapshot` and `EngineeringEvent` are typed, immutable data for live consumers. `EngineeringRecordJson` is an optional versioned JSON Lines interchange. Record the header with the model and solver IDs and datum. Write one accepted step per line. `Valid` zero and `Unavailable`, `Unresolved`, or `Indeterminate` are distinct. Point snapshots use post-event values. A contact force at a point in time and a step-average force in newtons have separate fields. An impulse in newton-seconds spans its step's `(start, end]` interval. Preserve events as discrete boundaries when displaying or resampling. [Engineering records](../QuantumDynamix.Telemetry/EngineeringRecords.cs)

`AcceptedStepRecord.ContactResultants` carries interval resultants for groups defined in the run's model metadata. Linear impulse, angular impulse about the declared world datum, and average force each have their own validity. A verified whole-train resultant can appear alongside `Indeterminate` individual wheel reactions. Keep unavailable angular impulse or force channels unset. Older accepted-step JSON with no group resultants reads as an empty list. [Record contract](../QuantumDynamix.Telemetry/EngineeringRecords.cs)

## Ride operations

Bind each physical `RideEdge` to a `DirectedTrackGeometry` and a heartline interval on a geometry revision. Use `RailJunction.Validate` with explicit rail correspondence and material sides at a fixed seam. `ValidateDock` also checks the accepted assembly pose and settled lock. `GeometryBackedRoute.Locate` returns the visit, directed metres, and original heartline station. `Footprint` maps a train's rear and front to the physical-edge intervals consumed by ride operations. At a seam, use `EvaluationSide.Left` for the incoming visit and `Right` for the outgoing one. Use `CreateSpineDistanceMap` and `CreateRailDistanceMap` on `RailGeometry` for the separate spine and rail arc lengths.

A ride graph uses directed traversals of edge geometry. Store a train as its physical occupied spans, which can cover several edges. Use timestamp and order together as an event identity. Replay provides route reservations, block occupancy, dispatch history, and explicit outcomes for conflicts and unknown occupancy. Docking requirements govern connections across a moving-track assembly.

~~~csharp
using QuantumDynamix.Operations;

var edge = new RideEdge("run", "A", "B", 10, [new("run-block", 0, 10)]);
var graph = new RideRouteGraph([edge], [new("course", [new("run")])],
    [], [new("train", 20)]);
RideOperationalEvent[] events =
[
    new RideLocalizationEvent(0, 0, "train",
        new RideTrainLocation([new(new("run"), 2, 5)])),
    new RideReservationEvent(0, 1, "train", "course")
];
RideReplayResult replay = RideOperations.Replay(graph, events);
Console.WriteLine(replay.Blocks[0].Occupancy);
Console.WriteLine(replay.Events[^1].Status);
~~~

Use RideTrackMotion to carry accepted prescribed vehicle kinematics on a supplied moving assembly. This includes its rotation and translational motion. The operation replay graph represents deterministically ordered simulation events. [Ride operations and moving assembly guide](Alpha3OperationsAndDevices.md)

## Support geometry and preliminary structures

SupportSectionSweep creates an open wall mesh from fixed endpoints, a section profile, and positive taper scales. Reuse TrackProfiles or supply a local YZ spline. A support endpoint can come from a rail section datum or from an authored foundation point. The continuous conservative box is suitable for finding candidate interference pairs. The structural model separately takes loads, material properties, restraints, releases, and section properties.

~~~csharp
using QuantumDynamix.Math;
using QuantumDynamix.Supports;

var model = new StructuralModel(
    [new("base", Vector3d.Zero, StructuralDofs.All),
     new("tip", new(2, 0, 0), StructuralDofs.Y | StructuralDofs.Z)],
    [new("bar", "base", "tip", StructuralMemberKind.AxialTruss,
        new(200e9, 80e9), new(0.01))]);
var load = new StructuralLoadCase("tip load",
    [new("tip", new(1_500, 0, 0), default)]);
var result = StructuralAnalysis.Solve(model, [new(load)]);
if (result.Status != StructuralAnalysisStatus.Solved)
    throw new InvalidOperationException(result.Status.ToString());
Console.WriteLine($"Tip displacement {result.Nodes[1].TranslationMetres.X:E3} m");
Console.WriteLine($"Support reaction {result.Nodes[0].ReactionForceNewtons.X:F0} N");
~~~

For a straight axial bar with constant area A and Young’s modulus E, the displacement is FL/(EA). This case gives 1.5 µm and a reaction of −1,500 N. A computed structure’s assumptions are small displacements, linear elastic material, and the stated beam and joint idealizations. Use the diagnostic status and equilibrium residuals along with independent checks. [Structural analysis guide](Alpha3StructuralAnalysis.md)

## Compute, diagnostics, and resource ownership

Use the FP64 CPU implementation for authoritative engineering output. Numerical types expose status, residuals, work counts, and supported bounds. Cancellation and work exhaustion can leave a previous accepted revision available, while newer results carry their own revision and coverage. When callbacks supply geometry, loads, or criteria, they must follow the callback’s units, sided limits, and thread-safety contract. Use the output spans supplied by the SDK only for the duration of the call.

The comparative GPU programs live under tools and have a separate runtime inventory. Consult the measured workload and precision before interpreting crossover points. Rendering and GPU resource integration for the desktop app belong to the application. [Benchmarks and reproducibility](Alpha3Qualification.md)


## Mathematical functions and engineering profiles

The mathematics assembly owns FP64 evaluation, analytic derivatives, and conservative enclosures. Use `MathFunction` with only QuantumDynamix.Mathematics.dll. Use `EasingFunction`, `RiseHoldFallEnvelope`, `CustomFunction`, and `ScalarFunctions` when binding the same mathematics to engineering profiles in QuantumDynamixLib.dll.

### Function families

A normalized transition runs from zero to one on [0, 1]. Its interior values can leave that interval. An envelope rises from zero and returns to zero. General scalar functions use the caller's finite domain. A Step takes its after-value at its breakpoint. The two sided limits are available separately. A jump has no two-sided derivative.

The stable easing identifiers in both assemblies are Linear 0, Quadratic 1, Cubic 2, Quartic 3, Quintic 4, Sine 5, Cosine 6, Plateau 7, Custom 8, Exponential 9, Circular 10, Back 11, Elastic 12, Bounce 13, CubicSmoothstep 14, QuinticSmootherstep 15, and SmoothShoulder 16.

For a base incoming branch f(u), Out is 1 - f(1 - u). InOut is f(2u)/2 through the midpoint and 1 - f(2 - 2u)/2 afterward. Sine and Cosine keep their separate legacy identifiers and share 1 - cos(pi*u/2). The powers use u to the first through fifth powers. The three independently selectable endpoint-flat presets use the same full-interval curve for each direction.

    S3(u) = u^2 * (3 - 2u)
    S5(u) = u^3 * (10 - 15u + 6u^2)
    S7(u) = u^4 * (35 - 84u + 70u^2 - 20u^3)

Respectively one, two, and three derivatives vanish at both ends. Plateau uses S7 shoulders to connect zero to an intermediate hold value and then to one. Its defaults are hold start 0.25, hold end 0.75, and hold value 0.5. Rise-Hold-Fall uses S7 to reach one at the rise end and return to zero after the fall start. Its defaults are 0.25 and 0.75.

### Exponential, Circular, Back, Elastic, and Bounce

Exponential In is (exp(k*u) - 1)/(exp(k) - 1). At k = 0 it is linear. The default k = 10 ln(2), approximately 6.931471805599453. The supported range is [0, 64]. The derivative of order n from one through three is k^n exp(k*u)/(exp(k) - 1) on the In branch. The evaluator uses a stable exponential difference near zero. Both endpoint values follow continuously from the formula.

Circular In is 1 - sqrt((1 - u)*(1 + u)). It is evaluated as u^2/(1 + r) with r = sqrt((1 - u)*(1 + u)). Its first three derivatives are u/r, 1/r^3, and 3u/r^5. At r = 0 the value remains finite and the derivative order is zero. Close to that endpoint, overflow can shorten the finite derivative prefix.

Back In is u^2*((1 + b)*u - b). The default b is 1.70158 and its supported range is [0, 64]. InOut multiplies b by 1.525 inside its two branches. For b > 0 the In branch has an undershoot at u = 2b/(3*(1 + b)). The Out branch reflects that undershoot into overshoot.

    ElasticOut(u) = (1 - exp(-d*u)*cos(w*u)) / D
    w = 2*pi/p
    D = 1 - exp(-d)*cos(w)

Elastic defaults to damping d = 10 ln(2) and period p = 0.3. Each ranges from 1/64 to 64. Period is measured within the normalized branch. InOut evaluates each branch over half the caller's interval, so a branch period p corresponds to p/2 of the whole interval. The parameterized Elastic factory defaults to Out. The generic preset constructor retains its In default. The derivatives are obtained by differentiating the damped cosine. For example, Out slope is exp(-d*u)*(d*cos(w*u) + w*sin(w*u))/D. Elastic may overshoot and has a finite nonzero slope at some joins with a hold.

Bounce is defined from the Out branch. In each panel, value is (121/16)*(u - center)^2 + floor. The panel boundaries are 0, 4/11, 8/11, 10/11, 1. The centers are 0, 6/11, 9/11, 21/22. The floors are 0, 3/4, 15/16, 63/64. The local slope is (121/8)*(u - center), the second derivative is 121/8, and the third derivative is zero. The intermediate joins share a value of one and have different sided slopes. Bounce has fixed coefficients.

Easings.net supplies the conventional shape reference. Its Exponential and Elastic presets use special endpoint cases with different interior normalization. The SDK's continuous normalization changes interior values and endpoint limits. Elastic also uses the same configurable branch period in every direction. Use the SDK formulas above when reproducing stored engineering profiles. The reference is available at https://easings.net/.

### Polynomials, Hermite constraints, and composition

Polynomial coefficients are supplied in ascending powers of x - minimum. Cubic Hermite constrains endpoint values and slopes. Quintic Hermite additionally constrains both endpoint second derivatives. Derivatives supplied to the Hermite factories use the caller's argument units. If h is the domain width, normalized endpoint slopes are h*v and normalized second derivatives are h^2*a.

For cubic Hermite let y0 and y1 be endpoint values, s0 and s1 the normalized slopes, and delta = y1 - y0. Its coefficients are y0, s0, 3*delta - 2*s0 - s1, and -2*delta + s0 + s1. For quintic use coefficient a0/2 in degree two. Let P, V and A be the residual endpoint value, slope, and second derivative after the degree-two part. The remaining three coefficients are 10P - 4V + A/2, -15P + 7V - A, and 6P - 3V + A/2. Inputs that cannot yield finite coefficients are rejected.

For y = offset + scale*f(u) and a linear map u(x), derivative order n multiplies f's derivative by scale*(du/dx)^n. Reversal exchanges Left and Right and changes the sign of odd orders. The point value follows the source point under reversal. Numeric remapping rejects intervals that merge published source breakpoints. Use the explicit sides to inspect a join or step.

    (f(g))'   = f' g'
    (f(g))''  = f'' (g')^2 + f' g''
    (f(g))''' = f''' (g')^3 + 3 f'' g' g'' + f' g'''

Composition preserves the outer domain. It resolves breakpoint crossings on supported monotone partitions, including separate crossings of nonmonotone inner functions. A touch approaches the same side from both directions. A plateau at the outer breakpoint uses the outer point value throughout the plateau. For a caller-defined inner function or unsupported partition, provide complete CompositionContact certificates. They state which side the inner function approaches or whether it remains on the breakpoint. The resolver checks coordinate consistency. The caller certifies every contact and interval approach. Missing or unresolved contacts require explicit data.

### Reading derivatives and engineering bounds

ScalarJet and MathJet report a finite value plus the available prefix of analytic derivatives through order three. Read DerivativeOrder before using an optional derivative. A singularity, a discontinuity, an unrepresentable derivative, or an unavailable derivative from a callback can shorten that prefix. Composition only uses derivative information supported by the available analytic inputs and known local behavior.

FunctionDiagnostics.Continuity compares the point value and sided limits at interior breakpoints. Use absolute tolerances in the units of each order. Minus one denotes a value discontinuity. A lower reported order can also mean that a derivative needed for comparison is unavailable. Enclose yields a conservative value range for supported shapes. A range diagnostic can establish containment, report a violating coordinate and side, or report Unresolved. The latter includes opaque callbacks and enclosures too wide to prove containment.

Time-authored profiles use seconds and distance-authored profiles use metres. Use ProfileKinematics.ToTimeDerivatives with the solved station rate, acceleration, and jerk for a time jet derived from a spatial profile. A bounded value does not establish acceptable acceleration, jerk, braking limits, or speed. Validate the continuity and derivative orders needed by the selected solver and supply conservative range data for opaque acceleration functions. An achieved track-device acceleration follows the force limits and other loads. It can differ from the requested profile that drives a prescribed trajectory.

## Compilable mathematical function examples

### Prescribe a launch ramp and inspect onset

~~~csharp
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

var shape = new EasingFunction(EasingKind.SmoothShoulder);
var ramp = FunctionSegment.Transition(0, 2, 0, 4, shape);
var profile = new ScalarTimeline(ProfileDomain.Time, [ramp]);
ScalarJet a = profile.EvaluateAtTime(21, 20);
Console.WriteLine($"Request {a.Value:F3} m/s²");
Console.WriteLine($"Onset {a.FirstDerivative:F3} m/s³");
~~~

The ramp requests 2 m/s² at one second into its local interval. Its first derivative is 4.375 m/s³. A force-limited device can achieve a different acceleration.

### Inspect both sides of a composed breakpoint

~~~csharp
using QuantumDynamix.Mathematics;

MathFunction step = MathFunction.Step(0, 1, 0.5, 2, 5);
MathFunction input = MathFunction.Polynomial(0, 1, [0.6875, -1, 1]);
MathFunction curve = MathFunction.Compose(step, input);
foreach (double x in curve.Breakpoints)
{
    double left = curve.Evaluate(x, MathEvaluationSide.Left).Value;
    double right = curve.Evaluate(x, MathEvaluationSide.Right).Value;
    Console.WriteLine($"{x:F2}  left {left:F1}  right {right:F1}");
}
~~~

The first crossing at 0.25 goes from 5 to 2. The second crossing at 0.75 goes from 2 to 5. This example needs only QuantumDynamix.Mathematics.dll.
