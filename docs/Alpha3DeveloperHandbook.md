# QuantumDynamixLib Alpha 3

## SDK programming handbook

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

## Ride operations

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
