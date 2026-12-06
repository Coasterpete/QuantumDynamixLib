# Vehicle mechanics foundation

`QuantumDynamix.Vehicles` is part of the core SDK assembly. A `TrainDefinition`
holds the caller's logical components, physical bodies, named attachments,
connectors, and optional wheel tread mounts. `VehicleAssembly.Initialize`
resolves that definition into a `MultibodySystem`, an initial `MultibodyState`,
and stable ID lookups. The resulting inputs go directly to the existing
multibody and wheel–rail solvers.

## Define a train

- Give each logical component a caller-supplied ID and a role. Car, bogie,
  axle, wheel assembly, and wheel describe logical components. A component may
  refer to a physical body and list IDs of its direct logical members. Two cars
  can both list one bogie. Physical joints come from the connector definitions.
- Define each physical body once, with its mass in kg and full symmetric
  positive-definite COM inertia in kg·m². Include rigidly mounted parts in
  that body's properties. If a wheel spins on its own body, account for its
  mass and inertia there. A common axle can carry multiple treads on one
  rotating body. Each tread mount adds geometry at its attachment frame.
- Supply each attachment's position in metres from its owning body's COM and
  its rotation from attachment axes into body axes. Use a right-handed
  convention. X forward, Y left, Z up is a useful choice for a car. Revolute
  joint frames and crowned tread frames use their own local +X axle.
- Attach a spherical or revolute connector between named frames on distinct
  bodies. A spherical connector permits relative rotation in any direction.
  A revolute connector permits relative rotation about the aligned, directed
  +X axle. The A and B labels specify the sign of relative motion regardless
  of which end the initializer visits first.

IDs use ordinal case-sensitive comparison and are unique within their own
definition category. The caller can use the same string for a logical component
and its associated physical body. The train copies input collections and keeps
their order. On assembly, physical body indices and indices within each joint
kind are assigned in ordinal ID order. Use `GetBodyIndex` and
`GetConnectorIndex` to interpret solver results for that assembly.
`TrainDefinition.GetAttachment` returns a named local frame.
`SampleAttachment` accepts an initial or accepted solver snapshot in the same
body order and returns a world pose and velocities.

## Initialize and check the assembly

Supply a root COM pose in metres, world COM velocity in m/s, and body-frame
angular velocity in rad/s. Supply one initial state per connector. At a
spherical connector specify B's orientation relative to A and the angular
velocity of B relative to A, expressed in A's attachment axes. At a revolute
connector specify a right-hand phase in radians and a relative rate in rad/s.
The phase encodes an orientation modulo a full turn.

For a body pose `(x, R)` and attachment offset `rLocal`, the world offset is
`r = R * rLocal` and the attachment origin is `x + r`. The point velocity is
`vCOM + omegaWorld × r`. The initializer chooses each child COM position and
velocity to make both quantities agree at the connector. It matches the
directed axle and uses the supplied relative rate at revolute connectors.
The existing bilateral solver's constraint assembly checks the result.

The initializer supports one connected body graph with no closed loops. A
definition can express a loop, but this traversal rejects it. It also rejects
invalid IDs, missing or incompatible connector states, or initial errors
outside the supplied solver tolerances. The linear checks use m and m/s.
Revolute checks also use rad and alignment-row rates in 1/s. Large world
coordinates can lose small offsets, and extreme scales can exhaust numerical
precision. Use fixture-specific timestep refinement to assess physical
trajectory and reaction accuracy. For wheel contact, the caller supplies the
placement, explicit smooth stationary rail patches, initial contact clearance
or compression, and loads.

### Representability of world-space states

Alpha 3 accumulates attachment offsets relative to the root position and then
stores each returned COM in world coordinates. It checks the resulting stored
COM differences against the required separations. It also recovers the signed
relative angular motion from the final stored states on common axes and checks
it against the authored rate. These checks complement the bilateral constraint
checks. Failures identify the connector and include a residual in the stated
physical units.

At a world X origin of $10^{16}$ m, opposing 0.5 m attachments require 1 m of
COM separation. A double at that origin has 2 m upward spacing. Supply
simulation positions relative to a local datum for metre-scale work at that
offset. At an axial rate of $2^{54}$ rad/s, a separate 1 rad/s rate is lost
when stored in the same direction. Alpha 3 detects that lost rate, and accepts
nearby exactly representable fixture rates.

## Use from a console application

Create a .NET 10 console project and reference the compiled
`QuantumDynamixLib.dll` as described in the [SDK quick start](../README.md#reference-the-compiled-dll).
Keep `QuantumDynamixLib.xml` beside the referenced DLL for IntelliSense. Each
example below is a complete, independent `Program.cs`. Its dimensions, loads,
and solver controls are synthetic.

### Assemble two cars around a shared bogie

The numeric example puts the bogie COM at the world origin. Its front
attachment starts at world X = 1 m. With all three bodies initially
translating at 2 m/s and no applied loads, that attachment reaches
X = 1.02 m after 0.01 s.

```csharp
using System;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using QuantumDynamix.Vehicles;

static RigidPose3d AlongX(double x) => new(new Vector3d(x, 0, 0), Quaterniond.Identity);

var carMass = new RigidBodyMassProperties(2, Matrix3x3d.Diagonal(2, 3, 4));
var bogieMass = new RigidBodyMassProperties(3, Matrix3x3d.Diagonal(2, 2, 3));
var train = new TrainDefinition("demo",
    [new("front", VehicleComponentKind.Car, "front", ["bogie"]),
     new("rear", VehicleComponentKind.Car, "rear", ["bogie"]),
     new("bogie", VehicleComponentKind.Bogie, "bogie")],
    [new("front", carMass), new("rear", carMass), new("bogie", bogieMass)],
    [new("front-pin", "front", AlongX(-1)), new("bogie-front", "bogie", AlongX(1)),
     new("rear-pin", "rear", AlongX(1)), new("bogie-rear", "bogie", AlongX(-1))],
    [new("front-pivot", VehicleConnectorKind.Spherical, "bogie-front", "front-pin"),
     new("rear-pivot", VehicleConnectorKind.Spherical, "bogie-rear", "rear-pin")]);

var root = new RigidBodyState(RigidPose3d.Identity, new Vector3d(2, 0, 0), Vector3d.Zero);
var vehicle = VehicleAssembly.Initialize(train, "bogie", root,
    [VehicleConnectorInitialState.Spherical("front-pivot", Quaterniond.Identity, Vector3d.Zero),
     VehicleConnectorInitialState.Spherical("rear-pivot", Quaterniond.Identity, Vector3d.Zero)]);
var zeroLoads = new RigidBodyLoads[vehicle.Dynamics.Bodies.Count];
var result = ConstrainedMultibodyIntegrator.Step(vehicle.Dynamics, vehicle.InitialState, 0, 0.01,
    (_, _) => zeroLoads);

VehicleAttachmentSample front = vehicle.SampleAttachment(result.State, "front-pin");
Console.WriteLine($"Front pin X = {front.WorldPose.Position.X:F2} m");
```

### Bind a spinning wheel to a straight rail

The wheel and carrier COMs coincide in this example, and the normal reaction
passes through both. The two masses total 2.5 kg and the prescribed downward
acceleration is 10 m/s². The example starts at zero gap with zero normal
velocity. The one-step rigid normal impulse for a 0.001 s step is 0.025 N·s.
The corresponding step-average vertical force is 25 N.

```csharp
using System;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;

const double radius = 0.2;
var axle = Quaterniond.FromAxisAngle(Vector3d.UnitZ, System.Math.PI / 2);
var carrierMass = new RigidBodyMassProperties(2, Matrix3x3d.Diagonal(2, 3, 4));
var wheelMass = new RigidBodyMassProperties(0.5, Matrix3x3d.Diagonal(0.01, 0.02, 0.02));
var train = new TrainDefinition("wheel demo",
    [new("car", VehicleComponentKind.Car, "carrier", ["wheel"]),
     new("wheel", VehicleComponentKind.Wheel, "wheel")],
    [new("carrier", carrierMass), new("wheel", wheelMass)],
    [new("carrier-bearing", "carrier", new RigidPose3d(Vector3d.Zero, axle)),
     new("wheel-frame", "wheel", RigidPose3d.Identity)],
    [new("bearing", VehicleConnectorKind.Revolute, "carrier-bearing", "wheel-frame")],
    [new("wheel", "wheel-frame", new CrownedWheelTread(radius, 0.05, 0.5))]);
var root = new RigidBodyState(new RigidPose3d(new Vector3d(5, 0, radius), Quaterniond.Identity),
    Vector3d.UnitX, Vector3d.Zero);
var vehicle = VehicleAssembly.Initialize(train, "carrier", root,
    [VehicleConnectorInitialState.Revolute("bearing", 0, 3)]);

var heartline = SplineCurve3d.Clamped(new[] { Vector3d.Zero, new Vector3d(10, 0, 0) }, 1);
var track = new HeartlineTrack(heartline, Vector3d.UnitZ, TrackOffsetProfile.Constant(Vector3d.Zero, 10));
var boundary = SplineCurve3d.Clamped(new[] { new Vector3d(0, -0.1, 0), new Vector3d(0, 0.1, 0) }, 1);
var rail = new RailDefinition("rail", TrackOffsetProfile.Constant(Vector3d.Zero, 10),
    new RailCrossSection(new[] { boundary }), new CustomFunction(0, 10, (_, _) => new ScalarJet(0)));
var validation = new RailValidationSettings(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8);
var rails = new RailGeometry(track, new RailArrangement(new[] { rail }), validation);
var pair = new WheelRailPair("wheel", "flat");
var contact = vehicle.CreateWheelRailContactSystem(rails,
    [new("flat", "rail", 0, 2, 8, 0, 1, RailMaterialSide.PositiveAreaVector)], [pair]);

var loads = vehicle.Dynamics.Bodies
    .Select(body => new RigidBodyLoads(new Vector3d(0, 0, -10 * body.Mass), Vector3d.Zero)).ToArray();
var step = ContactMultibodyIntegrator.Step(contact, vehicle.InitialState, 0, 0.001, (_, _) => loads,
    new ContactSolverSettings(0.05, 0.05, 0.01, 0.01));
Console.WriteLine($"Normal impulse = {step.ContactImpulses[0].NormalImpulse:F3} N*s");
```

For a compliant version of the same fixture, choose an explicit law such
as `new PowerLawNormalContact(2500, 1, 0, 0.04)`. Assign it to the pair
with `CompliantWheelRailContactModel` and step with
`CompliantContactMultibodyIntegrator`. For these loads, zero damping and
the linear law give equilibrium compression `25 N / 2500 N/m = 0.01 m`.
Set the root height to `radius - 0.01` to start in that equilibrium.
These assumptions are particular to the flat, central support example.

See [rigid contact](WheelRailContactFoundation.md),
[compliant contact](CompliantWheelRailContactFoundation.md), and
[revolute joints](RevoluteJointFoundation.md) for solver settings, failure
diagnostics, and the distinction between discrete step-average forces and
instantaneous reactions.
