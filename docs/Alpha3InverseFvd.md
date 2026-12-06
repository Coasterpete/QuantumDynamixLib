# Inverse force-vector design and hybrid regions

`HeartlineForceEvaluator` returns forces for a supplied track and motion.
`HeartlineReconstructor` integrates prescribed coordinate acceleration.
`InverseHeartlineReconstructor` integrates rider-experienced specific force and an independent bank or roll profile.
`HybridHeartlineOptimizer` adjusts caller-selected parameters and measures the resulting physical endpoint and constraint residuals.

## Profiles, frames, and integration

Inverse profiles share the exact same authored endpoints and use `ProfileDomain.Time` in seconds or `ProfileDomain.Distance` in heartline metres. Supply lateral and vertical specific force in m/s² and either longitudinal specific force or tangential coordinate acceleration. With both present, integration follows specific force and checks the redundant tangential prescription at accepted sided samples and held-out midpoints. The consistency check is sampled. Use declared breakpoints and a maximum step appropriate to the variation in each profile.

Let `R` map the rider's forward-left-up axes into world axes, `T = R * UnitX`, `v` be forward speed, and `g` be constant world gravity. The coordinate acceleration is `a = g + R * f`, where `f` is local specific force. Integrate `dp/dt = v*T`, `dv/dt = dot(T,a)`, and rotate the frame with world angular velocity `cross(T,a)/v + rollRate*T`. In distance authoring `d(v²)/ds = 2*dot(T,a)` and `dt/ds = 1/v`. Bank is measured relative to the rotation-minimizing frame. A bank profile supplies its time derivative through the chain rule. A roll-rate profile uses rad/s in either domain. The supplied initial pose is already banked. If a bank timeline is supplied, it sets the initial bank value. Otherwise the request's `InitialBankRadians` supplies that value.

Adaptive RK4 compares a complete trial step with two half steps. A per-step angular-motion check limits the numerical rotation traversed by a trial. The integrator measures local error and checks world-coordinate recovery after accumulating position relative to the initial origin. It returns an explicit `ForwardSpeedLimit` with the last accepted positive-speed sample and unresolved trial coordinate. The configured positive speed floor precedes the physical zero-speed crossing. Use another traversal with an explicitly initialized forward frame and positive speed for a subsequent reverse direction. `MaximumEvaluations` counts calls to evaluate the profile set. Cancellation is checked between those calls. A custom profile can only be interrupted when it returns control.

The inverse result reports world jerk separately from the derivative of specific-force components in rider coordinates. With constant gravity, world jerk is `R * localForceDerivative + omegaWorld × (a - g)`. Derivative outputs are optional when the supplied functions lack the needed derivatives. Sided samples at authored breakpoints preserve both limits when they differ. The model describes an ideal point on the rider heartline.

## Fit and verify a 100 m arc

Reference `QuantumDynamixLib.dll` in a .NET 10 console application and deploy its matching `QuantumDynamix.Mathematics.dll`. Use both references when calling numerical optimization types. Put the XML files alongside their DLLs for IntelliSense.

```csharp
using System;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Timelines;

const double length = 100;
const double speed = 10;
double radius = 2 * length / System.Math.PI;
var gravity = new Vector3d(0, 0, -10);

static ScalarTimeline Constant(double value) =>
    new(ProfileDomain.Distance, [FunctionSegment.Transition(0, length, value, value)]);

var profiles = new InverseHeartlineProfiles(
    lateralSpecificForce: Constant(speed * speed / radius),
    verticalSpecificForce: Constant(10),
    longitudinalSpecificForce: Constant(0));

var request = new InverseHeartlineRequest(profiles, RigidPose3d.Identity, speed, gravity);
var inverse = InverseHeartlineReconstructor.Reconstruct(request, new() { MaximumStep = 2.5 });
var fitted = InverseHeartlineSpline.Fit(inverse, gravity, new());
if (fitted.Track is null)
{
    throw new InvalidOperationException($"{inverse.Status}, {fitted.Status}. {fitted.Message}");
}

Console.WriteLine($"Length {fitted.Track.HeartlineStations.Length:F6} m");
Console.WriteLine($"Traversal time {inverse.Samples[^1].ElapsedSeconds:F6} s");
Console.WriteLine($"Verified samples {fitted.Errors!.Value.VerifiedSamples}");
```

The expected fitted length is 100 m and traversal time is 10 s. Each quintic Hermite span matches the integrated positions, tangents, and curvature vectors at accepted integration endpoints. The spline guarantees C1 joins and uses sided jets for second and higher derivatives at its knots. Bank is interpolated by angle and station derivative, then mapped to the fitted curve's measured arc length. The forward evaluator checks the resulting position, orientation, curvature, speed, roll rate, specific force, and station drift at endpoints and the held-out integration midpoints. Those errors describe measured samples. Continuous clearance requires an independently conservative geometry and motion bound.

## Hybrid reconstruction and optimization

`HybridHeartlineRegion.ForceAuthored` derives the region from inverse profiles starting at the preceding exit. `GeometryAuthored` uses a fixed world-space `HeartlineTrack` and a positive station-domain `LongitudinalTrajectory` from the supplied entrance speed. `ConstraintAuthored` calls a deterministic resolver with the current entrance and expects a verified force or geometry candidate. A null result reports an unresolved constraint. The hybrid session independently compares the two sided states at each region join. Use `HybridHeartlineTolerances` to set position, frame, curvature, speed, unwrapped bank, roll rate, acceleration, and rider force limits. Set a force-onset tolerance to require this derivative on both sides.

`HybridHeartlineSession.Build` accepts increasing revision IDs. Identical immutable region instances can reuse a preceding accepted prefix with identical settings, gravity and initial state. The complete downstream suffix is rebuilt from the first changed region. A failed or superseded revision leaves the previous accepted snapshot available in `Current`. Replace a region definition when a callback's captured inputs change. Callbacks are invoked outside the session lock and must be deterministic and safe under concurrent builds.

Pass a bounded candidate factory and ordered starting vectors to `HybridHeartlineOptimizer.Optimize`. The default objective measures distance from the first parameter vector in the supplied parameter scales. Callers can supply additional weighted residuals and hard equalities and inequalities. A terminal target gives endpoint matching. Omitting it gives circuit closure against the candidate's first region entry. The solver constrains the measured physical mismatch. The optimizer then rebuilds the candidate independently and remeasures the applicable endpoint. Additional hard constraints require an independent verifier. The optimizer reports solver termination and physical feasibility separately. Applying any candidate to a design is a caller operation.

This separate console example adjusts the duration of three equal-curvature regions. Its synthetic circuit has a 10 m radius, no gravity, and a speed of 5 m/s. The feasible result is near 4.189 s per region, with the default optimization objective preferring the original duration where the seam remains within tolerance.

```csharp
using System;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;

const double speed = 5;
const double lateralForce = 2.5;

static HybridHeartlineRegion Region(string id, double duration)
{
    ScalarTimeline Constant(double force) => new(ProfileDomain.Time,
        [FunctionSegment.Transition(0, duration, force, force)]);

    var targets = new InverseHeartlineProfiles(Constant(lateralForce), Constant(0), Constant(0));
    return HybridHeartlineRegion.ForceAuthored(id, targets, new() { MaximumStep = 0.2 });
}

var start = new HybridHeartlineStart(RigidPose3d.Identity, speed);
var result = HybridHeartlineOptimizer.Optimize((parameters, _) =>
    [Region("entry", parameters[0]), Region("middle", parameters[0]), Region("exit", parameters[0])],
    variables: [new OptimizationVariable(0.01, 4.16, 4.22)],
    startingPoints: [[4.172], [4.209]],
    initial: start, worldGravity: Vector3d.Zero, tolerances: new(),
    options: new NonlinearOptimizationOptions { MaximumEvaluations = 250 });

if (result.IsFeasible)
{
    Console.WriteLine($"Region duration {result.Optimization.Variables![0]:F6} s");
    Console.WriteLine($"Position gap {result.Endpoint!.Value.PositionMetres:F6} m");
}
else
{
    Console.WriteLine($"Solver status {result.Optimization.Status}");
}
```

## Forward station acceleration fast path

Set `DistanceTrajectorySettings.UseAnalyticAccelerationPrimitives = true` to enable bounded closed forms for mapped built-in constant and affine acceleration pieces with reject boundaries. The default path preserves the existing nested quadrature results. For local distance `h`, `v²` changes by `h * (2*a0 + slope*h)`. For constant acceleration, the elapsed increment is `2*h/(v0 + v1)`, which avoids cancellation when the two speeds are close. The affine path still integrates inverse speed with adaptive quadrature. The calculation encloses the primitive using outward-rounded arithmetic, charges the work budget and uses quadrature if the enclosure or shape is unsupported. Opaque profiles and caller-supplied acceleration bounds continue through the reference path, including range observations. Both paths use the existing positive-speed and error-budget checks.

## Windows x64 performance record

These runs used the Release .NET 10 SDK on an i7-14700KF and a process restricted to one logical processor. Each workload had one cold run and 30 warm runs. The table reports the warm median and nearest-rank p95, current-thread allocations on the first warm run, and peak process working set. Decimal MB are used for both byte measurements. The SDK's existing varied-curvature prepared preview is a separate workload.

| Workload | Cold ms | Warm p50 / p95 ms | Allocated MB | Peak working set MB |
| --- | ---: | ---: | ---: | ---: |
| 600 m constant acceleration, reference | 41.400 | 32.710 / 35.903 | 18.744 | 51.667 |
| 600 m constant acceleration, analytic | 10.184 | 5.369 / 8.798 | 1.475 | 51.536 |
| 600 m affine acceleration, reference | 57.365 | 50.213 / 52.575 | 18.744 | 51.757 |
| 600 m affine acceleration, analytic | 12.615 | 7.016 / 8.306 | 2.490 | 51.589 |
| 100 m inverse arc and fit | 107.587 | 1.417 / 1.667 | 0.299 | 44.130 |
| Three-region adjustable circuit and seam verification | 96.862 | 14.287 / 17.848 | 9.351 | 52.838 |

The trajectory rows are 4,096 queries per run from 20 m/s, using +0.2 m/s² constant acceleration or an affine rise from +0.05 to +0.35 m/s². Aggregate checksums matched in both modes. The affine analytic error against an independent closed-form solution reached 3.55e−15 m/s and 1.78e−14 s. The inverse fixture is the 100 m example above with 561 profile evaluations and 81 forward-check samples. Its measured maximum fit errors were 4.22e−12 m in position, 6.03e−13 rad in orientation, 1.56e−11 m⁻¹ in curvature, 1.45e−9 m/s in speed, zero in roll rate, and 2.01e−9 m/s² in specific force.

The closure fixture holds 5 m/s and 10 m radius through three time-authored regions and varies one common region duration. The solver runs two deterministic starts and completed 53 model calls. The nearest feasible point to the preferred start had approximately 1 mm position and 1e−4 rad orientation seam error, just inside both tolerances. Its curvature residual was 1e−5 m⁻¹. The performance objective was met for this fixture and the inverse arc. Larger optimizations with many independent coefficients or added clearance predicates require workload-specific measurements.

Run the M1 runner against the candidate SDK with `accelerating 30 reference`, `accelerating 30 analytic`, `varying 30 reference`, `varying 30 analytic`, `inverse-fvd 30`, or `closure 30`. The fixture CSV files used here are under `artifacts/alpha3/fvd` in the qualification checkout.

### Prepared varied-curvature preview

The existing prepared-preview fixture uses a 600 m track with variable lateral and vertical curvature, sinusoidal bank, and a constant 20 m/s speed. It repeatedly edits the first, fourth, or last 100 m region. The same instrumented executable ran the reference and opt-in analytic modes in separate consecutive processes on one logical processor. Each window has 16 observations per mode.

| Edited window | Reference p50 / p95 ms | Analytic p50 / p95 ms | Reference / analytic maximum allocated MB |
| --- | ---: | ---: | ---: |
| 0–100 m | 80.573 / 133.818 | 87.729 / 125.927 | 43.910 / 32.405 |
| 300–400 m | 153.310 / 183.235 | 156.649 / 195.556 | 88.929 / 66.578 |
| 500–600 m | 135.398 / 151.122 | 151.855 / 169.799 | 88.125 / 67.016 |

Both modes completed all three windows. In each mode, every accepted sided verification point matched fresh full reconstruction on position, station, frame, bank, time, speed, and acceleration. Two early sided probes returned the same existing numerical-budget diagnostic in preview and full reconstruction. Peak working set was 228.73 MB for reference and 215.11 MB for analytic. Analytic acceleration reduced allocated bytes and charged work, with no consistent elapsed-time benefit on this fixture. **All varied-curvature windows missed the 50 ms p95 objective.** The broader preview still spends substantial work integrating the frame and displacement through varying curvature and bank. Separate profiling of those stages is needed to attribute the remaining elapsed time.

Build the instrumented runner with `tools/M1Benchmark/Measure.ps1` using `-Fixtures preview -Step Build -Mode Timing`, then run `preview 16 reference` and `preview 16 analytic`. The CSV files are `prepared-preview-reference-final.csv` and `prepared-preview-analytic-final.csv` in the measurement directory above.
