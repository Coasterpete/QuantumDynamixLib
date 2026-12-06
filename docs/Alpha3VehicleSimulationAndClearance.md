# Alpha 3 vehicle simulation, telemetry, and clearance

## Fidelity and state

Level A follows one signed station coordinate. Car i is at station s + offset[i],
and the total longitudinal gravity force is the sum of each car mass times
gravity projected onto its local increasing-station tangent. The force law uses
total mass, independently supplied longitudinal loads, and devices evaluated at
the reference station. This fixed-offset model treats the masses as sharing one
station velocity. It leaves wheel spin, load distribution and rolling contact
to the higher-fidelity model. Supply resistance as a signed force in newtons.

One Level A step samples the force at its start and holds the resulting
acceleration. The step stops at the first relevant open-path boundary, device
station or nonperiodic time breakpoint, or a zero-speed event. At the next step,
forces are sampled again using the selected travel direction and right time
limit. For a periodic clock seam or an external control change, split the step
at the event. Refine the step for continuously changing loads. At a path
boundary, the stable first root of the local travel equation determines arrival
time, and the implementation rechecks the travel residual before snapping to
the exact station.

Level B places two axle centres a prescribed chord distance apart. Customers
provide single-crossing branch brackets in station metres. A derivative-based
trial is kept inside the current bracket by the shared safeguarded inversion
kernel. Use the previous branch identity if its correspondence remains valid.
Two eligible successful brackets report ambiguity. The body forward axis is the
chord direction and its up axis is derived from the banked track frame after
projection perpendicular to that chord. Attachments and wheel offsets can be
transformed from that rigid frame. Adjacent chord placements can share an axle.
This supported construction is prescribed geometry. It supplies no dynamic
wheel or connector loads.

Level C consumes the assembly's physical state and the caller's explicit
stationary rail-patch coverage. The established normal-only and compliant paths
remain available. In the rigid friction step, the velocity change is computed
from the impulse divided by mass and the angular impulse acted on by the inverse
COM inertia. With a trial tangential impulse applied, the normal and bilateral
rows are solved together. Tangential updates are projected to the disc
|p_t| ≤ μ p_n. For nonzero resolved slip, p_t opposes post-impulse slipping
velocity at the disc boundary. At near-zero slip, the impulse stays within the
disc and the projected residual is checked. The same dimensionless coefficient
defines both limits. The joint and normal solve is repeated until the coupled
conditions pass or the work limit is exhausted.

When a sticking state is proposed, the solver checks that the tight normal,
bilateral and sticking tangent rows can determine their individual reactions.
For example, two wheel contact points separated along the same tangent can
have independent normal rows and duplicate tangential responses. Unresolved
rows report indeterminate reactions rather than publishing a chosen split.
The step records which wheel and patch pairs were considered. General rail
discovery and proof between geometry travel probes have separate coverage
requirements. [Rigid contact foundation](WheelRailContactFoundation.md)

For a two-ended axial suspension, the line between the attachments defines
the positive extension direction. With length L, rest length L0, stiffness k
in N/m, and damping c in N·s/m, the force on A toward B is
k(L − L0) + c dL/dt. The elastic energy is 0.5 k(L − L0)². Dissipated power is
c(dL/dt)². Use the equal and opposite loads, each applied at its own attachment.
The resulting moment about each COM is its attachment arm crossed with the
applied force. The travel limits designate a supported range for the model.

## Point acceleration and force exposure

For a point at world-relative arm r, the body-motion contribution is
aCOM + α × r + ω × (ω × r). For a moving seat, add the relative acceleration
transformed from body coordinates and 2 ω × vRelative. This is the time
derivative of the seat's world velocity. Subtract gravity to obtain specific
force and use the seat’s world orientation to express it on the intended local
axes. A step-average force cannot be substituted for an instantaneous derivative
at an impact. The telemetry API accepts a matching accepted state and derivative
or consumes them from a constrained step.

Keep the timestamp sequence independent of station and use pass and direction
for localization. For exposure, supply a scalar criterion at each sample and
choose linear interpolation or a previous-value hold. For a linear transition
from value a to b, a threshold h is crossed at fraction (h − a)/(b − a)
of the time interval. The analyzer reports extrema and total time at or above
the threshold on that interpolation. Combined-axis criteria are evaluated
by the caller before interpolation. They describe the chosen measurement
model and coverage.

## Continuous envelope witnesses

A ClearanceMotion supplies a continuous piecewise-linear reference trajectory
in seconds and metres. A sphere is orientation invariant. A local box is
contained by its orientation-independent outer sphere and can contain an
inner sphere around its reference point. The broad phase uses outward-rounded
boxes over the full motion and expands for the required clearance margin and
model uncertainty. Inspect the returned count to discover a short output span.

The narrow phase checks a pair over their common chronological coverage. On
each common affine segment the relative centre is affine, so coordinate
intervals of the endpoint differences contain every intervening value. Lower
distances account for both enclosing radii and model uncertainty before a
prune is allowed. An approximate closest time proposes a sample. A detected
overlap needs an outward-rounded witness using contained geometry. Additional
subdivision can improve the bound and resolve some close passes. Exhausting
time, arithmetic resolution, or work leaves a coverage diagnostic. An
ambiguous interval and the best sampled witness can describe different times.

For application-supplied pose histories, use an independently stated bound
on the deviation from the reference trajectory, including rotation of the
actual occupied volume and moving supports or track. Point or mesh sampling
alone supplies no such deviation bound. [Geometry contracts](Alpha2Geometry.md)
