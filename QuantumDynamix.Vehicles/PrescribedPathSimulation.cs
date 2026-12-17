using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.FVD;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Track;

namespace QuantumDynamix.Vehicles;

/// <summary>One mass following a fixed station offset from a prescribed train reference.</summary>
/// <param name="StationOffsetMetres">Signed station offset in metres.</param>
/// <param name="MassKilograms">Positive finite mass in kg.</param>
public readonly record struct PrescribedPathCar(double StationOffsetMetres, double MassKilograms);

/// <summary>Time, station and signed speed of a prescribed train reference.</summary>
/// <param name="TimeSeconds">Time in seconds.</param>
/// <param name="StationMetres">Reference station in metres.</param>
/// <param name="VelocityMetresPerSecond">Signed rate of station, in m/s.</param>
/// <param name="Direction">Selected departure direction at rest, or travel direction while moving.</param>
public readonly record struct PrescribedPathState(double TimeSeconds, double StationMetres,
    double VelocityMetresPerSecond, TrackTravelDirection Direction);

/// <summary>Longitudinal forces signed toward increasing station, at one evaluated state.</summary>
/// <param name="GravityNewtons">Sum of projected gravitational forces on all car masses.</param>
/// <param name="OtherNewtons">Caller-supplied resistance, propulsion or braking force outside the device set.</param>
/// <param name="DeviceNewtons">Achieved, force-limited device contribution at the train reference.</param>
/// <param name="AccelerationMetresPerSecondSquared">Achieved signed acceleration of the train reference.</param>
/// <param name="DeviceOverlapConflict">Whether the active device composition reported a conflict.</param>
public readonly record struct PrescribedPathForces(double GravityNewtons, double OtherNewtons, double DeviceNewtons,
    double AccelerationMetresPerSecondSquared, bool DeviceOverlapConflict);

/// <summary>Outcome of a constant-force substep.</summary>
public enum PrescribedPathStepStatus
{
    /// <summary>The full requested duration was advanced.</summary>
    Advanced,
    /// <summary>The train was held at zero speed over the requested duration.</summary>
    Held,
    /// <summary>Motion reached zero speed and needs a fresh force evaluation.</summary>
    Stopped,
    /// <summary>Motion departed from rest against the selected direction.</summary>
    Reversed,
    /// <summary>A required car station reached an open path boundary.</summary>
    PathBoundary,
    /// <summary>Reached an authored device station or time breakpoint and requires a fresh force evaluation.</summary>
    DeviceTransition,
    /// <summary>Reversing the proposed departure changes force eligibility and leaves no consistent departure.</summary>
    DepartureDirectionUnresolved,
    /// <summary>The device set rejected simultaneous engagements. The initial state was preserved.</summary>
    DeviceOverlapConflict
}

/// <summary>Accepted prescribed-path substep and the initial forces held across that substep.</summary>
/// <param name="State">Accepted state, possibly before the requested end time.</param>
/// <param name="InitialForces">Forces evaluated at the input state.</param>
/// <param name="Status">Motion or limiting event.</param>
public readonly record struct PrescribedPathStep(PrescribedPathState State, PrescribedPathForces InitialForces,
    PrescribedPathStepStatus Status);

/// <summary>Open-track prescribed-path motion with fixed station offsets and a shared signed velocity.</summary>
/// <remarks>Forces at each car are projected on its own increasing-station tangent. Device engagement
/// uses the train reference station. A force is held across one substep, ending at detected station
/// and nonperiodic time profile breakpoints. Split at external discontinuities and periodic time
/// boundaries and use timestep refinement for variable loads. The simulator has no internal
/// mutable state. Use pure callbacks when evaluating more than one scenario concurrently.</remarks>
public sealed class PrescribedPathSimulation
{
    private readonly PrescribedPathCar[] cars;
    private readonly double minimumStation;
    private readonly double maximumStation;
    private readonly double totalMass;
    private readonly double[] stationTransitions;
    private readonly double[] timeTransitions;

    /// <summary>Creates a prescribed train on an open track.</summary>
    /// <param name="track">Authoritative heartline geometry and station mapping.</param>
    /// <param name="cars">One or more fixed-offset point masses, copied on construction.</param>
    /// <param name="worldGravity">Uniform gravity vector in m/s².</param>
    /// <param name="devices">Optional immutable device set evaluated at the train reference.</param>
    public PrescribedPathSimulation(HeartlineTrack track, IEnumerable<PrescribedPathCar> cars, Vector3d worldGravity,
        TrackDeviceSet? devices = null)
    {
        ArgumentNullException.ThrowIfNull(track);
        ArgumentNullException.ThrowIfNull(cars);
        this.cars = cars.ToArray();
        if (this.cars.Length == 0 || this.cars.Any(car => !(car.MassKilograms > 0)
            || !double.IsFinite(car.MassKilograms) || !double.IsFinite(car.StationOffsetMetres)))
        {
            throw new ArgumentException("Supply finite offsets and positive finite masses.", nameof(cars));
        }
        totalMass = this.cars.Sum(car => car.MassKilograms);
        double length = track.HeartlineStations.Length;
        minimumStation = System.Math.Max(0, -this.cars.Min(car => car.StationOffsetMetres));
        maximumStation = System.Math.Min(length, length - this.cars.Max(car => car.StationOffsetMetres));
        if (!double.IsFinite(totalMass) || minimumStation > maximumStation)
        {
            throw new ArgumentException("Train mass must be representable and all car offsets must fit on the path.", nameof(cars));
        }
        Track = track;
        WorldGravity = worldGravity;
        Devices = devices;
        stationTransitions = devices?.Devices.SelectMany(device =>
            {
                var endpoints = new[] { device.StartStationMetres, device.EndStationMetres };
                return device.Profile.Domain == ProfileDomain.Distance
                    ? endpoints.Concat(device.Profile.Breakpoints.Where(station => station > device.StartStationMetres
                        && station < device.EndStationMetres))
                    : endpoints;
            }).Distinct().Order().ToArray() ?? [];
        timeTransitions = devices?.Devices.Where(device => device.Profile.Domain == ProfileDomain.Time
            && device.Profile.Boundary != BoundaryPolicy.Repeat).SelectMany(device => device.SimulationTimeBreakpoints)
            .Distinct().Order().ToArray() ?? [];
    }

    internal PrescribedPathSimulation(HeartlineTrack track, IEnumerable<PrescribedPathCar> cars,
        Vector3d gravity, TrackDeviceSet devices, IEnumerable<double> operationalBoundaries)
        : this(track, cars, gravity, devices)
    {
        stationTransitions = stationTransitions.Concat(operationalBoundaries).Distinct().Order().ToArray();
    }

    /// <summary>Gets the authoritative open heartline.</summary>
    public HeartlineTrack Track { get; }
    /// <summary>Gets the supplied gravity vector, in m/s².</summary>
    public Vector3d WorldGravity { get; }
    /// <summary>Gets the device set, when supplied.</summary>
    public TrackDeviceSet? Devices { get; }

    /// <summary>Evaluates gravity, device contribution and other caller-provided force for a state.</summary>
    /// <param name="state">Current state in the admissible open-path domain.</param>
    /// <param name="otherForceNewtons">Net signed external longitudinal force apart from gravity and devices.</param>
    /// <param name="deviceControls">Optional operational availability and activation lookup.</param>
    /// <returns>Evaluated forces and achieved acceleration.</returns>
    public PrescribedPathForces EvaluateForces(PrescribedPathState state, double otherForceNewtons = 0,
        Func<string, TrackDeviceControl>? deviceControls = null)
    {
        Validate(state);
        if (!double.IsFinite(otherForceNewtons)) { throw new ArgumentOutOfRangeException(nameof(otherForceNewtons)); }
        double length = Track.HeartlineStations.Length;
        double gravity = 0;
        EvaluationSide side = Side(state.Direction);
        foreach (PrescribedPathCar car in cars)
        {
            double station = System.Math.Clamp(state.StationMetres + car.StationOffsetMetres, 0, length);
            double parameter = Track.HeartlineStations.Invert(station).Parameter;
            EvaluationSide limit = station == 0 ? EvaluationSide.Right : station == length ? EvaluationSide.Left : side;
            Vector3d tangent = Track.Heartline.Evaluate(parameter, limit).FirstDerivative.Normalized();
            gravity += car.MassKilograms * Vector3d.Dot(WorldGravity, tangent);
        }
        if (!double.IsFinite(gravity)) { throw new ArithmeticException("Projected gravitational force exceeds finite range."); }
        if (Devices is not null)
        {
            TrackDeviceForce result = Devices.Evaluate(new(state.TimeSeconds, state.StationMetres,
                state.VelocityMetresPerSecond, state.Direction, totalMass, gravity, otherForceNewtons, side, EvaluationSide.Right),
                Span<TrackDeviceSample>.Empty, deviceControls);
            return new(gravity, otherForceNewtons, result.AppliedDeviceForceNewtons,
                result.AchievedAccelerationMetresPerSecondSquared, result.HasOverlapConflict);
        }
        double acceleration = (gravity + otherForceNewtons) / totalMass;
        if (!double.IsFinite(acceleration)) { throw new ArithmeticException("Net longitudinal acceleration exceeds finite range."); }
        return new(gravity, otherForceNewtons, 0, acceleration, false);
    }

    /// <summary>Advances one force-held substep, ending early at the first stop, path boundary, or device breakpoint.</summary>
    /// <remarks>At a tie the path endpoint takes precedence over a station breakpoint, then a stop,
    /// then a timed breakpoint. A coincident stop retains zero speed regardless of the reported event.</remarks>
    /// <param name="state">Current accepted state.</param>
    /// <param name="durationSeconds">Positive maximum duration in seconds.</param>
    /// <param name="otherForceNewtons">Signed total of other longitudinal loads in newtons.</param>
    /// <param name="deviceControls">Optional operational availability and activation lookup.</param>
    /// <returns>Accepted state and event. Reevaluate forces before restarting from a stop.</returns>
    public PrescribedPathStep Step(PrescribedPathState state, double durationSeconds, double otherForceNewtons = 0,
        Func<string, TrackDeviceControl>? deviceControls = null)
    {
        double requestedEnd = state.TimeSeconds + durationSeconds;
        if (!(durationSeconds > 0) || !double.IsFinite(requestedEnd) || requestedEnd <= state.TimeSeconds)
        {
            throw new ArgumentOutOfRangeException(nameof(durationSeconds), "Supply a representable positive time step.");
        }
        PrescribedPathForces forces = EvaluateForces(state, otherForceNewtons, deviceControls);
        if (forces.DeviceOverlapConflict) { return new(state, forces, PrescribedPathStepStatus.DeviceOverlapConflict); }

        double velocity = state.VelocityMetresPerSecond;
        double acceleration = forces.AccelerationMetresPerSecondSquared;
        double? deviceTime = NextTransition(timeTransitions, state.TimeSeconds, forward: true);
        bool timeTransition = deviceTime is double eventTime && eventTime <= requestedEnd;
        double interval = timeTransition ? deviceTime!.Value - state.TimeSeconds : durationSeconds;
        if (velocity == 0 && acceleration == 0)
        {
            return new(state with { TimeSeconds = timeTransition ? deviceTime!.Value : requestedEnd }, forces,
                timeTransition ? PrescribedPathStepStatus.DeviceTransition : PrescribedPathStepStatus.Held);
        }
        TrackTravelDirection direction = (velocity != 0 ? velocity : acceleration) > 0
            ? TrackTravelDirection.Forward : TrackTravelDirection.Reverse;
        var status = direction != state.Direction ? PrescribedPathStepStatus.Reversed : PrescribedPathStepStatus.Advanced;
        if (status == PrescribedPathStepStatus.Reversed && Devices is not null)
        {
            PrescribedPathForces departure = EvaluateForces(state with { Direction = direction }, otherForceNewtons, deviceControls);
            if (departure.DeviceOverlapConflict || departure.AccelerationMetresPerSecondSquared * (int)direction <= 0)
            {
                return new(state, departure, departure.DeviceOverlapConflict ? PrescribedPathStepStatus.DeviceOverlapConflict
                    : PrescribedPathStepStatus.DepartureDirectionUnresolved);
            }
            acceleration = departure.AccelerationMetresPerSecondSquared;
            forces = departure;
        }
        if (timeTransition) { status = PrescribedPathStepStatus.DeviceTransition; }
        if (velocity != 0 && acceleration != 0 && System.Math.Sign(velocity) != System.Math.Sign(acceleration))
        {
            double stop = -velocity / acceleration;
            if (stop <= interval) { interval = stop; status = PrescribedPathStepStatus.Stopped; }
        }
        bool forward = direction == TrackTravelDirection.Forward;
        int sign = (int)direction;
        double pathBoundary = forward ? maximumStation : minimumStation;
        double boundary = pathBoundary;
        double? deviceStation = NextTransition(stationTransitions, state.StationMetres, forward);
        if (deviceStation is double transition && (forward ? transition < pathBoundary : transition > pathBoundary))
        {
            boundary = transition;
        }
        double distanceToBoundary = sign * (boundary - state.StationMetres);
        double directedSpeed = sign * velocity;
        double directedAcceleration = sign * acceleration;
        double distance = Travel(interval);
        bool reachedBoundary = distance >= distanceToBoundary;
        bool stopped = status == PrescribedPathStepStatus.Stopped && distanceToBoundary > 0;
        double? brakingArrival = null;
        if (directedAcceleration < 0 && distanceToBoundary > 0 && (reachedBoundary || stopped))
        {
            // At a double root even a rounded travel comparison can turn an earlier
            // time transition into a boundary crossing. Classify the root first.
            double discriminant = BrakingDiscriminant(directedSpeed, directedAcceleration, distanceToBoundary,
                out int exponent);
            if (discriminant > 0)
            {
                double finalSpeed = System.Math.ScaleB(System.Math.Sqrt(discriminant), exponent);
                brakingArrival = distanceToBoundary / (0.5 * directedSpeed + 0.5 * finalSpeed);
                reachedBoundary = stopped || brakingArrival <= interval;
                stopped = false;
            }
            else
            {
                reachedBoundary = stopped && discriminant == 0;
            }
        }
        double station;
        if (reachedBoundary)
        {
            double eventInterval = stopped ? interval :
                brakingArrival ?? FirstArrival(distanceToBoundary, directedSpeed, directedAcceleration);
            if (!double.IsFinite(eventInterval) || eventInterval > System.Math.BitIncrement(interval))
            {
                throw new ArithmeticException("The prescribed-path boundary event time did not resolve in the substep.");
            }
            interval = System.Math.Min(interval, eventInterval);
            double reachedDistance = Travel(interval);
            double roundoffAllowance = System.Math.ScaleB(System.Math.Max(distanceToBoundary, reachedDistance), -47);
            if (!double.IsFinite(reachedDistance) || System.Math.Abs(reachedDistance - distanceToBoundary) > roundoffAllowance
                || distanceToBoundary > 0 && interval == 0)
            {
                throw new ArithmeticException("The boundary event did not reproduce the required travel distance.");
            }
            station = boundary;
            status = boundary == pathBoundary ? PrescribedPathStepStatus.PathBoundary : PrescribedPathStepStatus.DeviceTransition;
        }
        else
        {
            station = state.StationMetres + sign * distance;
            if (!double.IsFinite(station)) { throw new ArithmeticException("Prescribed path position exceeds finite range."); }
        }
        double endVelocity = stopped ? 0 : System.Math.FusedMultiplyAdd(acceleration, interval, velocity);
        double endTime = timeTransition && interval == deviceTime!.Value - state.TimeSeconds
            ? deviceTime.Value : state.TimeSeconds + interval;
        if (!double.IsFinite(endVelocity) || interval > 0 && endTime == state.TimeSeconds)
        {
            throw new ArithmeticException("The prescribed-path end state is not representable.");
        }
        if (velocity != 0 && endVelocity != 0 && System.Math.Sign(velocity) != System.Math.Sign(endVelocity))
        {
            endVelocity = 0; // Rounded evaluation of the endpoint of a stop-limited substep.
        }
        if (interval == 0 && stopped)
        {
            throw new ArithmeticException("The prescribed-path stop time is not representable.");
        }
        return new(new(endTime, station, endVelocity, direction), forces, status);

        double Travel(double t) => System.Math.FusedMultiplyAdd(0.5 * directedAcceleration, t, directedSpeed) * t;
    }

    // Return (v² + 2ad) / 2^(2e). Power-of-two scaling preserves the factors
    // near cancellation. Recover the rounding error in v² with a second FMA.
    private static double BrakingDiscriminant(double speed, double acceleration, double distance, out int e)
    {
        e = System.Math.ILogB(speed);
        int d = System.Math.ILogB(distance);
        double v = System.Math.ScaleB(speed, -e);
        double twiceA = System.Math.ScaleB(acceleration, 1 + d - 2 * e);
        double square = v * v;
        return System.Math.FusedMultiplyAdd(twiceA, System.Math.ScaleB(distance, -d), square)
            + System.Math.FusedMultiplyAdd(v, v, -square);
    }

    // The rationalized first root avoids subtracting nearly equal speeds at small travel.
    private static double FirstArrival(double distance, double speed, double acceleration)
    {
        if (distance == 0) { return 0; }
        if (acceleration == 0) { return distance / speed; }
        double accelerationScale = System.Math.Sqrt(System.Math.Abs(acceleration)) * System.Math.Sqrt(distance);
        double scale = System.Math.Max(speed, accelerationScale);
        double v = speed / scale;
        double a = accelerationScale / scale;
        double discriminant = System.Math.FusedMultiplyAdd(2 * System.Math.Sign(acceleration) * a, a, v * v);
        double meanSpeed = scale * (0.5 * v + 0.5 * System.Math.Sqrt(System.Math.Max(0, discriminant)));
        return distance / meanSpeed;
    }

    /// <summary>Evaluates ideal-point specific force at the same state and acceleration used by the caller.</summary>
    /// <param name="state">Accepted state.</param>
    /// <param name="accelerationMetresPerSecondSquared">Instantaneous signed longitudinal coordinate acceleration.</param>
    /// <returns>Ideal reference-point force in the banked track frame.</returns>
    public HeartlineForceSample SampleReferenceForce(PrescribedPathState state, double accelerationMetresPerSecondSquared)
    {
        Validate(state);
        return HeartlineForceEvaluator.Evaluate(Track, new(state.TimeSeconds, state.StationMetres,
            state.VelocityMetresPerSecond, accelerationMetresPerSecondSquared, default), WorldGravity, Side(state.Direction));
    }

    private void Validate(PrescribedPathState state)
    {
        if (!double.IsFinite(state.TimeSeconds) || !double.IsFinite(state.StationMetres)
            || !double.IsFinite(state.VelocityMetresPerSecond) || !Enum.IsDefined(state.Direction)
            || state.StationMetres < minimumStation || state.StationMetres > maximumStation
            || state.VelocityMetresPerSecond * (int)state.Direction < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(state), "State must be finite and consistent with the open path and travel direction.");
        }
    }

    private static EvaluationSide Side(TrackTravelDirection direction) =>
        direction == TrackTravelDirection.Forward ? EvaluationSide.Right : EvaluationSide.Left;

    private static double? NextTransition(double[] sorted, double current, bool forward)
    {
        int index = Array.BinarySearch(sorted, current);
        if (index < 0) { index = ~index - (forward ? 0 : 1); }
        else { index += forward ? 1 : -1; }
        return (uint)index < (uint)sorted.Length ? sorted[index] : null;
    }
}
