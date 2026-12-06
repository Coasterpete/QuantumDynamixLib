using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

namespace QuantumDynamix.Track;

/// <summary>Increasing- or decreasing-station traversal, including the selected direction at rest.</summary>
public enum TrackTravelDirection
{
    /// <summary>Increasing station.</summary>
    Forward = 1,
    /// <summary>Decreasing station.</summary>
    Reverse = -1
}

/// <summary>Device eligibility by traversal direction.</summary>
[Flags]
public enum TrackDeviceDirections
{
    /// <summary>Engages during increasing-station traversal.</summary>
    Forward = 1,
    /// <summary>Engages during decreasing-station traversal.</summary>
    Reverse = 2,
    /// <summary>Engages during either eligible traversal.</summary>
    Both = Forward | Reverse
}

/// <summary>Mechanism category using the prescribed-path force rules.</summary>
public enum TrackDeviceKind
{
    /// <summary>A signed force-capable actuator with caller-defined control.</summary>
    Custom,
    /// <summary>A chain lift that can pull in the selected travel direction.</summary>
    ChainLift,
    /// <summary>A cable lift that can pull in the selected travel direction.</summary>
    CableLift,
    /// <summary>A tire drive that can drive or oppose travel.</summary>
    TireDrive,
    /// <summary>A launch actuator driving in the selected travel direction.</summary>
    Launch,
    /// <summary>A speed-dependent passive brake. At rest its force is zero.</summary>
    MagneticBrake,
    /// <summary>A passive sliding brake with zero force at rest in this model.</summary>
    FrictionBrake,
    /// <summary>A passive brake with a finite static holding force at rest.</summary>
    HoldingBrake
}

/// <summary>Physical meaning of a device profile in m/s², signed toward increasing station.</summary>
public enum TrackDeviceRequest
{
    /// <summary>Direct device contribution to coordinate acceleration.</summary>
    DeviceAcceleration,
    /// <summary>Desired net coordinate acceleration after gravity and all longitudinal loads.</summary>
    CoordinateAcceleration,
    /// <summary>Desired net non-gravitational acceleration.</summary>
    SpecificForce
}

/// <summary>Rule for composing simultaneously engaged devices.</summary>
public enum TrackDeviceOverlap
{
    /// <summary>Overlapping engagement reports a conflict and applies no device force.</summary>
    Exclusive,
    /// <summary>Sum independent device contributions after their individual limits.</summary>
    SumContributions
}

/// <summary>Immutable station engagement interval and scalar control law for one track device.</summary>
public sealed class TrackDeviceDefinition
{
    private readonly double[] authoredTimeBreakpoints = [];
    private readonly double[] simulationTimeBreakpoints = [];
    /// <summary>Ordinal case-sensitive identifier.</summary>
    public string Id { get; }
    /// <summary>Mechanism behavior.</summary>
    public TrackDeviceKind Kind { get; }
    /// <summary>Lower engagement station, in metres.</summary>
    public double StartStationMetres { get; }
    /// <summary>Upper engagement station, in metres.</summary>
    public double EndStationMetres { get; }
    /// <summary>Eligible directions in the increasing-station frame.</summary>
    public TrackDeviceDirections Directions { get; }
    /// <summary>Time- or distance-authored request in m/s². Use a pure, thread-safe profile for concurrent reads.</summary>
    public ScalarTimeline Profile { get; }
    /// <summary>Meaning of the authored acceleration.</summary>
    public TrackDeviceRequest Request { get; }
    /// <summary>Maximum magnitude of applied longitudinal force, in newtons.</summary>
    public double MaximumForceNewtons { get; }
    /// <summary>Time origin in simulation seconds for time-authored profiles.</summary>
    public double TimeOriginSeconds { get; }

    /// <summary>Defines a directional device with an explicit force limit and a pure profile.</summary>
    /// <param name="id">Unique device ID within a device set.</param>
    /// <param name="kind">Mechanism force rules.</param>
    /// <param name="startStationMetres">Finite, nonnegative lower station.</param>
    /// <param name="endStationMetres">Finite upper station greater than the lower station.</param>
    /// <param name="directions">Allowed traversal directions.</param>
    /// <param name="profile">Requested acceleration on absolute station or origin-relative time.</param>
    /// <param name="request">Physical meaning of the independent profile value.</param>
    /// <param name="maximumForceNewtons">Finite, nonnegative force magnitude limit.</param>
    /// <param name="timeOriginSeconds">Simulation clock origin for time sampling.</param>
    public TrackDeviceDefinition(string id, TrackDeviceKind kind, double startStationMetres,
        double endStationMetres, TrackDeviceDirections directions, ScalarTimeline profile,
        TrackDeviceRequest request, double maximumForceNewtons, double timeOriginSeconds = 0)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        ArgumentNullException.ThrowIfNull(profile);
        if (!Enum.IsDefined(kind)) { throw new ArgumentOutOfRangeException(nameof(kind)); }
        if (!Enum.IsDefined(request)) { throw new ArgumentOutOfRangeException(nameof(request)); }
        if (directions is not (TrackDeviceDirections.Forward or TrackDeviceDirections.Reverse or TrackDeviceDirections.Both))
        { throw new ArgumentOutOfRangeException(nameof(directions)); }
        Check.Interval(startStationMetres, endStationMetres);
        ArgumentOutOfRangeException.ThrowIfNegative(startStationMetres);
        Check.Finite(maximumForceNewtons, nameof(maximumForceNewtons));
        ArgumentOutOfRangeException.ThrowIfNegative(maximumForceNewtons);
        Check.Finite(timeOriginSeconds, nameof(timeOriginSeconds));
        if (profile.Domain == ProfileDomain.Distance
            && (profile.Minimum > startStationMetres || profile.Maximum < endStationMetres))
        { throw new ArgumentException("A distance profile must cover the entire device interval.", nameof(profile)); }
        if (profile.Domain == ProfileDomain.Time)
        {
            authoredTimeBreakpoints = profile.Breakpoints.Append(profile.Minimum).Append(profile.Maximum).Distinct().Order().ToArray();
            simulationTimeBreakpoints = authoredTimeBreakpoints.Select(time => timeOriginSeconds + time).ToArray();
            for (int i = 0; i < simulationTimeBreakpoints.Length; i++)
            {
                if (!double.IsFinite(simulationTimeBreakpoints[i])
                    || i > 0 && simulationTimeBreakpoints[i] <= simulationTimeBreakpoints[i - 1])
                {
                    throw new ArgumentException("The time origin cannot represent each authored profile breakpoint distinctly.",
                        nameof(timeOriginSeconds));
                }
            }
        }

        Id = id;
        Kind = kind;
        StartStationMetres = startStationMetres;
        EndStationMetres = endStationMetres;
        Directions = directions;
        Profile = profile;
        Request = request;
        MaximumForceNewtons = maximumForceNewtons;
        TimeOriginSeconds = timeOriginSeconds;
    }

    internal IReadOnlyList<double> SimulationTimeBreakpoints => simulationTimeBreakpoints;

    internal double AuthoredTime(double simulationTime)
    {
        // Preserve the authored sided limit at any representable event, including interior
        // discontinuities whose local coordinate does not survive addition and subtraction.
        int exact = Array.BinarySearch(simulationTimeBreakpoints, simulationTime);
        return exact >= 0 ? authoredTimeBreakpoints[exact] : simulationTime - TimeOriginSeconds;
    }

    /// <summary>Binds an explicitly prescribed coordinate-acceleration profile to the trajectory and FVD APIs.</summary>
    /// <param name="channelId">Caller-selected ID of the coordinate-acceleration channel.</param>
    /// <returns>A Region binding of the authored request. Time coordinates are relative to <see cref="TimeOriginSeconds"/>.</returns>
    /// <remarks>This is the prescribed-motion input. To account for actual forces and limits, use <see cref="TrackDeviceSet"/> evaluation.</remarks>
    /// <exception cref="InvalidOperationException">The profile has different physical meaning, non-rejecting bounds, or a wider domain than a distance device interval.</exception>
    public LongitudinalAccelerationBinding BindPrescribedCoordinateAcceleration(string channelId)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(channelId);
        if (Request != TrackDeviceRequest.CoordinateAcceleration || Profile.Boundary != BoundaryPolicy.Reject
            || Profile.Domain == ProfileDomain.Distance && (Profile.Minimum != StartStationMetres || Profile.Maximum != EndStationMetres))
        { throw new InvalidOperationException("A prescribed coordinate-acceleration binding needs exact reject-bounded profile limits."); }
        var region = new Region(Profile.Domain, Profile.Minimum, Profile.Maximum, [new(channelId, Profile)]);
        return new(region, channelId);
    }
}

/// <summary>Instantaneous prescribed-path state and external forces for a device evaluation.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="StationMetres">Heartline station in metres.</param>
/// <param name="VelocityMetresPerSecond">Signed station rate in m/s.</param>
/// <param name="Direction">Selected traversal direction, including at rest.</param>
/// <param name="MassKilograms">Mass subject to the stated forces, in kg.</param>
/// <param name="GravityForceNewtons">Longitudinal gravity force in N, positive toward increasing station.</param>
/// <param name="OtherForceNewtons">All other non-device longitudinal force in N, including resistance.</param>
/// <param name="StationSide">Sided station limit. Automatic chooses the right-hand value.</param>
/// <param name="TimeSide">Sided time limit. At rejecting profile endpoints, an outward side is inactive and Automatic uses the inward limit.</param>
public readonly record struct TrackDeviceInput(double TimeSeconds, double StationMetres, double VelocityMetresPerSecond,
    TrackTravelDirection Direction, double MassKilograms, double GravityForceNewtons, double OtherForceNewtons,
    EvaluationSide StationSide = EvaluationSide.Automatic, EvaluationSide TimeSide = EvaluationSide.Automatic);

/// <summary>Switch state supplied by the operation or vehicle caller.</summary>
/// <param name="Available">Whether the mechanism is available.</param>
/// <param name="Activated">Whether this evaluation commands engagement.</param>
public readonly record struct TrackDeviceControl(bool Available, bool Activated);

/// <summary>Engagement or limit state for one device.</summary>
public enum TrackDeviceStatus
{
    /// <summary>The evaluated station is outside the engaged side of the interval.</summary>
    OutsideInterval,
    /// <summary>The mechanism is unavailable.</summary>
    Unavailable,
    /// <summary>The mechanism has not been activated.</summary>
    Inactive,
    /// <summary>The traversal direction cannot engage this device.</summary>
    WrongDirection,
    /// <summary>The time lies outside a time profile with rejecting bounds.</summary>
    OutsideTimeProfile,
    /// <summary>The mechanism can apply the requested force.</summary>
    Applied,
    /// <summary>The force limit or permitted force direction changed the request.</summary>
    ForceLimited,
    /// <summary>Simultaneous engagement conflicts under the set's overlap policy.</summary>
    OverlapConflict
}

/// <summary>One device sample separating the authored request from the force applied to the model.</summary>
/// <param name="DeviceId">Device identifier.</param>
/// <param name="Status">Engagement and limit status.</param>
/// <param name="Request">Meaning of the authored acceleration.</param>
/// <param name="RequestedAccelerationMetresPerSecondSquared">Authored request when the device is eligible.</param>
/// <param name="RequestedOnsetMetresPerSecondCubed">Time derivative of the authored request, when defined on the selected side.</param>
/// <param name="RequestedDeviceForceNewtons">Force needed to meet the request before device limits.</param>
/// <param name="AppliedDeviceForceNewtons">Actual modeled device force after eligibility, overlap, and limits.</param>
public readonly record struct TrackDeviceSample(string DeviceId, TrackDeviceStatus Status, TrackDeviceRequest Request,
    double? RequestedAccelerationMetresPerSecondSquared, double? RequestedOnsetMetresPerSecondCubed,
    double RequestedDeviceForceNewtons, double AppliedDeviceForceNewtons);

/// <summary>Result of applying the selected composition rule to one prescribed-path state.</summary>
/// <param name="AppliedDeviceForceNewtons">Total longitudinal device force.</param>
/// <param name="AchievedAccelerationMetresPerSecondSquared">Net modeled coordinate acceleration.</param>
/// <param name="AchievedSpecificForceMetresPerSecondSquared">Net modeled non-gravitational acceleration.</param>
/// <param name="HasOverlapConflict">Whether conflicting engagement was reported.</param>
/// <param name="Devices">Immutable device samples in definition order.</param>
public readonly record struct TrackDeviceResult(double AppliedDeviceForceNewtons,
    double AchievedAccelerationMetresPerSecondSquared, double AchievedSpecificForceMetresPerSecondSquared,
    bool HasOverlapConflict, IReadOnlyList<TrackDeviceSample> Devices);

/// <summary>Combines profile requests and force-limited devices in a prescribed longitudinal model.</summary>
/// <remarks>Definitions are copied. Profiles and control callbacks must be pure for repeated or concurrent evaluations.</remarks>
public sealed class TrackDeviceSet
{
    /// <summary>Devices in definition order.</summary>
    public IReadOnlyList<TrackDeviceDefinition> Devices { get; }
    /// <summary>Composition rule used at overlapping engaged stations.</summary>
    public TrackDeviceOverlap Overlap { get; }

    /// <summary>Creates a device set with unique ordinal IDs.</summary>
    /// <param name="devices">Device definitions in result order.</param>
    /// <param name="overlap">Composition rule. Summation requires all devices to request direct contributions.</param>
    public TrackDeviceSet(IEnumerable<TrackDeviceDefinition> devices, TrackDeviceOverlap overlap = TrackDeviceOverlap.Exclusive)
    {
        ArgumentNullException.ThrowIfNull(devices);
        if (!Enum.IsDefined(overlap)) { throw new ArgumentOutOfRangeException(nameof(overlap)); }
        TrackDeviceDefinition[] definitions = devices.ToArray();
        HashSet<string> ids = new(StringComparer.Ordinal);
        foreach (TrackDeviceDefinition definition in definitions)
        {
            if (definition is null || !ids.Add(definition.Id))
            { throw new ArgumentException("Supply non-null devices with unique IDs.", nameof(devices)); }
            if (overlap == TrackDeviceOverlap.SumContributions && definition.Request != TrackDeviceRequest.DeviceAcceleration)
            { throw new ArgumentException("Summation requires direct device contributions.", nameof(devices)); }
            if (overlap == TrackDeviceOverlap.SumContributions && definition.Kind == TrackDeviceKind.HoldingBrake)
            { throw new ArgumentException("Static holding requires exclusive control of the longitudinal force balance.", nameof(devices)); }
        }

        Devices = Array.AsReadOnly(definitions);
        Overlap = overlap;
    }

    /// <summary>Evaluates authored requests and applies directional and force limits at a prescribed motion state.</summary>
    /// <param name="input">Signed motion and external force data in the frame of increasing station.</param>
    /// <param name="controls">Optional switch state by ID. An omitted callback enables every device.</param>
    /// <returns>Modeled force and acceleration plus one diagnostic sample for each device.</returns>
    /// <exception cref="ArgumentException">The input has invalid units, sided limits, or a contradictory direction.</exception>
    /// <exception cref="ArithmeticException">A requested force or result exceeds finite double range.</exception>
    public TrackDeviceResult Evaluate(TrackDeviceInput input, Func<string, TrackDeviceControl>? controls = null)
    {
        TrackDeviceSample[] samples = new TrackDeviceSample[Devices.Count];
        TrackDeviceForce force = Evaluate(input, samples, controls);
        return new(force.AppliedDeviceForceNewtons, force.AchievedAccelerationMetresPerSecondSquared,
            force.AchievedSpecificForceMetresPerSecondSquared, force.HasOverlapConflict, Array.AsReadOnly(samples));
    }

    /// <summary>Evaluates into a caller-owned buffer. Pass an empty buffer if individual device diagnostics are unnecessary.</summary>
    /// <param name="input">Signed motion and external forces in the frame of increasing station.</param>
    /// <param name="samples">Either empty or large enough to receive every device sample in definition order.</param>
    /// <param name="controls">Optional switch state by ID. An omitted callback enables every device.</param>
    /// <returns>Modeled total force and acceleration.</returns>
    public TrackDeviceForce Evaluate(TrackDeviceInput input, Span<TrackDeviceSample> samples,
        Func<string, TrackDeviceControl>? controls = null)
    {
        Validate(input);
        if (!samples.IsEmpty && samples.Length < Devices.Count)
        { throw new ArgumentException("The sample buffer is smaller than the device set.", nameof(samples)); }

        int engaged = 0;
        double appliedForce = 0;
        for (int i = 0; i < Devices.Count; i++)
        {
            TrackDeviceSample sample = Sample(Devices[i], input, controls);
            if (sample.Status is TrackDeviceStatus.Applied or TrackDeviceStatus.ForceLimited)
            { engaged++; }
            appliedForce += sample.AppliedDeviceForceNewtons;
            if (!samples.IsEmpty) { samples[i] = sample; }
        }

        bool conflict = Overlap == TrackDeviceOverlap.Exclusive && engaged > 1;
        if (conflict)
        {
            appliedForce = 0;
            for (int i = 0; i < Devices.Count && !samples.IsEmpty; i++)
            {
                if (samples[i].Status is TrackDeviceStatus.Applied or TrackDeviceStatus.ForceLimited)
                { samples[i] = samples[i] with { Status = TrackDeviceStatus.OverlapConflict, AppliedDeviceForceNewtons = 0 }; }
            }
        }

        double nonGravitationalForce = input.OtherForceNewtons + appliedForce;
        double specificForce = nonGravitationalForce / input.MassKilograms;
        double acceleration = (input.GravityForceNewtons + nonGravitationalForce) / input.MassKilograms;
        if (!double.IsFinite(acceleration) || !double.IsFinite(specificForce) || !double.IsFinite(appliedForce))
        { throw new ArithmeticException("Device forces or the resulting acceleration exceed finite range."); }
        return new(appliedForce, acceleration, specificForce, conflict);
    }

    private static TrackDeviceSample Sample(TrackDeviceDefinition device, TrackDeviceInput input,
        Func<string, TrackDeviceControl>? controls)
    {
        bool left = input.StationSide == EvaluationSide.Left;
        double s = input.StationMetres;
        if (s < device.StartStationMetres || s > device.EndStationMetres
            || s == device.StartStationMetres && left || s == device.EndStationMetres && !left)
        { return Unengaged(TrackDeviceStatus.OutsideInterval); }

        TrackDeviceControl control = controls?.Invoke(device.Id) ?? new(true, true);
        if (!control.Available) { return Unengaged(TrackDeviceStatus.Unavailable); }
        if (!control.Activated) { return Unengaged(TrackDeviceStatus.Inactive); }
        TrackDeviceDirections direction = input.Direction == TrackTravelDirection.Forward
            ? TrackDeviceDirections.Forward : TrackDeviceDirections.Reverse;
        if ((device.Directions & direction) == 0) { return Unengaged(TrackDeviceStatus.WrongDirection); }

        bool timed = device.Profile.Domain == ProfileDomain.Time;
        double coordinate = timed ? device.AuthoredTime(input.TimeSeconds) : s;
        if (!double.IsFinite(coordinate)) { throw new ArithmeticException("Device profile time exceeds finite range."); }
        if (timed && device.Profile.Boundary == BoundaryPolicy.Reject)
        {
            if (coordinate < device.Profile.Minimum || coordinate > device.Profile.Maximum
                || coordinate == device.Profile.Minimum && input.TimeSide == EvaluationSide.Left
                || coordinate == device.Profile.Maximum && input.TimeSide == EvaluationSide.Right)
            { return Unengaged(TrackDeviceStatus.OutsideTimeProfile); }
        }
        EvaluationSide side = timed ? input.TimeSide : input.StationSide;
        ScalarJet jet = device.Profile.Evaluate(coordinate, side);
        double? onset = jet.DerivativeOrder == 0 ? null
            : timed ? jet.FirstDerivative : jet.FirstDerivative * input.VelocityMetresPerSecond;
        if (s == device.StartStationMetres && input.StationSide == EvaluationSide.Automatic
            && (jet.Value != 0 || onset != 0))
        { onset = null; }
        if (onset.HasValue && !double.IsFinite(onset.Value))
        { throw new ArithmeticException("Device acceleration onset exceeds finite range."); }

        double requested = device.Request switch
        {
            TrackDeviceRequest.CoordinateAcceleration => input.MassKilograms * jet.Value - input.GravityForceNewtons - input.OtherForceNewtons,
            TrackDeviceRequest.SpecificForce => input.MassKilograms * jet.Value - input.OtherForceNewtons,
            _ => input.MassKilograms * jet.Value
        };
        if (!double.IsFinite(requested)) { throw new ArithmeticException("Requested device force exceeds finite range."); }
        double limit = device.MaximumForceNewtons;
        double applied = System.Math.Clamp(requested, -limit, limit);
        int sign = (int)input.Direction;
        if (device.Kind is TrackDeviceKind.ChainLift or TrackDeviceKind.CableLift or TrackDeviceKind.Launch)
        { applied = sign * System.Math.Max(0, sign * applied); }
        else if (device.Kind is TrackDeviceKind.MagneticBrake or TrackDeviceKind.FrictionBrake or TrackDeviceKind.HoldingBrake)
        {
            if (input.VelocityMetresPerSecond == 0)
            {
                double externalForce = input.GravityForceNewtons + input.OtherForceNewtons;
                double holdingCapacity = System.Math.Abs(applied);
                applied = device.Kind == TrackDeviceKind.HoldingBrake
                    ? System.Math.Clamp(-externalForce, -holdingCapacity, holdingCapacity) : 0;
            }
            else { applied = sign * System.Math.Min(0, sign * applied); }
        }

        TrackDeviceStatus status = applied == requested ? TrackDeviceStatus.Applied : TrackDeviceStatus.ForceLimited;
        return new(device.Id, status, device.Request, jet.Value, onset, requested, applied);

        TrackDeviceSample Unengaged(TrackDeviceStatus status) => new(device.Id, status, device.Request, null, null, 0, 0);
    }

    private static void Validate(TrackDeviceInput input)
    {
        Check.Finite(input.TimeSeconds, nameof(input));
        Check.Finite(input.StationMetres, nameof(input));
        ArgumentOutOfRangeException.ThrowIfNegative(input.StationMetres);
        Check.Finite(input.VelocityMetresPerSecond, nameof(input));
        Check.Finite(input.MassKilograms, nameof(input));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(input.MassKilograms);
        Check.Finite(input.GravityForceNewtons, nameof(input));
        Check.Finite(input.OtherForceNewtons, nameof(input));
        if (!Enum.IsDefined(input.Direction) || !Enum.IsDefined(input.StationSide) || !Enum.IsDefined(input.TimeSide)
            || input.VelocityMetresPerSecond * (int)input.Direction < 0)
        { throw new ArgumentException("Supply a valid traversal direction and sided limits consistent with the motion.", nameof(input)); }
    }
}

/// <summary>Aggregate prescribed-path device force without per-device storage.</summary>
/// <param name="AppliedDeviceForceNewtons">Total modeled device force in N.</param>
/// <param name="AchievedAccelerationMetresPerSecondSquared">Net modeled coordinate acceleration.</param>
/// <param name="AchievedSpecificForceMetresPerSecondSquared">Net modeled non-gravitational acceleration.</param>
/// <param name="HasOverlapConflict">Whether the selected overlap rule prevented device engagement.</param>
public readonly record struct TrackDeviceForce(double AppliedDeviceForceNewtons,
    double AchievedAccelerationMetresPerSecondSquared, double AchievedSpecificForceMetresPerSecondSquared, bool HasOverlapConflict);
