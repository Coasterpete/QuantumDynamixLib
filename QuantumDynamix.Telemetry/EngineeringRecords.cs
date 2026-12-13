using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Serialization;
using QuantumDynamix.Math;

namespace QuantumDynamix.Telemetry;

/// <summary>Availability and identifiability of one engineering channel.</summary>
public enum EngineeringValidity
{
    /// <summary>No value is supplied.</summary>
    Unavailable,
    /// <summary>A value is supplied, including an explicit zero.</summary>
    Valid,
    /// <summary>Evidence is insufficient to determine the requested quantity.</summary>
    Unresolved,
    /// <summary>The available constraints do not determine a single value.</summary>
    Indeterminate
}

/// <summary>Basis of a reported engineering result. A sampled result carries no continuous enclosure.</summary>
public enum EngineeringEvidence
{
    /// <summary>No evidence class was declared.</summary>
    Unspecified,
    /// <summary>Numerical estimate without a guaranteed enclosure.</summary>
    NumericalEstimate,
    /// <summary>Evidence at discrete samples only.</summary>
    Sampled,
    /// <summary>An enclosing bound for the declared model and domain.</summary>
    ConservativeBound,
    /// <summary>Value obtained from measurement.</summary>
    Measured
}

/// <summary>Model level used to produce the recorded snapshot.</summary>
public enum EngineeringFidelity
{
    /// <summary>Prescribed path motion.</summary>
    LevelA,
    /// <summary>Kinematic vehicle placement on the route.</summary>
    LevelB,
    /// <summary>Physical vehicle model. This label alone does not establish qualification.</summary>
    LevelC
}

/// <summary>A value and its validity. The default is unavailable. Valid zero is represented explicitly.</summary>
public readonly record struct EngineeringValue<T> where T : struct
{
    /// <summary>Whether the channel carries an identified value.</summary>
    public EngineeringValidity Validity { get; }
    /// <summary>Stored channel value only when valid.</summary>
    public T? Value { get; }
    /// <summary>Basis for the reported quantity.</summary>
    public EngineeringEvidence Evidence { get; }
    /// <summary>Optional explanation of the channel state.</summary>
    public string? Reason { get; }

    /// <summary>Requires a value exactly when validity indicates a valid channel.</summary>
    [JsonConstructor]
    public EngineeringValue(EngineeringValidity validity, T? value, EngineeringEvidence evidence = EngineeringEvidence.Unspecified,
        string? reason = null)
    {
        if (!Enum.IsDefined(validity) || !Enum.IsDefined(evidence) || (validity == EngineeringValidity.Valid) != value.HasValue)
        { throw new ArgumentException("Exactly a valid channel must carry a value."); }
        if (value is double number && !double.IsFinite(number))
        { throw new ArgumentOutOfRangeException(nameof(value)); }
        (Validity, Value, Evidence, Reason) = (validity, value, evidence, reason);
    }

    /// <summary>Creates a valid channel with the supplied value and evidence class.</summary>
    public static EngineeringValue<T> FromValue(T value, EngineeringEvidence evidence = EngineeringEvidence.Unspecified) =>
        new(EngineeringValidity.Valid, value, evidence);
}

/// <summary>World pose and derivatives at one body reference point. Orientation maps local axes to world axes.</summary>
public readonly record struct EngineeringBodySample(string BodyId, Vector3d WorldPositionMetres, Quaterniond Orientation,
    Vector3d WorldLinearVelocityMetresPerSecond, Vector3d WorldAngularVelocityRadiansPerSecond);

/// <summary>Wheel rotation around its declared positive bearing axis.</summary>
public readonly record struct EngineeringWheelSample(string WheelId, string CarrierId,
    EngineeringValue<double> SpinRadiansPerSecond, EngineeringValue<double> AccumulatedRadians);

/// <summary>An accepted instantaneous contact observation. Relative velocity is wheel material minus rail material.</summary>
public readonly record struct EngineeringContactSample(string ContactId, string WheelId, string RailId,
    EngineeringValue<double> GapMetres, EngineeringValue<Vector3d> WorldTangentialSlipMetresPerSecond,
    EngineeringValue<Vector3d> WorldInstantaneousForceNewtons);

/// <summary>Achieved and requested basic device effort in its declared positive direction.</summary>
public readonly record struct EngineeringDeviceSample(string DeviceId, EngineeringValue<double> RequestedForceNewtons,
    EngineeringValue<double> AchievedForceNewtons, EngineeringValue<bool> Engaged,
    EngineeringValue<double> ActuatorPositionMetres);

/// <summary>A body point's world-axis velocity relative to air, in metres per second.</summary>
public readonly record struct EngineeringAirSample(string PointId, EngineeringValue<Vector3d> RelativeVelocityMetresPerSecond);

/// <summary>Structural acceleration at a declared material point and its verified passband, where available.</summary>
public readonly record struct EngineeringVibrationSample(string PointId, string StructuralModelId,
    EngineeringValue<Vector3d> WorldAccelerationMetresPerSecondSquared,
    EngineeringValue<double> MaximumVerifiedFrequencyHertz);

/// <summary>Accepted point samples at one simulation time and topology revision.</summary>
/// <remarks>Values are post-event at a discontinuity. Treat adjacent samples as point data.
/// Interpolation requires a channel-specific contract covering both samples and the interval between them.</remarks>
public sealed class EngineeringSnapshot
{
    /// <summary>Simulation timestamp in seconds.</summary>
    public double TimeSeconds { get; }
    /// <summary>Revision of the topology used by this snapshot.</summary>
    public long TopologyRevision { get; }
    /// <summary>Model level used for this observation.</summary>
    public EngineeringFidelity Fidelity { get; }
    /// <summary>Accepted body observations in world coordinates.</summary>
    public IReadOnlyList<EngineeringBodySample> Bodies { get; }
    /// <summary>Wheel spin and phase observations for this timestamp.</summary>
    public IReadOnlyList<EngineeringWheelSample> Wheels { get; }
    /// <summary>Contact observations for this timestamp.</summary>
    public IReadOnlyList<EngineeringContactSample> Contacts { get; }
    /// <summary>Accepted device observations.</summary>
    public IReadOnlyList<EngineeringDeviceSample> Devices { get; }
    /// <summary>Air channel observations at the snapshot time.</summary>
    public IReadOnlyList<EngineeringAirSample> Air { get; }
    /// <summary>Vibration channel observations at the snapshot time.</summary>
    public IReadOnlyList<EngineeringVibrationSample> Vibration { get; }

    /// <summary>Copies observations for one accepted simulation time and topology revision.</summary>
    public EngineeringSnapshot(double timeSeconds, long topologyRevision, EngineeringFidelity fidelity,
        IReadOnlyList<EngineeringBodySample>? bodies = null, IReadOnlyList<EngineeringWheelSample>? wheels = null,
        IReadOnlyList<EngineeringContactSample>? contacts = null, IReadOnlyList<EngineeringDeviceSample>? devices = null,
        IReadOnlyList<EngineeringAirSample>? air = null, IReadOnlyList<EngineeringVibrationSample>? vibration = null)
    {
        ValidateTime(timeSeconds, nameof(timeSeconds));
        ArgumentOutOfRangeException.ThrowIfNegative(topologyRevision);
        if (!Enum.IsDefined(fidelity)) { throw new ArgumentOutOfRangeException(nameof(fidelity)); }
        TimeSeconds = timeSeconds;
        TopologyRevision = topologyRevision;
        Fidelity = fidelity;
        Bodies = Copy(bodies, row => row.BodyId);
        Wheels = Copy(wheels, row => row.WheelId);
        Contacts = Copy(contacts, row => row.ContactId);
        Devices = Copy(devices, row => row.DeviceId);
        Air = Copy(air, row => row.PointId);
        Vibration = Copy(vibration, row => row.PointId);
        foreach (var body in Bodies)
        {
            if (body.Orientation == default) { throw new ArgumentException("A recorded orientation must be nonzero.", nameof(bodies)); }
        }
        foreach (var wheel in Wheels) { ArgumentException.ThrowIfNullOrWhiteSpace(wheel.CarrierId); }
        foreach (var contact in Contacts)
        {
            ArgumentException.ThrowIfNullOrWhiteSpace(contact.WheelId);
            ArgumentException.ThrowIfNullOrWhiteSpace(contact.RailId);
        }
        foreach (var sample in Vibration)
        {
            ArgumentException.ThrowIfNullOrWhiteSpace(sample.StructuralModelId);
            if (sample.MaximumVerifiedFrequencyHertz.Value is <= 0)
            { throw new ArgumentException("A verified maximum frequency must be positive.", nameof(vibration)); }
        }
    }

    internal static void ValidateTime(double time, string parameter)
    {
        if (!double.IsFinite(time) || time < 0) { throw new ArgumentOutOfRangeException(parameter); }
    }

    private static IReadOnlyList<T> Copy<T>(IReadOnlyList<T>? source, Func<T, string> identify)
    {
        if (source is null || source.Count == 0) { return Array.Empty<T>(); }
        T[] copy = source.ToArray();
        var ids = new HashSet<string>(StringComparer.Ordinal);
        foreach (T item in copy)
        {
            string id = identify(item);
            if (string.IsNullOrWhiteSpace(id) || !ids.Add(id))
            { throw new ArgumentException("Sample identifiers must be nonblank and unique in each channel.", nameof(source)); }
        }
        return Array.AsReadOnly(copy);
    }
}

/// <summary>Ordering phase within a same-time event pass.</summary>
public enum EngineeringEventPhase
{
    /// <summary>Observation before protected-state processing.</summary>
    Observation,
    /// <summary>Update of protected operational state.</summary>
    ProtectedState,
    /// <summary>Command processing after protected-state updates.</summary>
    Command,
    /// <summary>Observed command outcome.</summary>
    Outcome
}

/// <summary>A discrete event with stable source ID, phase, and within-phase order at a simulation time.</summary>
/// <remarks>Pass starts at zero. Later passes represent additional same-time work caused by an earlier pass.
/// A velocity or force discontinuity can carry the explicit pre-event and post-event vector values.</remarks>
public readonly record struct EngineeringEvent(double TimeSeconds, int Pass, EngineeringEventPhase Phase, long Order,
    string SourceId, string Kind, EngineeringValue<Vector3d> Before = default, EngineeringValue<Vector3d> After = default);

/// <summary>A contact impulse and interval-average force accumulated over the step's (start, end] interval.</summary>
/// <remarks>Both vectors use world axes. Impulse is in N*s and average force is in N.</remarks>
public readonly record struct EngineeringContactLoad(string ContactId, EngineeringValue<Vector3d> WorldImpulseNewtonSeconds,
    EngineeringValue<Vector3d> WorldAverageForceNewtons);

/// <summary>An interval contact resultant for a declared group of contacts or a complete assembly.</summary>
/// <remarks>Identify the grouping in the run's model metadata. A resultant can be valid even when individual
/// reactions are indeterminate. Linear impulse is in N*s, angular impulse about the stated world datum
/// is in N*m*s, and average force over the accepted interval is in N.</remarks>
public readonly record struct EngineeringContactResultant(string GroupId, Vector3d WorldMomentDatumMetres,
    EngineeringValue<Vector3d> WorldImpulseNewtonSeconds, EngineeringValue<Vector3d> WorldAngularImpulseNewtonMetreSeconds,
    EngineeringValue<Vector3d> WorldAverageForceNewtons);

/// <summary>An immutable accepted interval and the point state on its post-event side.</summary>
public sealed class AcceptedStepRecord
{
    /// <summary>Nonnegative record sequence number.</summary>
    public long Sequence { get; }
    /// <summary>Start time in seconds.</summary>
    public double StartTimeSeconds { get; }
    /// <summary>Accepted endpoint and its simulation timestamp.</summary>
    public EngineeringSnapshot Snapshot { get; }
    /// <summary>Events ordered by time, pass, phase and order in the open-start, closed-end interval.</summary>
    public IReadOnlyList<EngineeringEvent> Events { get; }
    /// <summary>Individual world impulses in NÂ·s and interval-average forces in N with independent validity.</summary>
    public IReadOnlyList<EngineeringContactLoad> ContactLoads { get; }
    /// <summary>Grouped world resultants with validity independent of individual reactions.</summary>
    public IReadOnlyList<EngineeringContactResultant> ContactResultants { get; }

    /// <summary>Copies the accepted interval data and checks event ordering and load identities.</summary>
    public AcceptedStepRecord(long sequence, double startTimeSeconds, EngineeringSnapshot snapshot,
        IReadOnlyList<EngineeringEvent>? events = null, IReadOnlyList<EngineeringContactLoad>? contactLoads = null)
        : this(sequence, startTimeSeconds, snapshot, events, contactLoads, null) { }

    /// <summary>Copies the accepted interval data and checks event ordering and load identities.</summary>
    [JsonConstructor]
    public AcceptedStepRecord(long sequence, double startTimeSeconds, EngineeringSnapshot snapshot,
        IReadOnlyList<EngineeringEvent>? events, IReadOnlyList<EngineeringContactLoad>? contactLoads,
        IReadOnlyList<EngineeringContactResultant>? contactResultants)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(sequence);
        ArgumentNullException.ThrowIfNull(snapshot);
        EngineeringSnapshot.ValidateTime(startTimeSeconds, nameof(startTimeSeconds));
        if (!(snapshot.TimeSeconds > startTimeSeconds))
        { throw new ArgumentException("An accepted interval must advance the clock.", nameof(snapshot)); }
        Sequence = sequence;
        StartTimeSeconds = startTimeSeconds;
        Snapshot = snapshot;
        EngineeringEvent[] ordered = events?.ToArray() ?? [];
        (double, int, EngineeringEventPhase, long) last = (startTimeSeconds, -1, default, -1);
        foreach (var item in ordered)
        {
            var key = (item.TimeSeconds, item.Pass, item.Phase, item.Order);
            if (!double.IsFinite(item.TimeSeconds) || item.TimeSeconds <= startTimeSeconds || item.TimeSeconds > snapshot.TimeSeconds
                || item.Pass < 0 || !Enum.IsDefined(item.Phase) || item.Order < 0 || key.CompareTo(last) <= 0)
            { throw new ArgumentException("Events must be strictly ordered within the accepted interval.", nameof(events)); }
            ArgumentException.ThrowIfNullOrWhiteSpace(item.SourceId);
            ArgumentException.ThrowIfNullOrWhiteSpace(item.Kind);
            last = key;
        }
        Events = Array.AsReadOnly(ordered);
        var loads = contactLoads?.ToArray() ?? [];
        var contactIds = new HashSet<string>(StringComparer.Ordinal);
        foreach (var load in loads)
        {
            if (string.IsNullOrWhiteSpace(load.ContactId) || !contactIds.Add(load.ContactId))
            { throw new ArgumentException("Interval contact loads must have unique and nonblank IDs.", nameof(contactLoads)); }
        }
        ContactLoads = Array.AsReadOnly(loads);
        var resultants = contactResultants?.ToArray() ?? [];
        var groupIds = new HashSet<string>(StringComparer.Ordinal);
        foreach (var resultant in resultants)
        {
            if (string.IsNullOrWhiteSpace(resultant.GroupId) || !groupIds.Add(resultant.GroupId))
            { throw new ArgumentException("Contact resultants must have unique and nonblank group IDs.", nameof(contactResultants)); }
        }
        ContactResultants = Array.AsReadOnly(resultants);
    }
}
