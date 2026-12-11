using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Serialization;
using QuantumDynamix.Math;

namespace QuantumDynamix.Telemetry;

public enum EngineeringValidity { Unavailable, Valid, Unresolved, Indeterminate }

/// <summary>Basis of a reported engineering result. A sampled result carries no continuous enclosure.</summary>
public enum EngineeringEvidence { Unspecified, NumericalEstimate, Sampled, ConservativeBound, Measured }

public enum EngineeringFidelity { LevelA, LevelB, LevelC }

/// <summary>A value and its validity. The default is unavailable. Valid zero is represented explicitly.</summary>
public readonly record struct EngineeringValue<T> where T : struct
{
    public EngineeringValidity Validity { get; }
    public T? Value { get; }
    public EngineeringEvidence Evidence { get; }
    public string? Reason { get; }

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
    public double TimeSeconds { get; }
    public long TopologyRevision { get; }
    public EngineeringFidelity Fidelity { get; }
    public IReadOnlyList<EngineeringBodySample> Bodies { get; }
    public IReadOnlyList<EngineeringWheelSample> Wheels { get; }
    public IReadOnlyList<EngineeringContactSample> Contacts { get; }
    public IReadOnlyList<EngineeringDeviceSample> Devices { get; }
    public IReadOnlyList<EngineeringAirSample> Air { get; }
    public IReadOnlyList<EngineeringVibrationSample> Vibration { get; }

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

public enum EngineeringEventPhase { Observation, ProtectedState, Command, Outcome }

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
    public long Sequence { get; }
    public double StartTimeSeconds { get; }
    public EngineeringSnapshot Snapshot { get; }
    public IReadOnlyList<EngineeringEvent> Events { get; }
    public IReadOnlyList<EngineeringContactLoad> ContactLoads { get; }
    public IReadOnlyList<EngineeringContactResultant> ContactResultants { get; }

    public AcceptedStepRecord(long sequence, double startTimeSeconds, EngineeringSnapshot snapshot,
        IReadOnlyList<EngineeringEvent>? events = null, IReadOnlyList<EngineeringContactLoad>? contactLoads = null)
        : this(sequence, startTimeSeconds, snapshot, events, contactLoads, null) { }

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
