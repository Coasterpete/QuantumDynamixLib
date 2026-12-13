using System;
using System.Text.Json;
using System.Text.Json.Serialization;
using System.Text.Json.Serialization.Metadata;
using QuantumDynamix.Math;
using QuantumDynamix.Telemetry;

namespace QuantumDynamix.IO;

/// <summary>Metadata for a versioned accepted-record stream with SI values and a declared world datum.</summary>
public sealed record EngineeringRunHeader
{
    /// <summary>Engineering record format revision.</summary>
    public int SchemaVersion { get; }
    /// <summary>Identifier linking records from one simulation run.</summary>
    public string RunId { get; }
    /// <summary>Revision of the engineering inputs.</summary>
    public string ModelRevision { get; }
    /// <summary>Identifier of the numerical configuration.</summary>
    public string SolverConfigurationId { get; }
    /// <summary>World reference point in metres.</summary>
    public Vector3d WorldDatumMetres { get; }

    /// <summary>Binds the schema, model, solver and world reference to a run.</summary>
    public EngineeringRunHeader(int schemaVersion, string runId, string modelRevision, string solverConfigurationId,
        Vector3d worldDatumMetres)
    {
        if (schemaVersion != EngineeringRecordJson.SchemaVersion)
        { throw new NotSupportedException($"Engineering record schema version {schemaVersion} is unsupported."); }
        ArgumentException.ThrowIfNullOrWhiteSpace(runId);
        ArgumentException.ThrowIfNullOrWhiteSpace(modelRevision);
        ArgumentException.ThrowIfNullOrWhiteSpace(solverConfigurationId);
        (SchemaVersion, RunId, ModelRevision, SolverConfigurationId, WorldDatumMetres) =
            (schemaVersion, runId, modelRevision, solverConfigurationId, worldDatumMetres);
    }
}

/// <summary>Versioned JSON Lines interchange for accepted engineering records.</summary>
/// <remarks>A recording begins with a header line followed by one accepted batch per line. Write the returned lines
/// as UTF-8 with a line terminator. IDs represented by Int64 values use lossless decimal strings.
/// A truncated final line fails to parse without invalidating earlier complete records.</remarks>
public static class EngineeringRecordJson
{
    /// <summary>Engineering record format revision.</summary>
    public const int SchemaVersion = 1;
    private static readonly JsonSerializerOptions Options = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        AllowDuplicateProperties = false,
        RespectNullableAnnotations = true,
        RespectRequiredConstructorParameters = true,
        TypeInfoResolver = new DefaultJsonTypeInfoResolver { Modifiers = { RequireFields } },
        Converters = { new VectorConverter(), new QuaternionConverter(), new Int64StringConverter() }
    };

    // Apply presence checks only to this interchange. Positional sample structs
    // otherwise deserialize missing properties as their CLR zero values.
    private static void RequireFields(JsonTypeInfo type)
    {
        if (type.Kind != JsonTypeInfoKind.Object) { return; }
        foreach (var property in type.Properties)
        {
            if (property.Set is not null && property.Name is not ("before" or "after" or "contactResultants"))
            { property.IsRequired = true; }
        }
    }

    /// <summary>Serializes the validated run metadata to JSON.</summary>
    public static string WriteHeader(EngineeringRunHeader header) =>
        JsonSerializer.Serialize(header ?? throw new ArgumentNullException(nameof(header)), Options);

    /// <summary>Serializes one accepted interval and its endpoint to JSON.</summary>
    public static string WriteStep(AcceptedStepRecord record) =>
        JsonSerializer.Serialize(record ?? throw new ArgumentNullException(nameof(record)), Options);

    /// <summary>Parses the run header and rejects absent required fields including the datum.</summary>
    public static EngineeringRunHeader ReadHeader(string line) =>
        JsonSerializer.Deserialize<EngineeringRunHeader>(line, Options) ?? throw new JsonException("An engineering run header is required.");

    /// <summary>Reads one batch from a stream whose header has been validated.</summary>
    public static AcceptedStepRecord ReadStep(string line, EngineeringRunHeader header)
    {
        ArgumentNullException.ThrowIfNull(header);
        var step = JsonSerializer.Deserialize<StepLine>(line, Options) ?? throw new JsonException("An accepted step is required.");
        var s = step.Snapshot;
        var snapshot = new EngineeringSnapshot(s.TimeSeconds, s.TopologyRevision, s.Fidelity,
            s.Bodies, s.Wheels, s.Contacts, s.Devices, s.Air, s.Vibration);
        return new(step.Sequence, step.StartTimeSeconds, snapshot, step.Events, step.ContactLoads, step.ContactResultants);
    }

    // In-memory callers can omit empty collections. On the wire they must
    // be explicit arrays, except for resultants added during schema 1.
    private sealed record StepLine(long Sequence, double StartTimeSeconds, SnapshotLine Snapshot,
        EngineeringEvent[] Events, EngineeringContactLoad[] ContactLoads,
        EngineeringContactResultant[] ContactResultants = null!);

    private sealed record SnapshotLine(double TimeSeconds, long TopologyRevision, EngineeringFidelity Fidelity,
        EngineeringBodySample[] Bodies, EngineeringWheelSample[] Wheels, EngineeringContactSample[] Contacts,
        EngineeringDeviceSample[] Devices, EngineeringAirSample[] Air, EngineeringVibrationSample[] Vibration);

    private sealed class VectorConverter : JsonConverter<Vector3d>
    {
        public override Vector3d Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
        {
            double[] values = JsonSerializer.Deserialize<double[]>(ref reader, options) ?? [];
            if (values.Length != 3) { throw new JsonException("A vector requires three components."); }
            return new(values[0], values[1], values[2]);
        }

        public override void Write(Utf8JsonWriter writer, Vector3d value, JsonSerializerOptions options)
        {
            writer.WriteStartArray();
            writer.WriteNumberValue(value.X);
            writer.WriteNumberValue(value.Y);
            writer.WriteNumberValue(value.Z);
            writer.WriteEndArray();
        }
    }

    private sealed class QuaternionConverter : JsonConverter<Quaterniond>
    {
        public override Quaterniond Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
        {
            double[] values = JsonSerializer.Deserialize<double[]>(ref reader, options) ?? [];
            if (values.Length != 4) { throw new JsonException("A quaternion requires four scalar-first components."); }
            return new(values[0], values[1], values[2], values[3]);
        }

        public override void Write(Utf8JsonWriter writer, Quaterniond value, JsonSerializerOptions options)
        {
            writer.WriteStartArray();
            writer.WriteNumberValue(value.W);
            writer.WriteNumberValue(value.X);
            writer.WriteNumberValue(value.Y);
            writer.WriteNumberValue(value.Z);
            writer.WriteEndArray();
        }
    }

    private sealed class Int64StringConverter : JsonConverter<long>
    {
        public override long Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options) =>
            reader.TokenType == JsonTokenType.String && long.TryParse(reader.GetString(),
                System.Globalization.NumberStyles.AllowLeadingSign, System.Globalization.CultureInfo.InvariantCulture, out long value)
                ? value : throw new JsonException("An Int64 value requires a decimal string.");

        public override void Write(Utf8JsonWriter writer, long value, JsonSerializerOptions options) =>
            writer.WriteStringValue(value.ToString(System.Globalization.CultureInfo.InvariantCulture));
    }
}
