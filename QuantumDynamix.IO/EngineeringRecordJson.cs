using System;
using System.Text.Json;
using System.Text.Json.Serialization;
using QuantumDynamix.Math;
using QuantumDynamix.Telemetry;

namespace QuantumDynamix.IO;

/// <summary>Metadata for a versioned accepted-record stream with SI values and a declared world datum.</summary>
public sealed record EngineeringRunHeader
{
    public int SchemaVersion { get; }
    public string RunId { get; }
    public string ModelRevision { get; }
    public string SolverConfigurationId { get; }
    public Vector3d WorldDatumMetres { get; }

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
    public const int SchemaVersion = 1;
    private static readonly JsonSerializerOptions Options = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        Converters = { new VectorConverter(), new QuaternionConverter(), new Int64StringConverter() }
    };

    public static string WriteHeader(EngineeringRunHeader header) =>
        JsonSerializer.Serialize(header ?? throw new ArgumentNullException(nameof(header)), Options);

    public static string WriteStep(AcceptedStepRecord record) =>
        JsonSerializer.Serialize(record ?? throw new ArgumentNullException(nameof(record)), Options);

    public static EngineeringRunHeader ReadHeader(string line) =>
        JsonSerializer.Deserialize<EngineeringRunHeader>(line, Options) ?? throw new JsonException("An engineering run header is required.");

    /// <summary>Reads one batch from a stream whose header has been validated.</summary>
    public static AcceptedStepRecord ReadStep(string line, EngineeringRunHeader header)
    {
        ArgumentNullException.ThrowIfNull(header);
        return JsonSerializer.Deserialize<AcceptedStepRecord>(line, Options) ?? throw new JsonException("An accepted step is required.");
    }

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
