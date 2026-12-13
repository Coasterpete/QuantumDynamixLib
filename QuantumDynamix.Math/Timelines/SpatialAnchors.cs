using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using QuantumDynamix.Math.Functions;

namespace QuantumDynamix.Math.Timelines;

/// <summary>Resolved station snapshot. Stable feature identities are independent of station-table samples.</summary>
public sealed class FeatureStations
{
    /// <summary>Named locations on the distance axis in metres.</summary>
    public IReadOnlyDictionary<string, double> Stations { get; }
    /// <summary>Copies unique ordinal feature identifiers with nonnegative stations in metres.</summary>
    public FeatureStations(IEnumerable<KeyValuePair<string, double>> stations)
    {
        ArgumentNullException.ThrowIfNull(stations);
        var values = new Dictionary<string, double>(StringComparer.Ordinal);
        foreach (var item in stations)
        {
            if (string.IsNullOrWhiteSpace(item.Key) || !double.IsFinite(item.Value) || item.Value < 0 || !values.TryAdd(item.Key, item.Value))
            { throw new ArgumentException("Feature IDs must be unique and nonblank, with finite nonnegative stations.", nameof(stations)); }
        }
        Stations = new ReadOnlyDictionary<string, double>(values);
    }
    /// <summary>Resolves authored references using the supplied feature locations.</summary>
    public double Resolve(string id) => Stations.TryGetValue(id, out double station) ? station : throw new KeyNotFoundException($"Unresolved authored feature '{id}'.");
}

/// <summary>Coordinate convention for positioning a spatial keyframe.</summary>
public enum SpatialAnchorKind
{
    /// <summary>Interpolates between two feature stations.</summary>
    FeatureRelative,
    /// <summary>Uses a distance independent of feature movement.</summary>
    FixedDistance
}

/// <summary>Fixed or feature-relative location along a distance axis.</summary>
public sealed record SpatialAnchor
{
    /// <summary>Whether the anchor uses distance or feature interpolation.</summary>
    public SpatialAnchorKind Kind { get; }
    /// <summary>Reference at fraction zero.</summary>
    public string? StartFeature { get; }
    /// <summary>Reference at fraction one.</summary>
    public string? EndFeature { get; }
    /// <summary>Dimensionless position between feature stations.</summary>
    public double Fraction { get; }
    /// <summary>Distance in metres.</summary>
    public double Distance { get; }
    private SpatialAnchor(SpatialAnchorKind kind, string? start, string? end, double fraction, double distance)
    { Kind = kind; StartFeature = start; EndFeature = end; Fraction = fraction; Distance = distance; }

    /// <summary>Defines a position as a fraction of the span between named features.</summary>
    public static SpatialAnchor BetweenFeatures(string start, string end, double fraction)
    {
        if (string.IsNullOrWhiteSpace(start) || string.IsNullOrWhiteSpace(end) || start == end) { throw new ArgumentException("Supply two distinct stable feature IDs."); }
        if (!double.IsFinite(fraction) || fraction < 0 || fraction > 1) { throw new ArgumentOutOfRangeException(nameof(fraction)); }
        return new(SpatialAnchorKind.FeatureRelative, start, end, fraction, 0);
    }
    /// <summary>Defines a location directly in metres.</summary>
    public static SpatialAnchor AtDistance(double metres)
    {
        if (!double.IsFinite(metres) || metres < 0) { throw new ArgumentOutOfRangeException(nameof(metres)); }
        return new(SpatialAnchorKind.FixedDistance, null, null, 0, metres);
    }
    /// <summary>Resolves authored references using the supplied feature locations.</summary>
    public double Resolve(FeatureStations features)
    {
        ArgumentNullException.ThrowIfNull(features);
        if (Kind == SpatialAnchorKind.FixedDistance) { return Distance; }
        double a = features.Resolve(StartFeature!);
        double b = features.Resolve(EndFeature!);
        if (!(b > a)) { throw new InvalidOperationException("Anchor features must resolve in increasing station order."); }
        return a + Fraction * (b - a);
    }
}

/// <summary>A spatially referenced value and its outgoing transition.</summary>
/// <param name="Anchor">Rule for resolving the keyframe station.</param>
/// <param name="Value">Scalar value at the specified coordinate in the channel units.</param>
/// <param name="EasingToNext">Normalized transition toward the following keyframe.</param>
public sealed record AnchoredKeyframe(SpatialAnchor Anchor, double Value, IScalarFunction? EasingToNext = null);

/// <summary>Authored anchors are retained; resolving after a geometry edit creates a new timeline snapshot.</summary>
public sealed class AnchoredTimeline
{
    /// <summary>Authored keys before spatial resolution.</summary>
    public IReadOnlyList<AnchoredKeyframe> Keyframes { get; }
    /// <summary>Out-of-range evaluation policy.</summary>
    public BoundaryPolicy Boundary { get; }
    /// <summary>Retains spatial keys and a boundary rule for later station resolution.</summary>
    public AnchoredTimeline(IEnumerable<AnchoredKeyframe> keyframes, BoundaryPolicy boundary = BoundaryPolicy.Reject)
    {
        ArgumentNullException.ThrowIfNull(keyframes);
        AnchoredKeyframe[] keys = keyframes.ToArray();
        if (keys.Length < 2 || keys.Any(k => k is null || k.Anchor is null || !double.IsFinite(k.Value)))
        { throw new ArgumentException("Supply at least two finite anchored keys.", nameof(keyframes)); }
        if (!Enum.IsDefined(boundary)) { throw new ArgumentOutOfRangeException(nameof(boundary)); }
        Keyframes = Array.AsReadOnly(keys);
        Boundary = boundary;
    }
    /// <summary>Resolves authored references using the supplied feature locations.</summary>
    public ScalarTimeline Resolve(FeatureStations features)
    {
        ArgumentNullException.ThrowIfNull(features);
        return new(ProfileDomain.Distance, Keyframes.Zip(Keyframes.Skip(1), (a, b) =>
            FunctionSegment.Transition(a.Anchor.Resolve(features), b.Anchor.Resolve(features), a.Value, b.Value, a.EasingToNext)), Boundary);
    }
}
