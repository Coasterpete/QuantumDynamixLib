using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Geometry;

/// <summary>A sphere or a local solid box carried around a swept reference point.</summary>
/// <remarks>For a box, enclosing and contained spheres bound the occupied geometry for every orientation.</remarks>
public readonly struct ClearanceEnvelope
{
    private ClearanceEnvelope(double outer, double? inner, AxisAlignedBox3d? box)
    { EnclosingRadius = outer; ContainedRadius = inner; LocalBox = box; }

    /// <summary>Creates a spherical envelope with a nonnegative finite radius in metres.</summary>
    public static ClearanceEnvelope Sphere(double radiusMetres)
    {
        if (!double.IsFinite(radiusMetres) || radiusMetres < 0) { throw new ArgumentOutOfRangeException(nameof(radiusMetres)); }
        return new(radiusMetres, radiusMetres, null);
    }

    /// <summary>Creates a local solid box, rotated about the reference point during a sweep.</summary>
    public static ClearanceEnvelope Box(AxisAlignedBox3d box)
    {
        double outer = EnclosedVector.FromBox(box).Norm().High;
        if (!double.IsFinite(outer)) { throw new ArithmeticException("The envelope radius exceeds finite range."); }
        double? inner = box.Contains(default) ? System.Math.Min(
            System.Math.Min(-box.Minimum.X, box.Maximum.X),
            System.Math.Min(System.Math.Min(-box.Minimum.Y, box.Maximum.Y), System.Math.Min(-box.Minimum.Z, box.Maximum.Z))) : null;
        return new(outer, inner, box);
    }

    /// <summary>Gets an orientation-independent enclosing radius in metres.</summary>
    public double EnclosingRadius { get; }
    /// <summary>Gets the radius of an orientation-independent contained sphere, when one is available.</summary>
    public double? ContainedRadius { get; }
    /// <summary>Gets the supplied box in local axes, or null for a spherical envelope.</summary>
    public AxisAlignedBox3d? LocalBox { get; }
}

/// <summary>A static geometric envelope swept over an authoritative spline reference.</summary>
public sealed class ClearanceSweep
{
    /// <summary>Creates a sweep. An optional arc-length map supplies diagnostic station coordinates.</summary>
    public ClearanceSweep(string id, SplineCurve3d reference, ClearanceEnvelope envelope, ArcLengthMap? stations = null)
    {
        ArgumentNullException.ThrowIfNull(reference);
        if (string.IsNullOrWhiteSpace(id) || stations is not null && !ReferenceEquals(stations.Curve, reference))
        { throw new ArgumentException("Supply a nonblank ID and, if needed, a map for the same reference curve."); }
        Id = id; Reference = reference; Envelope = envelope; Stations = stations;
    }
    /// <summary>Gets the stable object ID used for reported pairs and exclusions.</summary>
    public string Id { get; }
    /// <summary>Gets the swept reference curve.</summary>
    public SplineCurve3d Reference { get; }
    /// <summary>Gets the local passenger, vehicle, track or support section envelope.</summary>
    public ClearanceEnvelope Envelope { get; }
    /// <summary>Gets the optional station map for witnesses.</summary>
    public ArcLengthMap? Stations { get; }

    /// <summary>Returns conservative sweep boxes covering all motion and rotations over each sided reference span.</summary>
    public SplineBoundsResult SweptBounds(double uncertaintyMetres = 0, GeometryBudget? budget = null,
        CancellationToken cancellationToken = default)
    {
        if (!double.IsFinite(uncertaintyMetres) || uncertaintyMetres < 0)
        { throw new ArgumentOutOfRangeException(nameof(uncertaintyMetres)); }
        var source = SplineMeasurements.Bounds(Reference, budget, cancellationToken);
        try
        {
            double radius = (Interval.Point(Envelope.EnclosingRadius) + Interval.Point(uncertaintyMetres)).High;
            return new(source.Stop, source.Regions.Select(item => item with { Bounds = item.Bounds.Expand(radius) }).ToArray(),
                source.WorkUsed);
        }
        catch (ArithmeticException) { return new(GeometryStop.NumericalFailure, [], source.WorkUsed); }
        catch (ArgumentOutOfRangeException) { return new(GeometryStop.NumericalFailure, [], source.WorkUsed); }
    }
}

/// <summary>An exact world-axis solid obstacle box with a stable identifier.</summary>
public readonly record struct ClearanceObstacle(string Id, AxisAlignedBox3d SolidBox);

/// <summary>A pair explicitly excluded from screening. Order is immaterial.</summary>
public readonly record struct ClearanceExclusion(string FirstId, string SecondId);

/// <summary>Clearance acceptance, uncertainty and bounded-query settings.</summary>
public sealed class ClearanceSettings
{
    private readonly HashSet<(string, string)> excluded;
    /// <summary>Creates clearance settings in metres. Adjacent, attached and same-track objects are screened unless explicitly excluded.</summary>
    public ClearanceSettings(double requiredGapMetres, double uncertaintyMetres, double distanceToleranceMetres,
        IEnumerable<ClearanceExclusion>? exclusions = null, GeometryBudget? budget = null)
    {
        if (requiredGapMetres < 0 || uncertaintyMetres < 0 || !(distanceToleranceMetres > 0)
            || !double.IsFinite(requiredGapMetres) || !double.IsFinite(uncertaintyMetres) || !double.IsFinite(distanceToleranceMetres))
        { throw new ArgumentOutOfRangeException(nameof(requiredGapMetres)); }
        var pairs = exclusions?.ToArray() ?? [];
        excluded = new();
        foreach (ClearanceExclusion pair in pairs)
        {
            if (string.IsNullOrWhiteSpace(pair.FirstId) || string.IsNullOrWhiteSpace(pair.SecondId))
            { throw new ArgumentException("An exclusion requires two meaningful IDs.", nameof(exclusions)); }
            excluded.Add(Sort(pair.FirstId, pair.SecondId));
        }
        RequiredGap = requiredGapMetres; Uncertainty = uncertaintyMetres; DistanceTolerance = distanceToleranceMetres; Budget = budget;
        Exclusions = Array.AsReadOnly(pairs);
    }
    /// <summary>Gets the required gap in metres, including an allowed boundary at equality.</summary>
    public double RequiredGap { get; }
    /// <summary>Gets the combined uncertainty allowance in metres.</summary>
    public double Uncertainty { get; }
    /// <summary>Gets the requested tolerance for the center-distance bracket.</summary>
    public double DistanceTolerance { get; }
    /// <summary>Gets the work budget for each screening query.</summary>
    public GeometryBudget? Budget { get; }
    /// <summary>Gets the caller's explicitly excluded pairs.</summary>
    public IReadOnlyList<ClearanceExclusion> Exclusions { get; }
    internal bool IsExcluded(string a, string b) => excluded.Contains(Sort(a, b));
    private static (string, string) Sort(string a, string b) => StringComparer.Ordinal.Compare(a, b) <= 0 ? (a, b) : (b, a);
}

/// <summary>Physical interpretation of a static clearance screen.</summary>
public enum ClearanceStatus
{
    /// <summary>Conservative separation meets the requested margin over the entire domain.</summary>
    ResolvedClear,
    /// <summary>Contained solid geometry was proved to interfere at a witness.</summary>
    DetectedInterference,
    /// <summary>The resolved center search and envelope bounds admit a margin violation.</summary>
    PossibleInterference,
    /// <summary>Some relevant parameter coverage remains unresolved.</summary>
    Unresolved,
    /// <summary>A necessary finite enclosure failed.</summary>
    InvalidGeometry,
    /// <summary>The pair was explicitly excluded by ID.</summary>
    Excluded
}

/// <summary>Both reference points and any corresponding heartline station estimates.</summary>
public readonly record struct ClearanceWitness(DistanceWitness Points, double? FirstStationMetres, double? SecondStationMetres);

/// <summary>Static clearance screening result, including margin and coverage diagnostics.</summary>
public readonly record struct GeometricClearanceResult(string FirstId, string SecondId, ClearanceStatus Status,
    double? MarginLowerBound, double? MarginUpperBound, ClearanceWitness? Witness, GeometryDistanceResult? Search);

/// <summary>Conservative static envelope screening, independent of rendering and vehicle simulation.</summary>
public static class GeometricClearance
{
    /// <summary>Screens two swept envelopes, including different regions of one track.</summary>
    public static GeometricClearanceResult Screen(ClearanceSweep first, ClearanceSweep second,
        ClearanceSettings settings, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(settings);
        if (settings.IsExcluded(first.Id, second.Id))
        { return new(first.Id, second.Id, ClearanceStatus.Excluded, null, null, null, null); }
        var result = SplineProximity.MinimumDistance(first.Reference, second.Reference, settings.DistanceTolerance,
            settings.Budget, cancellationToken);
        return Classify(first, second.Id, second.Envelope, second.Stations, settings, result);
    }

    /// <summary>Screens a sweep against an exact solid axis-aligned obstacle.</summary>
    public static GeometricClearanceResult Screen(ClearanceSweep sweep, ClearanceObstacle obstacle,
        ClearanceSettings settings, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(sweep);
        ArgumentNullException.ThrowIfNull(settings);
        if (string.IsNullOrWhiteSpace(obstacle.Id)) { throw new ArgumentException("The obstacle requires an ID.", nameof(obstacle)); }
        if (settings.IsExcluded(sweep.Id, obstacle.Id))
        { return new(sweep.Id, obstacle.Id, ClearanceStatus.Excluded, null, null, null, null); }
        var result = SplineProximity.MinimumDistance(sweep.Reference, obstacle.SolidBox, settings.DistanceTolerance,
            settings.Budget, cancellationToken);
        return Classify(sweep, obstacle.Id, ClearanceEnvelope.Sphere(0), null, settings, result);
    }

    private static GeometricClearanceResult Classify(ClearanceSweep first, string secondId, ClearanceEnvelope second,
        ArcLengthMap? secondStations, ClearanceSettings settings, GeometryDistanceResult search)
    {
        Interval outside = Interval.Point(first.Envelope.EnclosingRadius) + Interval.Point(second.EnclosingRadius)
            + Interval.Point(settings.Uncertainty);
        Interval target = Interval.Point(settings.RequiredGap);
        double lower = Enclosure.Subtract(Enclosure.Subtract(Interval.Point(search.LowerBound), outside), target).Low;
        double? upper = null;
        double? overlap = null;
        if (search.UpperBound is double candidate && first.Envelope.ContainedRadius is double a && second.ContainedRadius is double b)
        {
            Interval inside = Interval.Point(a) + Interval.Point(b);
            Interval separation = Enclosure.Subtract(Interval.Point(candidate) + Interval.Point(settings.Uncertainty), inside);
            upper = Enclosure.Subtract(separation, target).High;
            overlap = separation.High;
        }

        ClearanceStatus status = search.Stop == GeometryStop.NumericalFailure || !double.IsFinite(lower)
            ? ClearanceStatus.InvalidGeometry
            : lower >= 0 ? ClearanceStatus.ResolvedClear
            : overlap < 0 ? ClearanceStatus.DetectedInterference
            : search.Stop == GeometryStop.Complete ? ClearanceStatus.PossibleInterference : ClearanceStatus.Unresolved;
        ClearanceWitness? witness = search.Witness is DistanceWitness pair ? new(pair,
            Station(first.Stations, pair.First.U), Station(secondStations, pair.Second.U)) : null;
        return new(first.Id, secondId, status, double.IsFinite(lower) ? lower : null,
            upper.HasValue && double.IsFinite(upper.Value) ? upper : null, witness, search);

        static double? Station(ArcLengthMap? map, double? p)
        {
            if (map is null || !p.HasValue) { return null; }
            try { return map.StationAt(p.Value); }
            catch (Exception e) when (e is ArithmeticException or InvalidOperationException or ArgumentException) { return null; }
        }
    }
}
