using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Track;

/// <summary>A stable authored station region. Stations refer to heartline metres.</summary>
public readonly record struct TrackGeometryRegion(string Id, double StartMetres, double EndMetres);

/// <summary>An immutable sweep definition using a physical rail frame or the banked spine frame.</summary>
public sealed class TrackSweepComponent
{
    /// <summary>Creates a sweep. A null rail ID uses the spine. A null profile uses the selected rail's physical boundary.</summary>
    /// <remarks>A second profile morphs the local section by station between the transition endpoints.
    /// Its domain and breakpoints must agree with the first profile. Local profiles lie in X=0.</remarks>
    public TrackSweepComponent(string id, string? railId = null, SplineCurve3d? profile = null,
        int railBoundary = 0, Vector3d localOffset = default, double sectionRollRadians = 0, int materialGroup = 0,
        SplineCurve3d? endProfile = null, ParameterInterval? transitionStations = null, bool reverseWinding = false)
    {
        if (string.IsNullOrWhiteSpace(id) || railId is not null && string.IsNullOrWhiteSpace(railId) || railBoundary < 0
            || !double.IsFinite(sectionRollRadians) || profile is null && railId is null
            || endProfile is not null && (profile is null || !transitionStations.HasValue)
            || endProfile is null && transitionStations.HasValue)
        { throw new ArgumentException("A sweep requires an ID, a profile or physical rail, and a valid transition."); }
        if (transitionStations is ParameterInterval interval && (!double.IsFinite(interval.Minimum) || !double.IsFinite(interval.Maximum)
            || interval.Minimum < 0 || !(interval.Minimum < interval.Maximum)))
        { throw new ArgumentException("A transition requires increasing finite heartline stations.", nameof(transitionStations)); }
        if (profile?.ControlPoints.Any(p => p.X != 0) == true || endProfile?.ControlPoints.Any(p => p.X != 0) == true)
        { throw new ArgumentException("Sweep profiles lie in the local YZ plane."); }
        if (endProfile is not null && (profile!.Minimum != endProfile.Minimum || profile.Maximum != endProfile.Maximum
            || !profile.Definition.Breakpoints.SequenceEqual(endProfile.Definition.Breakpoints)))
        { throw new ArgumentException("Transition profiles must have the same domains and breakpoints."); }
        Id = id; RailId = railId; Profile = profile; RailBoundary = railBoundary; LocalOffset = localOffset;
        SectionRollRadians = sectionRollRadians; MaterialGroup = materialGroup; EndProfile = endProfile;
        TransitionStations = transitionStations; ReverseWinding = reverseWinding;
    }

    /// <summary>Gets the unique component ID within a track geometry definition.</summary>
    public string Id { get; }
    /// <summary>Gets the physical rail ID, or null for the spine.</summary>
    public string? RailId { get; }
    /// <summary>Gets the custom starting section, or null to use the physical rail boundary.</summary>
    public SplineCurve3d? Profile { get; }
    /// <summary>Gets the selected physical cross-section boundary index.</summary>
    public int RailBoundary { get; }
    /// <summary>Gets the local section displacement in metres.</summary>
    public Vector3d LocalOffset { get; }
    /// <summary>Gets the additional local roll around forward, in radians.</summary>
    public double SectionRollRadians { get; }
    /// <summary>Gets the material group written to the generated mesh.</summary>
    public int MaterialGroup { get; }
    /// <summary>Gets the optional ending section.</summary>
    public SplineCurve3d? EndProfile { get; }
    /// <summary>Gets the station interval over which the local section morphs.</summary>
    public ParameterInterval? TransitionStations { get; }
    /// <summary>Indicates whether to reverse the mesh's geometric winding.</summary>
    public bool ReverseWinding { get; }
}

/// <summary>Reusable geometry placed on a global station lattice for ties, links, truss members, or other components.</summary>
public sealed class TrackRepeatedComponent
{
    /// <summary>Creates a component with station spacing, phase, local displacement and added roll.</summary>
    public TrackRepeatedComponent(string id, TriangleMesh3d mesh, double spacingMetres, double firstStationMetres = 0,
        Vector3d localOffset = default, double sectionRollRadians = 0, string? railId = null, Quaterniond? localOrientation = null)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        if (string.IsNullOrWhiteSpace(id) || !(spacingMetres > 0) || !double.IsFinite(spacingMetres)
            || !double.IsFinite(firstStationMetres) || firstStationMetres < 0 || !double.IsFinite(sectionRollRadians)
            || railId is not null && string.IsNullOrWhiteSpace(railId))
        { throw new ArgumentException("A repeated component requires a positive finite spacing and valid placement."); }
        Id = id; Mesh = mesh; SpacingMetres = spacingMetres; FirstStationMetres = firstStationMetres; LocalOffset = localOffset;
        SectionRollRadians = sectionRollRadians; RailId = railId; LocalOrientation = (localOrientation ?? Quaterniond.Identity).Normalized();
    }
    /// <summary>Gets the component ID.</summary>
    public string Id { get; }
    /// <summary>Gets the reusable local geometry.</summary>
    public TriangleMesh3d Mesh { get; }
    /// <summary>Gets the station spacing in metres.</summary>
    public double SpacingMetres { get; }
    /// <summary>Gets the first lattice station in metres.</summary>
    public double FirstStationMetres { get; }
    /// <summary>Gets the local displacement in metres.</summary>
    public Vector3d LocalOffset { get; }
    /// <summary>Gets the additional roll around forward.</summary>
    public double SectionRollRadians { get; }
    /// <summary>Gets the physical rail ID, or null to place on the spine.</summary>
    public string? RailId { get; }
    /// <summary>Gets the component's rotation relative to its placement frame.</summary>
    public Quaterniond LocalOrientation { get; }
}

/// <summary>Immutable style description of swept and repeated components.</summary>
public sealed class TrackMeshDefinition
{
    /// <summary>Copies components, requiring unique IDs across sweeps and instances.</summary>
    public TrackMeshDefinition(IEnumerable<TrackSweepComponent> sweeps, IEnumerable<TrackRepeatedComponent>? repeated = null)
    {
        ArgumentNullException.ThrowIfNull(sweeps);
        var s = sweeps.ToArray();
        var r = repeated?.ToArray() ?? [];
        if (s.Any(x => x is null) || r.Any(x => x is null)
            || s.Select(x => x.Id).Concat(r.Select(x => x.Id)).Distinct(StringComparer.Ordinal).Count() != s.Length + r.Length)
        { throw new ArgumentException("The component list must contain non-null components with unique IDs."); }
        Sweeps = Array.AsReadOnly(s); Repeated = Array.AsReadOnly(r);
    }
    /// <summary>Gets the swept component definitions.</summary>
    public IReadOnlyList<TrackSweepComponent> Sweeps { get; }
    /// <summary>Gets the repeated component definitions.</summary>
    public IReadOnlyList<TrackRepeatedComponent> Repeated { get; }
}

/// <summary>Outputs from four corners of a track sweep cell and their native station and profile intervals.</summary>
public readonly record struct TrackSweepCell(GeometryChunkId Chunk, ParameterInterval Stations, ParameterInterval Profile,
    Vector3d A, Vector3d B, Vector3d C, Vector3d D);

/// <summary>Supplies a conservative bound in metres for the entire physical sweep cell against its two output triangles.</summary>
/// <remarks>Return null when coverage cannot be established. A finite value must include frame, geometry and rounding errors.</remarks>
public delegate double? TrackSweepErrorBound(TrackSweepCell cell);

/// <summary>Profile tessellation, station stepping and optional caller-supplied sweep certification.</summary>
public sealed class TrackMeshSettings
{
    /// <summary>Creates settings. The station limit is in metres. The optional callback must be immutable for cache reuse.</summary>
    public TrackMeshSettings(TessellationSettings profile, double maximumStationStepMetres, double sweepToleranceMetres,
        TrackSweepErrorBound? errorBound = null)
    {
        SplineTessellation.CheckSettings(profile);
        if (!(maximumStationStepMetres > 0) || !double.IsFinite(maximumStationStepMetres) ||
            !(sweepToleranceMetres > 0) || !double.IsFinite(sweepToleranceMetres))
        { throw new ArgumentOutOfRangeException(nameof(maximumStationStepMetres)); }
        Profile = profile; MaximumStationStep = maximumStationStepMetres; SweepTolerance = sweepToleranceMetres; ErrorBound = errorBound;
    }
    /// <summary>Gets the profile tessellation settings.</summary>
    public TessellationSettings Profile { get; }
    /// <summary>Gets the maximum station interval in metres.</summary>
    public double MaximumStationStep { get; }
    /// <summary>Gets the requested sweep deviation in metres.</summary>
    public double SweepTolerance { get; }
    /// <summary>Gets the optional conservative sweep bound provider.</summary>
    public TrackSweepErrorBound? ErrorBound { get; }
}

/// <summary>Convenience profile geometry for circular rails, box spines and custom sweeps.</summary>
public static class TrackProfiles
{
    /// <summary>Creates a rational circle of the given radius, clockwise in the local YZ plane viewed from positive X.</summary>
    public static SplineCurve3d Circle(double radiusMetres)
    {
        if (!(radiusMetres > 0) || !double.IsFinite(radiusMetres)) { throw new ArgumentOutOfRangeException(nameof(radiusMetres)); }
        double r = radiusMetres;
        double w = System.Math.Sqrt(0.5);
        return new(new SplineDefinition(2, [0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1],
            [1, w, 1, w, 1, w, 1, w, 1]),
            [new(0, r, 0), new(0, r, -r), new(0, 0, -r), new(0, -r, -r), new(0, -r, 0),
             new(0, -r, r), new(0, 0, r), new(0, r, r), new(0, r, 0)]);
    }

    /// <summary>Creates a clockwise rectangular section of the supplied full dimensions in metres.</summary>
    public static SplineCurve3d Box(double widthMetres, double heightMetres)
    {
        double y = widthMetres * 0.5, z = heightMetres * 0.5;
        if (!(y > 0) || !double.IsFinite(y) || !(z > 0) || !double.IsFinite(z))
        { throw new ArgumentOutOfRangeException(nameof(widthMetres)); }
        return new(new SplineDefinition(1, [0, 0, 0.25, 0.5, 0.75, 1, 1]),
            [new(0, y, z), new(0, y, -z), new(0, -y, -z), new(0, -y, z), new(0, y, z)]);
    }
}
