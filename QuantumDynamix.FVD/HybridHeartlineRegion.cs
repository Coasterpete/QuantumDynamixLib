using System;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Track;

namespace QuantumDynamix.FVD;

/// <summary>The authoring input that determines a region.</summary>
public enum HybridHeartlineRegionKind
{
    /// <summary>Rider force and roll profiles integrated from the region entrance.</summary>
    Force,
    /// <summary>Authored track geometry with a prescribed motion factory.</summary>
    Geometry,
    /// <summary>One candidate force or geometry region selected from the entrance state by a constraint solve.</summary>
    Constraint
}

/// <summary>One immutable ordered region definition for a hybrid reconstruction.</summary>
/// <remarks>Custom profile, motion, and resolver callbacks must be deterministic and safe to invoke from concurrent builds. Use a new region whenever their captured data changes.</remarks>
public sealed class HybridHeartlineRegion
{
    private HybridHeartlineRegion(string id, HybridHeartlineRegionKind kind)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        Id = id;
        Kind = kind;
    }

    /// <summary>Unique ordinal identifier within a hybrid build.</summary>
    public string Id { get; }
    /// <summary>Authority for resolving the region.</summary>
    public HybridHeartlineRegionKind Kind { get; }

    /// <summary>Defines a region integrated from rider force targets and the resolved entrance pose and speed.</summary>
    /// <param name="id">Unique region identifier.</param>
    /// <param name="profiles">Time- or distance-authored profiles local to this region.</param>
    /// <param name="settings">Inverse reconstruction controls and budget for this region.</param>
    public static HybridHeartlineRegion ForceAuthored(string id, InverseHeartlineProfiles profiles, InverseHeartlineSettings settings)
    {
        ArgumentNullException.ThrowIfNull(profiles);
        ArgumentNullException.ThrowIfNull(settings);
        settings.Validate();
        return new(id, HybridHeartlineRegionKind.Force) { Profiles = profiles, Settings = settings };
    }

    /// <summary>Defines a region from fixed world-space geometry and a forward trajectory rebuilt from the entrance speed.</summary>
    /// <param name="id">Unique region identifier.</param>
    /// <param name="track">World-space track with its initial up and bank profile.</param>
    /// <param name="motion">Pure callback taking the entrance speed in m/s and returning a distance trajectory over the entire local station interval from zero.</param>
    public static HybridHeartlineRegion GeometryAuthored(string id, HeartlineTrack track,
        Func<double, CancellationToken, LongitudinalTrajectory> motion)
    {
        ArgumentNullException.ThrowIfNull(track);
        ArgumentNullException.ThrowIfNull(motion);
        return new(id, HybridHeartlineRegionKind.Geometry) { Track = track, Motion = motion };
    }

    /// <summary>Defines a region whose candidate is resolved from the current entrance state.</summary>
    /// <param name="id">Unique region identifier.</param>
    /// <param name="resolve">Returns a verified force or geometry candidate, or null if no candidate was established within the caller's solve budget. The session checks the resulting join independently.</param>
    public static HybridHeartlineRegion ConstraintAuthored(string id,
        Func<HybridHeartlineBoundary, CancellationToken, HybridHeartlineRegion?> resolve)
    {
        ArgumentNullException.ThrowIfNull(resolve);
        return new(id, HybridHeartlineRegionKind.Constraint) { Resolve = resolve };
    }

    internal InverseHeartlineProfiles? Profiles { get; init; }
    internal InverseHeartlineSettings? Settings { get; init; }
    internal HeartlineTrack? Track { get; init; }
    internal Func<double, CancellationToken, LongitudinalTrajectory>? Motion { get; init; }
    internal Func<HybridHeartlineBoundary, CancellationToken, HybridHeartlineRegion?>? Resolve { get; init; }
}

/// <summary>Initial state for the first region of a hybrid reconstruction.</summary>
/// <param name="RiderPose">World position in metres and banked forward-left-up orientation.</param>
/// <param name="SpeedMetresPerSecond">Positive forward speed.</param>
/// <param name="BankRadians">Bank relative to the initial rotation-minimizing frame.</param>
public readonly record struct HybridHeartlineStart(RigidPose3d RiderPose, double SpeedMetresPerSecond, double BankRadians = 0);

/// <summary>Region entry or exit state with global elapsed time and cumulative forward station.</summary>
/// <param name="ElapsedSeconds">Elapsed time from the start of the full reconstruction.</param>
/// <param name="StationMetres">Forward distance from the start of the full reconstruction.</param>
/// <param name="RiderPose">World position in metres and banked forward-left-up orientation.</param>
/// <param name="SpeedMetresPerSecond">Positive forward speed.</param>
/// <param name="BankRadians">Bank relative to the rotation-minimizing frame.</param>
/// <param name="RollRateRadiansPerSecond">Right-handed roll rate, when established.</param>
/// <param name="WorldCurvaturePerMetre">World curvature vector, when established.</param>
/// <param name="WorldAcceleration">World coordinate acceleration in m/s², when established.</param>
/// <param name="RiderSpecificForce">Specific force in forward-left-up rider axes in m/s², when established.</param>
/// <param name="RiderForceOnset">Time derivative of specific-force components in the rotating rider axes, in m/s³, when established.</param>
public readonly record struct HybridHeartlineBoundary(double ElapsedSeconds, double StationMetres, RigidPose3d RiderPose,
    double SpeedMetresPerSecond, double BankRadians, double? RollRateRadiansPerSecond, Vector3d? WorldCurvaturePerMetre,
    Vector3d? WorldAcceleration, Vector3d? RiderSpecificForce, Vector3d? RiderForceOnset);

/// <summary>Accepted region definition, resolved authority, and sided boundary states.</summary>
/// <param name="Id">Identifier of the original ordered region.</param>
/// <param name="Definition">Original region definition.</param>
/// <param name="ResolvedRegion">Force or geometry definition actually evaluated.</param>
/// <param name="Entry">Entry state on this region's right-hand side.</param>
/// <param name="Exit">Exit state on this region's left-hand side.</param>
/// <param name="Reconstruction">Resolved samples for a force region, with time and station local to that region.</param>
/// <param name="Trajectory">Resolved motion for a geometry region, with time and station local to that region.</param>
public sealed record HybridHeartlineRegionResult(string Id, HybridHeartlineRegion Definition, HybridHeartlineRegion ResolvedRegion,
    HybridHeartlineBoundary Entry, HybridHeartlineBoundary Exit, InverseHeartlineResult? Reconstruction,
    LongitudinalTrajectory? Trajectory);
