using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Track;

namespace QuantumDynamix.FVD;

/// <summary>Absolute tolerances for measured joins between authored regions or circuit endpoints.</summary>
/// <param name="PositionMetres">World position distance.</param>
/// <param name="OrientationRadians">Principal angle between banked frames.</param>
/// <param name="CurvaturePerMetre">Euclidean curvature-vector difference.</param>
/// <param name="SpeedMetresPerSecond">Forward speed difference.</param>
/// <param name="BankRadians">Unwrapped bank-angle difference.</param>
/// <param name="RollRateRadiansPerSecond">Roll-rate difference.</param>
/// <param name="AccelerationMetresPerSecondSquared">World coordinate acceleration difference.</param>
/// <param name="SpecificForceMetresPerSecondSquared">Rider-axis specific-force difference.</param>
/// <param name="ForceOnsetMetresPerSecondCubed">Optional required rider-axis force-onset difference.</param>
public sealed record HybridHeartlineTolerances(double PositionMetres = 1e-3, double OrientationRadians = 1e-4,
    double CurvaturePerMetre = 1e-4, double SpeedMetresPerSecond = 1e-3, double BankRadians = 1e-4,
    double RollRateRadiansPerSecond = 1e-4, double AccelerationMetresPerSecondSquared = 1e-3,
    double SpecificForceMetresPerSecondSquared = 1e-3, double? ForceOnsetMetresPerSecondCubed = null)
{
    internal void Validate()
    {
        foreach (double value in new[] { PositionMetres, OrientationRadians, CurvaturePerMetre, SpeedMetresPerSecond,
            BankRadians, RollRateRadiansPerSecond, AccelerationMetresPerSecondSquared, SpecificForceMetresPerSecondSquared,
            ForceOnsetMetresPerSecondCubed ?? 0 })
        {
            if (!double.IsFinite(value) || value < 0) { throw new ArgumentOutOfRangeException(nameof(HybridHeartlineTolerances)); }
        }
    }
}

/// <summary>Measured residuals of a join or closure comparison. Null fields lack a two-sided measurement.</summary>
/// <param name="PositionMetres">World position distance.</param>
/// <param name="OrientationRadians">Principal angle between banked frames.</param>
/// <param name="CurvaturePerMetre">Euclidean curvature-vector difference.</param>
/// <param name="SpeedMetresPerSecond">Forward speed difference.</param>
/// <param name="BankRadians">Unwrapped bank-angle difference.</param>
/// <param name="RollRateRadiansPerSecond">Roll-rate difference.</param>
/// <param name="AccelerationMetresPerSecondSquared">World coordinate acceleration difference.</param>
/// <param name="SpecificForceMetresPerSecondSquared">Rider-axis specific-force difference.</param>
/// <param name="ForceOnsetMetresPerSecondCubed">Rider-axis force-onset difference.</param>
/// <param name="Matches">All required residuals are within their tolerances.</param>
public readonly record struct HybridHeartlineJoin(double PositionMetres, double OrientationRadians,
    double? CurvaturePerMetre, double SpeedMetresPerSecond, double BankRadians, double? RollRateRadiansPerSecond,
    double? AccelerationMetresPerSecondSquared, double? SpecificForceMetresPerSecondSquared,
    double? ForceOnsetMetresPerSecondCubed, bool Matches);

/// <summary>Termination reason for an ordered hybrid reconstruction.</summary>
public enum HybridHeartlineStatus
{
    /// <summary>Every region and required join resolved.</summary>
    Completed,
    /// <summary>A region and its preceding state disagree at the join.</summary>
    JoinMismatch,
    /// <summary>A constraint-authored region supplied no valid candidate.</summary>
    UnresolvedConstraint,
    /// <summary>A force or geometry region failed to resolve.</summary>
    RegionFailure,
    /// <summary>The caller cancelled the build.</summary>
    Cancelled,
    /// <summary>A newer revision already took precedence.</summary>
    Superseded
}

/// <summary>An immutable hybrid reconstruction result with the available resolved prefix.</summary>
/// <param name="Revision">Caller-issued revision number.</param>
/// <param name="Status">Build termination reason.</param>
/// <param name="Regions">Accepted prefix of region results.</param>
/// <param name="ReusedRegions">Number of preceding accepted regions reused at submission.</param>
/// <param name="FailedRegionId">Region associated with the termination, when available.</param>
/// <param name="FailedJoin">Measured join residuals when a join failed.</param>
/// <param name="InverseFailure">Detailed numerical result when an inverse region failed.</param>
/// <param name="Message">Short description of the outcome.</param>
public sealed record HybridHeartlineResult(long Revision, HybridHeartlineStatus Status,
    IReadOnlyList<HybridHeartlineRegionResult> Regions, int ReusedRegions, string? FailedRegionId,
    HybridHeartlineJoin? FailedJoin, InverseHeartlineResult? InverseFailure, string Message);

/// <summary>Rebuilds ordered hybrid regions and publishes only a complete, current revision.</summary>
/// <remarks>Builds may run concurrently. Identical immutable region objects keep a reusable prefix under identical initial state, gravity, and tolerances. Once a region changes, every dependent downstream region is rebuilt.</remarks>
public sealed class HybridHeartlineSession
{
    private readonly object gate = new();
    private long newestRevision = -1;
    private Snapshot? published;

    /// <summary>Latest successfully published snapshot, or null before the first completed build.</summary>
    public HybridHeartlineResult? Current { get { lock (gate) { return published?.Result; } } }

    /// <summary>Evaluates ordered region definitions from the initial state and publishes a complete current result.</summary>
    /// <param name="revision">Nonnegative, strictly increasing submission identifier.</param>
    /// <param name="regions">Ordered immutable region definitions with distinct ordinal IDs.</param>
    /// <param name="initial">Initial banked pose, positive speed, and bank.</param>
    /// <param name="worldGravity">Constant world gravity in m/s².</param>
    /// <param name="tolerances">Required numerical join tolerances.</param>
    /// <param name="cancellationToken">Cooperative cancellation for region evaluation.</param>
    public HybridHeartlineResult Build(long revision, IEnumerable<HybridHeartlineRegion> regions, HybridHeartlineStart initial,
        Vector3d worldGravity, HybridHeartlineTolerances tolerances, CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(revision);
        ArgumentNullException.ThrowIfNull(regions);
        ArgumentNullException.ThrowIfNull(tolerances);
        tolerances.Validate();
        initial.RiderPose.Validate(nameof(initial));
        if (!(initial.SpeedMetresPerSecond > 0) || !double.IsFinite(initial.SpeedMetresPerSecond) || !double.IsFinite(initial.BankRadians))
        { throw new ArgumentOutOfRangeException(nameof(initial)); }
        HybridHeartlineRegion[] requested = regions.ToArray();
        if (requested.Length == 0 || requested.Any(region => region is null)
            || requested.Select(region => region.Id).Distinct(StringComparer.Ordinal).Count() != requested.Length)
        { throw new ArgumentException("Supply at least one non-null region and require a distinct identifier for each.", nameof(regions)); }

        Snapshot? available;
        lock (gate)
        {
            if (revision <= newestRevision) { return Superseded(revision); }
            newestRevision = revision;
            available = published;
        }

        var resolved = new List<HybridHeartlineRegionResult>(requested.Length);
        if (available is not null && available.Initial == initial && available.Gravity == worldGravity && available.Tolerances == tolerances)
        {
            foreach (HybridHeartlineRegionResult previous in available.Result.Regions)
            {
                if (resolved.Count == requested.Length || !ReferenceEquals(previous.Definition, requested[resolved.Count])) { break; }
                resolved.Add(previous);
            }
        }

        int reused = resolved.Count;
        HybridHeartlineBoundary entrance = reused == 0
            ? new(0, 0, initial.RiderPose, initial.SpeedMetresPerSecond, initial.BankRadians, null, null, null, null, null)
            : resolved[^1].Exit;
        string? activeRegion = null;
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (HybridHeartlineRegion definition in requested.AsSpan(reused))
            {
                activeRegion = definition.Id;
                cancellationToken.ThrowIfCancellationRequested();
                if (!IsCurrent(revision)) { return Superseded(revision); }
                HybridHeartlineRegion? candidate = definition.Resolve is { } resolve ? resolve(entrance, cancellationToken) : definition;
                if (candidate is null || candidate.Kind == HybridHeartlineRegionKind.Constraint)
                { return Outcome(HybridHeartlineStatus.UnresolvedConstraint, "A verified force or geometry candidate was unavailable."); }

                HybridHeartlineRegionResult region;
                if (candidate.Kind == HybridHeartlineRegionKind.Force)
                {
                    var input = new InverseHeartlineRequest(candidate.Profiles!, entrance.RiderPose,
                        entrance.SpeedMetresPerSecond, worldGravity, entrance.BankRadians);
                    InverseHeartlineResult inverse = InverseHeartlineReconstructor.Reconstruct(input, candidate.Settings!, cancellationToken);
                    cancellationToken.ThrowIfCancellationRequested();
                    if (inverse.Status != InverseHeartlineStatus.Completed)
                    { return Outcome(HybridHeartlineStatus.RegionFailure, inverse.Message, inverseFailure: inverse); }
                    region = new(definition.Id, definition, candidate, Boundary(inverse.Samples[0], entrance),
                        Boundary(inverse.Samples[^1], entrance), inverse, null);
                }
                else { region = Geometry(definition, candidate, entrance, worldGravity, cancellationToken); }

                HybridHeartlineJoin join = Compare(entrance, region.Entry, tolerances, resolved.Count > 0);
                if (!join.Matches)
                { return Outcome(HybridHeartlineStatus.JoinMismatch, "The measured region join exceeds a required tolerance.", join); }
                if (!(region.Exit.ElapsedSeconds > entrance.ElapsedSeconds && region.Exit.StationMetres > entrance.StationMetres))
                { return Outcome(HybridHeartlineStatus.RegionFailure, "Region time or station cannot advance at the scale of the complete track."); }
                resolved.Add(region);
                entrance = region.Exit;
            }

            HybridHeartlineResult complete = Outcome(HybridHeartlineStatus.Completed, "All regions and joins resolved.");
            lock (gate)
            {
                if (revision != newestRevision) { return Superseded(revision); }
                cancellationToken.ThrowIfCancellationRequested();
                published = new(initial, worldGravity, tolerances, complete);
            }
            return complete;
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        { return Outcome(HybridHeartlineStatus.Cancelled, "The hybrid build was cancelled."); }
        catch (Exception failure) when (failure is ArithmeticException or ArgumentException or InvalidOperationException)
        { return Outcome(HybridHeartlineStatus.RegionFailure, failure.Message); }

        HybridHeartlineResult Outcome(HybridHeartlineStatus status, string message, HybridHeartlineJoin? failedJoin = null,
            InverseHeartlineResult? inverseFailure = null) => IsCurrent(revision)
            ? new(revision, status, Array.AsReadOnly(resolved.ToArray()), reused,
                status == HybridHeartlineStatus.Completed ? null : activeRegion, failedJoin, inverseFailure, message)
            : Superseded(revision);
    }

    /// <summary>Measures world pose, unwrapped bank, and motion continuity at the circuit seam of a completed build.</summary>
    /// <param name="result">A complete hybrid reconstruction.</param>
    /// <param name="tolerances">Physical seam tolerances.</param>
    /// <returns>Measured endpoint residuals and their tolerance status.</returns>
    public static HybridHeartlineJoin CheckClosure(HybridHeartlineResult result, HybridHeartlineTolerances tolerances)
    {
        ArgumentNullException.ThrowIfNull(result);
        ArgumentNullException.ThrowIfNull(tolerances);
        tolerances.Validate();
        if (result.Status != HybridHeartlineStatus.Completed || result.Regions.Count == 0)
        { throw new ArgumentException("A completed hybrid build is required.", nameof(result)); }
        return Compare(result.Regions[^1].Exit, result.Regions[0].Entry, tolerances, requireDerivatives: true);
    }

    private bool IsCurrent(long revision) { lock (gate) { return revision == newestRevision; } }

    private static HybridHeartlineResult Superseded(long revision) => new(revision, HybridHeartlineStatus.Superseded,
        Array.Empty<HybridHeartlineRegionResult>(), 0, null, null, null, "A newer revision has priority.");

    private static HybridHeartlineRegionResult Geometry(HybridHeartlineRegion definition, HybridHeartlineRegion candidate,
        HybridHeartlineBoundary entrance, Vector3d gravity, CancellationToken cancellationToken)
    {
        HeartlineTrack track = candidate.Track!;
        LongitudinalTrajectory motion = candidate.Motion!(entrance.SpeedMetresPerSecond, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        if (motion is null || motion.Profile.Domain != ProfileDomain.Distance || motion.Profile.Start != 0
            || motion.Profile.End != track.HeartlineStations.Length)
        { throw new ArgumentException("Geometry requires a forward distance trajectory covering local station zero through the entire track length."); }

        return new(definition.Id, definition, candidate, Evaluate(0, EvaluationSide.Right),
            Evaluate(motion.Profile.End, EvaluationSide.Left), null, motion);

        HybridHeartlineBoundary Evaluate(double station, EvaluationSide side)
        {
            LongitudinalMotionSample longitudinal = motion.Sample(station, side);
            double speed = longitudinal.HeartlineVelocityMetresPerSecond;
            HeartlineForceSample force = HeartlineForceEvaluator.Evaluate(track, longitudinal, gravity, side);
            CurveFrame frame = force.BankedFrame;
            Quaterniond orientation = HeartlineFrameMath.FromBasis(new(frame.Forward.X, frame.Left.X, frame.Up.X,
                frame.Forward.Y, frame.Left.Y, frame.Up.Y, frame.Forward.Z, frame.Left.Z, frame.Up.Z));
            double parameter = track.HeartlineStations.Invert(station).Parameter;
            CurveGeometrySample geometry = CurveGeometry.Evaluate(track.Heartline, parameter, side);
            ScalarJet bank = track.Banking.Evaluate(station, side);
            double? roll = bank.DerivativeOrder > 0 ? bank.FirstDerivative * speed : null;
            ScalarJet timeAcceleration = motion.EvaluateTimeAcceleration(station, side);
            Vector3d? onset = null;
            if (geometry.CurvatureStationDerivative is Vector3d curvatureRate && roll.HasValue && timeAcceleration.DerivativeOrder > 0)
            {
                Vector3d jerk = timeAcceleration.FirstDerivative * geometry.Tangent
                    + (3 * speed * timeAcceleration.Value) * geometry.CurvatureVector + (speed * speed * speed) * curvatureRate;
                Vector3d omega = speed * Vector3d.Cross(geometry.Tangent, geometry.CurvatureVector) + roll.Value * geometry.Tangent;
                onset = orientation.Conjugated().Rotate(jerk - Vector3d.Cross(omega, force.WorldCoordinateAcceleration - gravity));
            }
            return CheckedBoundary(entrance.ElapsedSeconds + longitudinal.ElapsedSeconds, entrance.StationMetres + station,
                new(frame.Position, orientation), speed, bank.Value, roll, geometry.CurvatureVector,
                force.WorldCoordinateAcceleration, force.TrackSpecificForce, onset);
        }
    }

    private static HybridHeartlineBoundary Boundary(InverseHeartlineSample sample, HybridHeartlineBoundary entrance) =>
        CheckedBoundary(entrance.ElapsedSeconds + sample.ElapsedSeconds, entrance.StationMetres + sample.StationMetres,
            sample.RiderPose, sample.SpeedMetresPerSecond, sample.BankRadians, sample.RollRateRadiansPerSecond,
            sample.WorldCurvaturePerMetre, sample.WorldAcceleration, sample.RiderSpecificForce, sample.RiderForceOnset);

    private static HybridHeartlineBoundary CheckedBoundary(double elapsed, double station, RigidPose3d pose, double speed,
        double bank, double? roll, Vector3d curvature, Vector3d acceleration, Vector3d force, Vector3d? onset)
    {
        if (!double.IsFinite(elapsed) || !double.IsFinite(station) || (roll is double rate && !double.IsFinite(rate)))
        { throw new ArithmeticException("Global time, station, or roll rate exceeds finite range."); }
        return new(elapsed, station, pose, speed, bank, roll, curvature, acceleration, force, onset);
    }

    internal static HybridHeartlineJoin Compare(HybridHeartlineBoundary a, HybridHeartlineBoundary b,
        HybridHeartlineTolerances tolerance, bool requireDerivatives)
    {
        double position = (a.RiderPose.Position - b.RiderPose.Position).Length;
        double orientation = HeartlineFrameMath.PrincipalAngle(a.RiderPose.Orientation, b.RiderPose.Orientation);
        double speed = System.Math.Abs(a.SpeedMetresPerSecond - b.SpeedMetresPerSecond);
        double bank = System.Math.Abs(a.BankRadians - b.BankRadians);
        double? curvature = Distance(a.WorldCurvaturePerMetre, b.WorldCurvaturePerMetre);
        double? roll = a.RollRateRadiansPerSecond is double left && b.RollRateRadiansPerSecond is double right
            ? System.Math.Abs(left - right) : null;
        double? acceleration = Distance(a.WorldAcceleration, b.WorldAcceleration);
        double? force = Distance(a.RiderSpecificForce, b.RiderSpecificForce);
        double? onset = Distance(a.RiderForceOnset, b.RiderForceOnset);
        bool matches = position <= tolerance.PositionMetres && orientation <= tolerance.OrientationRadians
            && speed <= tolerance.SpeedMetresPerSecond && bank <= tolerance.BankRadians;
        if (requireDerivatives)
        {
            matches &= curvature <= tolerance.CurvaturePerMetre && roll <= tolerance.RollRateRadiansPerSecond
                && acceleration <= tolerance.AccelerationMetresPerSecondSquared && force <= tolerance.SpecificForceMetresPerSecondSquared
                && (tolerance.ForceOnsetMetresPerSecondCubed is null || onset <= tolerance.ForceOnsetMetresPerSecondCubed);
        }
        return new(position, orientation, curvature, speed, bank, roll, acceleration, force, onset, matches);
    }

    private static double? Distance(Vector3d? a, Vector3d? b) => a is Vector3d left && b is Vector3d right
        ? (left - right).Length : null;

    private sealed record Snapshot(HybridHeartlineStart Initial, Vector3d Gravity,
        HybridHeartlineTolerances Tolerances, HybridHeartlineResult Result);
}
