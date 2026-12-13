using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.Operations;

/// <summary>Binds a physical edge to a closed interval of one rail geometry revision.</summary>
/// <remarks>Geometry for a moving edge is stored in its assembly frame. Supply the accepted assembly transform
/// for a world-space junction query. Edge station is heartline arc length.</remarks>
public sealed class DirectedTrackGeometry
{
    /// <summary>Directed network edge associated with this geometry.</summary>
    public RideEdge Edge { get; }
    /// <summary>Stationary geometry bound to the route edge.</summary>
    public RailGeometry Rails { get; }
    /// <summary>Caller revision identifying the input snapshot.</summary>
    public long Revision { get; }
    /// <summary>Heartline station at the binding start in metres.</summary>
    public double StartHeartlineMetres { get; }
    /// <summary>Heartline station at the binding end in metres.</summary>
    public double EndHeartlineMetres { get; }

    /// <summary>Associates an edge with a revision and a heartline interval in metres.</summary>
    public DirectedTrackGeometry(RideEdge edge, RailGeometry rails, long revision, double startHeartlineMetres, double endHeartlineMetres)
    {
        ArgumentNullException.ThrowIfNull(edge);
        ArgumentNullException.ThrowIfNull(rails);
        ArgumentOutOfRangeException.ThrowIfNegative(revision);
        double length = endHeartlineMetres - startHeartlineMetres;
        double edgeLength = edge.Occupancy.LengthMetres;
        double resolution = endHeartlineMetres - System.Math.BitDecrement(endHeartlineMetres);
        if (!double.IsFinite(length) || !(length > 0) || startHeartlineMetres < 0 || endHeartlineMetres > rails.HeartlineLength
            || System.Math.Abs(length - edgeLength) > 4 * resolution || resolution > edgeLength * 1e-8)
        { throw new ArgumentException("The finite geometry interval must resolve the physical edge's heartline length."); }
        (Edge, Rails, Revision, StartHeartlineMetres, EndHeartlineMetres) =
            (edge, rails, revision, startHeartlineMetres, endHeartlineMetres);
    }

    /// <summary>Maps directed visit metres to the shared geometry's heartline station.</summary>
    public double HeartlineStation(double directedStationMetres, TrackTravelDirection direction)
    {
        RequireDirection(direction);
        double length = Edge.Occupancy.LengthMetres;
        Check.Argument(directedStationMetres, 0, length, EvaluationSide.Automatic);
        double offset = direction == TrackTravelDirection.Forward ? directedStationMetres : length - directedStationMetres;
        if (offset == length) { return EndHeartlineMetres; }
        double station = StartHeartlineMetres + offset;
        if (offset > 0 && (station <= StartHeartlineMetres || station >= EndHeartlineMetres))
        { throw new ArithmeticException("The interior directed station cannot be represented on the geometry."); }
        return station;
    }

    /// <summary>Evaluates a physical rail in authored axes. Sided limits are named in the direction of the visit.</summary>
    public RailSample SampleRail(string railId, double directedStationMetres, TrackTravelDirection direction,
        EvaluationSide side = EvaluationSide.Automatic)
    {
        double station = HeartlineStation(directedStationMetres, direction);
        if (!Enum.IsDefined(side)) { throw new ArgumentOutOfRangeException(nameof(side)); }
        EvaluationSide actual = directedStationMetres == 0 ? EvaluationSide.Right
            : directedStationMetres == Edge.Occupancy.LengthMetres ? EvaluationSide.Left : side;
        if (direction == TrackTravelDirection.Reverse)
        {
            actual = actual == EvaluationSide.Left ? EvaluationSide.Right : EvaluationSide.Left;
        }
        return Rails.Evaluate(railId, station, actual);
    }

    internal void RequireDirection(TrackTravelDirection direction)
    {
        if (!Enum.IsDefined(direction) || direction == TrackTravelDirection.Reverse && !Edge.AllowsReverse)
        { throw new ArgumentException("The physical edge does not support this traversal direction.", nameof(direction)); }
    }
}

/// <summary>Rail IDs and signed area-vector sides at the two ends of a seam.</summary>
/// <remarks>Corresponding boundaries use their authored indices. Profile reversal applies to each boundary.</remarks>
public readonly record struct RailJunctionMatch(string FromRailId, string ToRailId, int FromMaterialSide,
    int ToMaterialSide, bool ReverseProfile = false);

/// <summary>Physical seam tolerances in metres and radians.</summary>
public readonly record struct RailJunctionTolerances(double PositionMetres, double GaugeMetres, double AngleRadians);

/// <summary>Geometry admission outcome at a route junction.</summary>
public enum RailJunctionStatus
{
    /// <summary>Corresponding rail ends satisfy the requested checks.</summary>
    Aligned,
    /// <summary>Corresponding rail ends exceed a junction tolerance.</summary>
    Mismatch,
    /// <summary>Rail identities cannot be paired unambiguously.</summary>
    AmbiguousCorrespondence,
    /// <summary>Evidence is insufficient to determine the requested quantity.</summary>
    Unresolved,
    /// <summary>Required dock alignment has not been established.</summary>
    DockNotReady
}

/// <summary>Validation of one directed seam, with observed mismatches and a convex-hull control bound for matched profiles.</summary>
/// <remarks>The control bound covers the profiles in the evaluated section frames with a world-resolution allowance.
/// It describes the modeled seam. Add independently established input and frame uncertainty for a physical clearance claim.</remarks>
public readonly record struct RailJunctionValidation(RailJunctionStatus Status, double? PositionMismatchMetres = null,
    double? GaugeMismatchMetres = null, double? FrameMismatchRadians = null, double? SectionControlBoundMetres = null);

/// <summary>Validates sided physical rail seams for static geometry and settled moving docks.</summary>
public static class RailJunction
{
    /// <summary>Checks a fixed connection at the exiting and entering ends of the two directed edges.</summary>
    public static RailJunctionValidation Validate(DirectedTrackGeometry from, TrackTravelDirection fromDirection,
        DirectedTrackGeometry to, TrackTravelDirection toDirection, IReadOnlyList<RailJunctionMatch> correspondence,
        RailJunctionTolerances tolerances) => ValidateCore(from, fromDirection, to, toDirection, correspondence, tolerances,
            RigidPose3d.Identity, RigidPose3d.Identity, requireSharedNode: true);

    /// <summary>Checks the rail seam at an explicitly declared, aligned, locked, and settled dock.</summary>
    public static RailJunctionValidation ValidateDock(DirectedTrackGeometry from, DirectedTrackGeometry to,
        RideDockConnection connection, RideMovingTrack assembly, RideTrackMotion motion,
        IReadOnlyList<RailJunctionMatch> correspondence, RailJunctionTolerances tolerances)
    {
        ArgumentNullException.ThrowIfNull(from);
        ArgumentNullException.ThrowIfNull(to);
        ArgumentNullException.ThrowIfNull(connection);
        ArgumentNullException.ThrowIfNull(assembly);
        bool fromMoves = from.Edge.Id == assembly.EdgeId;
        if (connection.From.EdgeId != from.Edge.Id || connection.To.EdgeId != to.Edge.Id
            || connection.MovingEdgeId != assembly.EdgeId || fromMoves == (to.Edge.Id == assembly.EdgeId))
        { throw new ArgumentException("The dock declaration must connect these edges with exactly one moving edge.", nameof(connection)); }
        motion.State.Pose.Validate(nameof(motion));
        if (!assembly.HasDock(connection.DockId) || !assembly.IsDocked(motion.State, connection.DockId)
            || motion.OriginLinearVelocityMetresPerSecond != default || motion.AngularVelocityRadiansPerSecond != default
            || motion.OriginLinearAccelerationMetresPerSecondSquared != default || motion.AngularAccelerationRadiansPerSecondSquared != default)
        { return new(RailJunctionStatus.DockNotReady); }
        return ValidateCore(from, connection.From.Direction, to, connection.To.Direction, correspondence, tolerances,
            fromMoves ? motion.State.Pose : RigidPose3d.Identity, fromMoves ? RigidPose3d.Identity : motion.State.Pose,
            requireSharedNode: false);
    }

    private static RailJunctionValidation ValidateCore(DirectedTrackGeometry from, TrackTravelDirection fromDirection,
        DirectedTrackGeometry to, TrackTravelDirection toDirection, IReadOnlyList<RailJunctionMatch> correspondence,
        RailJunctionTolerances tolerances, RigidPose3d fromPose, RigidPose3d toPose, bool requireSharedNode)
    {
        ArgumentNullException.ThrowIfNull(from);
        ArgumentNullException.ThrowIfNull(to);
        ArgumentNullException.ThrowIfNull(correspondence);
        from.RequireDirection(fromDirection);
        to.RequireDirection(toDirection);
        RequireTolerance(tolerances.PositionMetres);
        RequireTolerance(tolerances.GaugeMetres);
        RequireTolerance(tolerances.AngleRadians);
        if (requireSharedNode && from.Edge.ExitNode(fromDirection) != to.Edge.EntryNode(toDirection))
        { return new(RailJunctionStatus.Mismatch); }

        var fromIds = from.Rails.Arrangement.Rails.Select(rail => rail.Id).ToHashSet(StringComparer.Ordinal);
        var toIds = to.Rails.Arrangement.Rails.Select(rail => rail.Id).ToHashSet(StringComparer.Ordinal);
        if (correspondence.Count != fromIds.Count || correspondence.Count != toIds.Count)
        { return new(RailJunctionStatus.AmbiguousCorrespondence); }
        var centers = new List<(Vector3d From, Vector3d To)>(correspondence.Count);
        double position = 0, gauge = 0, angle = 0, control = 0, roundoff = 0;
        bool unresolved = false;
        foreach (RailJunctionMatch match in correspondence)
        {
            if (!fromIds.Remove(match.FromRailId) || !toIds.Remove(match.ToRailId)
                || match.FromMaterialSide is not (-1 or 1) || match.ToMaterialSide is not (-1 or 1))
            { return new(RailJunctionStatus.AmbiguousCorrespondence); }
            if (match.FromMaterialSide * (int)fromDirection != match.ToMaterialSide * (int)toDirection * (match.ReverseProfile ? -1 : 1))
            { return new(RailJunctionStatus.Mismatch); }
            RailSample a = from.SampleRail(match.FromRailId, from.Edge.Occupancy.LengthMetres, fromDirection);
            RailSample b = to.SampleRail(match.ToRailId, 0, toDirection);
            Vector3d ac = fromPose.TransformPoint(a.Position), bc = toPose.TransformPoint(b.Position);
            position = System.Math.Max(position, Distance(ac, bc));
            angle = System.Math.Max(angle, Angle(a.SectionFrame, fromPose, fromDirection, b.SectionFrame, toPose, toDirection));
            foreach (var prior in centers)
            { gauge = System.Math.Max(gauge, System.Math.Abs(Distance(ac, prior.From) - Distance(bc, prior.To))); }
            centers.Add((ac, bc));

            var aSections = from.Rails.Arrangement.GetRail(match.FromRailId).CrossSection.Boundaries;
            var bSections = to.Rails.Arrangement.GetRail(match.ToRailId).CrossSection.Boundaries;
            if (aSections.Count != bSections.Count) { unresolved = true; continue; }
            for (int j = 0; j < aSections.Count; j++)
            {
                var aSection = aSections[j];
                var bSection = bSections[j];
                if (!MatchingBasis(aSection, bSection, match.ReverseProfile)) { unresolved = true; continue; }
                for (int k = 0; k < aSection.ControlPoints.Count; k++)
                {
                    Vector3d p = fromPose.TransformPoint(a.TransformSectionPoint(aSection.ControlPoints[k]));
                    int other = match.ReverseProfile ? bSection.ControlPoints.Count - 1 - k : k;
                    Vector3d q = toPose.TransformPoint(b.TransformSectionPoint(bSection.ControlPoints[other]));
                    control = System.Math.Max(control, Distance(p, q));
                }
            }
        }

        double metresLimit = System.Math.Min(tolerances.PositionMetres, tolerances.GaugeMetres);
        if (roundoff > metresLimit / 4) { unresolved = true; }
        if (position - roundoff > tolerances.PositionMetres || gauge - roundoff > tolerances.GaugeMetres || angle > tolerances.AngleRadians)
        { return new(RailJunctionStatus.Mismatch, position, gauge, angle); }
        if (unresolved || System.Math.Max(position, control) + roundoff > tolerances.PositionMetres
            || gauge + roundoff > tolerances.GaugeMetres)
        { return new(RailJunctionStatus.Unresolved, position, gauge, angle); }
        return new(RailJunctionStatus.Aligned, position, gauge, angle, System.Math.BitIncrement(control + roundoff));

        double Distance(Vector3d a, Vector3d b)
        {
            double scale = System.Math.Max(MaxComponent(a), MaxComponent(b));
            roundoff = System.Math.Max(roundoff, 16 * (System.Math.BitIncrement(scale) - scale));
            return (a - b).Length;
        }
    }

    private static bool MatchingBasis(SplineCurve3d a, SplineCurve3d b, bool reverse)
    {
        var x = a.Definition;
        var y = b.Definition;
        if (x.Degree != y.Degree || x.ControlPointCount != y.ControlPointCount || x.Knots.Count != y.Knots.Count
            || a.Minimum != b.Minimum || a.Maximum != b.Maximum) { return false; }
        for (int i = 0; i < x.Knots.Count; i++)
        {
            double other = reverse ? a.Maximum - (y.Knots[^(i + 1)] - a.Minimum) : y.Knots[i];
            if (x.Knots[i] != other) { return false; }
        }
        for (int i = 0; i < x.Weights.Count; i++)
        {
            if (x.Weights[i] != (reverse ? y.Weights[^(i + 1)] : y.Weights[i])) { return false; }
        }
        return true;
    }

    private static double Angle(CurveFrame a, RigidPose3d aPose, TrackTravelDirection aDirection,
        CurveFrame b, RigidPose3d bPose, TrackTravelDirection bDirection)
    {
        Vector3d x = aPose.TransformDirection(a.Forward) * (int)aDirection;
        Vector3d y = aPose.TransformDirection(a.Left) * (int)aDirection;
        Vector3d z = aPose.TransformDirection(a.Up);
        Vector3d u = bPose.TransformDirection(b.Forward) * (int)bDirection;
        Vector3d v = bPose.TransformDirection(b.Left) * (int)bDirection;
        Vector3d w = bPose.TransformDirection(b.Up);
        return System.Math.Atan2((Vector3d.Cross(x, u) + Vector3d.Cross(y, v) + Vector3d.Cross(z, w)).Length,
            Vector3d.Dot(x, u) + Vector3d.Dot(y, v) + Vector3d.Dot(z, w) - 1);
    }

    private static double MaxComponent(Vector3d v) => System.Math.Max(System.Math.Abs(v.X),
        System.Math.Max(System.Math.Abs(v.Y), System.Math.Abs(v.Z)));

    private static void RequireTolerance(double value)
    {
        if (!double.IsFinite(value) || value <= 0) { throw new ArgumentOutOfRangeException(nameof(value)); }
    }
}
