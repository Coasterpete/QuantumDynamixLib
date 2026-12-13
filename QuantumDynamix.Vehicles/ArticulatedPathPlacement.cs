using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Operations;
using QuantumDynamix.Track;

namespace QuantumDynamix.Vehicles;

/// <summary>A caller-selected station branch on which the distance from the leading axle has at most one crossing.</summary>
/// <param name="MinimumStationMetres">Lower trailing-axle station in metres.</param>
/// <param name="MaximumStationMetres">Upper trailing-axle station in metres.</param>
public readonly record struct TrailingAxleBranch(double MinimumStationMetres, double MaximumStationMetres);

/// <summary>Outcome of a branch-constrained rigid wheelbase placement.</summary>
public enum ArticulatedPlacementStatus
{
    /// <summary>The axle spacing and frame were resolved on one branch.</summary>
    Complete,
    /// <summary>None of the supplied branch endpoints bracketed the requested crossing.</summary>
    NoMatchingBranch,
    /// <summary>More than one supplied branch contained a solution.</summary>
    Ambiguous,
    /// <summary>Numeric resolution, frame construction, or the supplied work budget was insufficient.</summary>
    Unresolved,
    /// <summary>Evaluation was cancelled.</summary>
    Cancelled
}

/// <summary>A kinematic axle pair and its rigid body frame on the supplied heartline.</summary>
/// <param name="LeadingStationMetres">Higher station axle in metres, even when travelling in reverse.</param>
/// <param name="TrailingStationMetres">Lower station axle in metres.</param>
/// <param name="LeadingAxle">Leading axle centre in world metres.</param>
/// <param name="TrailingAxle">Trailing axle centre in world metres.</param>
/// <param name="BodyFrame">Frame at the axle midpoint, with chord forward and bank-derived up.</param>
/// <param name="BranchIndex">Index within the supplied branch list.</param>
/// <param name="WheelbaseResidualMetres">Absolute spacing error in metres.</param>
public readonly record struct ArticulatedAxlePose(double LeadingStationMetres, double TrailingStationMetres,
    Vector3d LeadingAxle, Vector3d TrailingAxle, CurveFrame BodyFrame, int BranchIndex, double WheelbaseResidualMetres)
{
    /// <summary>Transforms a local wheel or attachment offset from the axle midpoint into world metres.</summary>
    public Vector3d TransformPoint(Vector3d bodyOffsetMetres) => BodyFrame.Position + BodyFrame.Transform(bodyOffsetMetres);

    /// <summary>Builds an orientation-independent world envelope around the body's reference point.</summary>
    public AxisAlignedBox3d EnclosingBounds(ClearanceEnvelope localEnvelope) =>
        new AxisAlignedBox3d(BodyFrame.Position, BodyFrame.Position).Expand(localEnvelope.EnclosingRadius);
}

/// <summary>One placement outcome, with a pose only when the complete stated contract was established.</summary>
/// <param name="Status">Placement status.</param>
/// <param name="Pose">Resolved pose when complete.</param>
/// <param name="Evaluations">Number of path evaluations performed.</param>
public readonly record struct ArticulatedPlacementResult(ArticulatedPlacementStatus Status, ArticulatedAxlePose? Pose,
    int Evaluations);

/// <summary>Level B kinematic placement of a rigid chord between two points on the same prescribed path.</summary>
/// <remarks>Supply separate single-crossing brackets for every branch eligible for the requested solve.
/// This solver does not certify branch uniqueness inside one bracket. A previous accepted branch index
/// can constrain a subsequent solve. A chain of adjacent bodies can reuse each trailing station as the
/// next leading station, with the common axle providing the shared attachment point.</remarks>
public static class ArticulatedPathPlacement
{
    /// <summary>Locates the trailing axle at a specified chord distance and computes its body frame.</summary>
    /// <param name="track">Heartline path providing station, tangent, and bank.</param>
    /// <param name="leadingStationMetres">Higher station axle position in metres.</param>
    /// <param name="wheelbaseMetres">Required rigid chord length in metres.</param>
    /// <param name="branches">Nonoverlapping candidate brackets, each on a caller-established single-crossing branch.</param>
    /// <param name="distanceToleranceMetres">Positive absolute spacing tolerance in metres.</param>
    /// <param name="maximumEvaluations">Total path evaluations, including frame placement.</param>
    /// <param name="preferredBranch">Optional retained branch index from a previous accepted solve with stable branch ordering.</param>
    /// <param name="cancellationToken">Cancellation observed between path evaluations.</param>
    /// <returns>A resolved axle pose or explicit branch, numerical, or coverage outcome.</returns>
    public static ArticulatedPlacementResult Place(HeartlineTrack track, double leadingStationMetres,
        double wheelbaseMetres, IReadOnlyList<TrailingAxleBranch> branches, double distanceToleranceMetres,
        int maximumEvaluations = 128, int? preferredBranch = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(track);
        return Place(new PlacementPath(track, null), leadingStationMetres, wheelbaseMetres, branches,
            distanceToleranceMetres, maximumEvaluations, preferredBranch, cancellationToken);
    }

    /// <summary>Places a rigid axle pair on the prepared heartlines of a fixed directed route.</summary>
    /// <remarks>Supply every eligible ordered single-crossing bracket in route metres. Reuse the prepared route and
    /// bracket ordering while moving the higher-station axle in either direction. Use the returned route stations
    /// with <see cref="GeometryBackedRoute.Locate"/> to recover the visits, including repeated visits to one edge.
    /// Body forward points toward increasing route station. At an interior seam the returned pose uses the next
    /// visit by default. Admit rail seams, fixed world geometry and the branch's continuity before calling this
    /// method. The method checks sided heartline positions, and charges both seam samples against the budget.</remarks>
    /// <param name="route">Fixed world-space bindings in directed visit order.</param>
    /// <param name="leadingRouteMetres">Higher axle station on the finite route, in metres.</param>
    /// <param name="wheelbaseMetres">Rigid axle-spacing length, in metres.</param>
    /// <param name="branches">Disjoint candidate brackets on the route distance axis.</param>
    /// <param name="distanceToleranceMetres">Positive absolute spacing and seam position tolerance, in metres.</param>
    /// <param name="maximumEvaluations">Shared budget for path and seam position samples.</param>
    /// <param name="preferredBranch">Optional previously accepted branch with stable bracket ordering.</param>
    /// <param name="cancellationToken">Cancellation observed between samples.</param>
    /// <returns>A pose in route stations or an explicit branch, numerical, or coverage outcome.</returns>
    public static ArticulatedPlacementResult PlaceOnRoute(GeometryBackedRoute route, double leadingRouteMetres,
        double wheelbaseMetres, IReadOnlyList<TrailingAxleBranch> branches, double distanceToleranceMetres,
        int maximumEvaluations = 128, int? preferredBranch = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(route);
        return Place(new PlacementPath(null, route), leadingRouteMetres, wheelbaseMetres, branches,
            distanceToleranceMetres, maximumEvaluations, preferredBranch, cancellationToken);
    }

    private static ArticulatedPlacementResult Place(PlacementPath path, double leadingStationMetres,
        double wheelbaseMetres, IReadOnlyList<TrailingAxleBranch> branches, double distanceToleranceMetres,
        int maximumEvaluations, int? preferredBranch, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(branches);
        if (!double.IsFinite(leadingStationMetres) || leadingStationMetres < 0
            || leadingStationMetres > path.Length || !(wheelbaseMetres > 0)
            || !double.IsFinite(wheelbaseMetres) || !(distanceToleranceMetres > 0) || !double.IsFinite(distanceToleranceMetres)
            || maximumEvaluations < 1 || branches.Count == 0 || preferredBranch is < 0 || preferredBranch >= branches.Count)
        {
            throw new ArgumentException("Supply valid stations, branch selection, wheelbase, tolerance, and budget.");
        }
        double previousEnd = -1;
        for (int i = 0; i < branches.Count; i++)
        {
            TrailingAxleBranch branch = branches[i];
            if (!double.IsFinite(branch.MinimumStationMetres) || !double.IsFinite(branch.MaximumStationMetres)
                || branch.MinimumStationMetres < 0 || branch.MinimumStationMetres <= previousEnd
                || branch.MaximumStationMetres <= branch.MinimumStationMetres
                || branch.MaximumStationMetres > leadingStationMetres)
            {
                throw new ArgumentException("Branch brackets must be ordered, disjoint and at or below the leading axle.", nameof(branches));
            }
            previousEnd = branch.MaximumStationMetres;
        }

        int evaluations = 0;
        ArticulatedAxlePose? solution = null;
        try
        {
            int first = preferredBranch ?? 0;
            int last = preferredBranch ?? branches.Count - 1;
            if (path.Route is { } route)
            {
                int firstVisit = route.Locate(branches[first].MinimumStationMetres).VisitIndex;
                int lastVisit = route.Locate(leadingStationMetres).VisitIndex;
                for (int visit = firstVisit + 1; visit <= lastVisit; visit++)
                {
                    double seam = route.VisitStart(visit);
                    if ((Position(seam, EvaluationSide.Left) - Position(seam)).Length > distanceToleranceMetres)
                    { return Result(ArticulatedPlacementStatus.Unresolved); }
                }
            }
            Vector3d leading = Position(leadingStationMetres);
            for (int i = first; i <= last; i++)
            {
                double start = branches[i].MinimumStationMetres;
                double end = branches[i].MaximumStationMetres;
                (double lowValue, Vector3d lowPoint, _) = Residual(start);
                (double highValue, Vector3d highPoint, _) = Residual(end);
                bool lowFits = System.Math.Abs(lowValue) <= distanceToleranceMetres;
                bool highFits = System.Math.Abs(highValue) <= distanceToleranceMetres;
                if (!lowFits && !highFits && System.Math.Sign(lowValue) == System.Math.Sign(highValue)) { continue; }
                if (solution.HasValue) { return Result(ArticulatedPlacementStatus.Ambiguous); }

                double station = lowFits ? start : end;
                Vector3d trailing = lowFits ? lowPoint : highPoint;
                double value = lowFits ? lowValue : highValue;
                if (!lowFits && !highFits)
                {
                    // Orient the residual to rise through zero. Reuse the evaluated tangent
                    // for Newton's step, while always retaining the authoritative branch bracket.
                    int sign = System.Math.Sign(highValue);
                    double startGuess = start + (end - start) * (lowValue / (lowValue - highValue));
                    if (!(startGuess > start && startGuess < end)) { startGuess = 0.5 * start + 0.5 * end; }
                    double slope = 0;
                    Inversion root = BracketedInversion.Solve(start, end, startGuess, distanceToleranceMetres,
                        maximumEvaluations, parameter =>
                        {
                            (value, trailing, slope) = Residual(parameter);
                            return (sign * value, 0);
                        }, _ => sign * slope);
                    if (!root.Converged) { return Result(ArticulatedPlacementStatus.Unresolved); }
                    station = root.Parameter;
                }

                Vector3d chord = leading - trailing;
                if (chord == Vector3d.Zero) { return Result(ArticulatedPlacementStatus.Unresolved); }
                Vector3d forward = chord.Normalized();
                double middleStation = 0.5 * station + 0.5 * leadingStationMetres;
                Charge();
                var middle = path.At(middleStation);
                Vector3d referenceUp = middle.Track.Frames.Evaluate(middle.Parameter)
                    .Banked(middle.Track.Banking.Evaluate(middle.Heartline, middle.Side).Value).Up;
                Vector3d left = Vector3d.Cross(referenceUp, forward);
                if (left.Length <= 1e-12) { return Result(ArticulatedPlacementStatus.Unresolved); }
                left = left.Normalized();
                CurveFrame frame = new(0.5 * leading + 0.5 * trailing, forward, left, Vector3d.Cross(forward, left));
                solution = new(leadingStationMetres, station, leading, trailing, frame, i, System.Math.Abs(value));
            }
            return solution.HasValue ? new(ArticulatedPlacementStatus.Complete, solution, evaluations)
                : Result(ArticulatedPlacementStatus.NoMatchingBranch);

            (double, Vector3d, double) Residual(double station)
            {
                Charge();
                var sample = path.At(station);
                var jet = sample.Track.Heartline.EvaluateTangentJet(sample.Parameter, sample.Side);
                Vector3d displacement = jet.Position - leading;
                double distance = displacement.Length;
                double slope = distance == 0 ? 0
                    : sample.Sign * Vector3d.Dot(displacement / distance, jet.FirstDerivative.Normalized());
                return (distance - wheelbaseMetres, jet.Position, slope);
            }

            Vector3d Position(double station, EvaluationSide side = EvaluationSide.Automatic)
            {
                Charge();
                var sample = path.At(station, side);
                return sample.Track.Heartline.Evaluate(sample.Parameter, sample.Side).Position;
            }
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return Result(ArticulatedPlacementStatus.Cancelled);
        }
        catch (Exception error) when (error is ArithmeticException or InvalidOperationException or ArgumentOutOfRangeException)
        {
            return Result(ArticulatedPlacementStatus.Unresolved);
        }

        void Charge()
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (evaluations == maximumEvaluations) { throw new InvalidOperationException("Placement work budget exhausted."); }
            evaluations++;
        }

        ArticulatedPlacementResult Result(ArticulatedPlacementStatus status) => new(status, null, evaluations);
    }

    private readonly record struct PlacementPath(HeartlineTrack? SingleTrack, GeometryBackedRoute? Route)
    {
        internal double Length => SingleTrack?.HeartlineStations.Length ?? Route!.LengthMetres;

        internal (HeartlineTrack Track, double Parameter, double Heartline, EvaluationSide Side, int Sign)
            At(double station, EvaluationSide side = EvaluationSide.Automatic)
        {
            if (SingleTrack is { } track)
            { return (track, track.HeartlineStations.Invert(station).Parameter, station, side, 1); }

            var position = Route!.Locate(station, side);
            var binding = Route.BindingAt(position.VisitIndex);
            var visitSide = position.DirectedStationMetres == 0 ? EvaluationSide.Right
                : position.DirectedStationMetres == binding.Edge.Occupancy.LengthMetres ? EvaluationSide.Left : side;
            int sign = (int)position.Traversal.Direction;
            var authoredSide = sign > 0 ? visitSide
                : visitSide == EvaluationSide.Left ? EvaluationSide.Right : EvaluationSide.Left;
            track = binding.Rails.Track;
            return (track, track.HeartlineStations.Invert(position.HeartlineStationMetres).Parameter,
                position.HeartlineStationMetres, authoredSide, sign);
        }
    }
}
