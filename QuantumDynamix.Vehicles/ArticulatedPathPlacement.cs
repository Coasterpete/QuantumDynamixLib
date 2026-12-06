using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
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
        ArgumentNullException.ThrowIfNull(branches);
        if (!double.IsFinite(leadingStationMetres) || leadingStationMetres < 0
            || leadingStationMetres > track.HeartlineStations.Length || !(wheelbaseMetres > 0)
            || !double.IsFinite(wheelbaseMetres) || !(distanceToleranceMetres > 0) || !double.IsFinite(distanceToleranceMetres)
            || maximumEvaluations < 1 || branches.Count == 0 || preferredBranch is < 0 || preferredBranch >= branches.Count)
        {
            throw new ArgumentException("Supply valid stations, branch selection, wheelbase, tolerance, and budget.");
        }
        double previousEnd = -1;
        foreach (TrailingAxleBranch branch in branches)
        {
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
            Vector3d leading = Position(leadingStationMetres);
            int first = preferredBranch ?? 0;
            int last = preferredBranch ?? branches.Count - 1;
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
                double parameter = track.HeartlineStations.Invert(middleStation).Parameter;
                Vector3d referenceUp = track.Frames.Evaluate(parameter).Banked(track.Banking.Evaluate(middleStation).Value).Up;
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
                double parameter = track.HeartlineStations.Invert(station).Parameter;
                var jet = track.Heartline.Evaluate(parameter);
                Vector3d displacement = jet.Position - leading;
                double distance = displacement.Length;
                double slope = distance == 0 ? 0
                    : Vector3d.Dot(displacement / distance, jet.FirstDerivative.Normalized());
                return (distance - wheelbaseMetres, jet.Position, slope);
            }

            Vector3d Position(double station)
            {
                Charge();
                double parameter = track.HeartlineStations.Invert(station).Parameter;
                return track.Heartline.Evaluate(parameter).Position;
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
}
