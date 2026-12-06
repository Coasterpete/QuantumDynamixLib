using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Geometry;

/// <summary>One knot of an explicitly piecewise-linear envelope reference trajectory.</summary>
/// <param name="TimeSeconds">Chronological time in seconds.</param>
/// <param name="WorldCenter">Envelope reference point in world metres.</param>
/// <param name="StationMetres">Optional station in metres for localization of witnesses.</param>
public readonly record struct ClearanceMotionKnot(double TimeSeconds, Vector3d WorldCenter, double? StationMetres = null);

/// <summary>One immutable vehicle, passenger, or obstacle envelope and its reference motion.</summary>
/// <remarks>The supplied piecewise-linear reference is the continuous model, or must be enclosed by an
/// independently established uncertainty allowance. An oriented box is bounded for every rotation by
/// its enclosing and, where available, contained spheres. A sampled physical pose history by itself
/// supplies no conservative bound on the interpolation error.</remarks>
public sealed class ClearanceMotion
{
    private readonly ClearanceMotionKnot[] knots;

    /// <summary>Creates a motion from at least two knots in strictly increasing time.</summary>
    /// <param name="id">Stable nonblank component identifier.</param>
    /// <param name="envelope">Sphere or local box with respect to the reference point.</param>
    /// <param name="knots">Finite knots copied into this motion.</param>
    public ClearanceMotion(string id, ClearanceEnvelope envelope, IEnumerable<ClearanceMotionKnot> knots)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        ArgumentNullException.ThrowIfNull(knots);
        this.knots = knots.ToArray();
        if (this.knots.Length < 2) { throw new ArgumentException("Supply at least two motion knots.", nameof(knots)); }
        for (int i = 0; i < this.knots.Length; i++)
        {
            ClearanceMotionKnot knot = this.knots[i];
            if (!double.IsFinite(knot.TimeSeconds) || knot.StationMetres is double s && !double.IsFinite(s)
                || i > 0 && !(knot.TimeSeconds > this.knots[i - 1].TimeSeconds))
            {
                throw new ArgumentException("Motion knots must be finite and strictly time-ordered.", nameof(knots));
            }
        }
        Id = id;
        Envelope = envelope;
        var centreBounds = new AxisAlignedBox3d(this.knots[0].WorldCenter, this.knots[0].WorldCenter);
        for (int i = 1; i < this.knots.Length; i++)
        {
            Vector3d centre = this.knots[i].WorldCenter;
            centreBounds = centreBounds.Union(new(centre, centre));
        }
        ContinuousBounds = centreBounds.Expand(envelope.EnclosingRadius);
    }

    /// <summary>Gets the component ID.</summary>
    public string Id { get; }
    /// <summary>Gets the immutable local envelope.</summary>
    public ClearanceEnvelope Envelope { get; }
    /// <summary>Gets the first covered time, in seconds.</summary>
    public double StartTime => knots[0].TimeSeconds;
    /// <summary>Gets the last covered time, in seconds.</summary>
    public double EndTime => knots[^1].TimeSeconds;
    /// <summary>Gets an outward-rounded box containing the envelope throughout its entire trajectory.</summary>
    public AxisAlignedBox3d ContinuousBounds { get; }

    internal ClearanceMotionKnot Knot(int index) => knots[index];
    internal int SegmentAt(double time)
    {
        int lo = 0, hi = knots.Length - 1;
        while (hi - lo > 1)
        {
            int mid = lo + (hi - lo) / 2;
            if (knots[mid].TimeSeconds <= time) { lo = mid; }
            else { hi = mid; }
        }
        return lo;
    }

    internal EnclosedVector Center(int segment, double time)
    {
        ClearanceMotionKnot a = knots[segment], b = knots[segment + 1];
        if (time == a.TimeSeconds || a.WorldCenter == b.WorldCenter) { return EnclosedVector.Point(a.WorldCenter); }
        if (time == b.TimeSeconds) { return EnclosedVector.Point(b.WorldCenter); }
        Interval t = Interval.Point(time);
        Interval start = Interval.Point(a.TimeSeconds);
        Interval fraction = ((t - start).DividePositive(Interval.Point(b.TimeSeconds) - start)).Unit();
        EnclosedVector origin = EnclosedVector.Point(a.WorldCenter);
        return origin + (EnclosedVector.Point(b.WorldCenter) - origin) * fraction;
    }

    internal double? Station(int segment, double time)
    {
        ClearanceMotionKnot a = knots[segment], b = knots[segment + 1];
        if (time == a.TimeSeconds) { return a.StationMetres; }
        if (time == b.TimeSeconds) { return b.StationMetres; }
        if (a.StationMetres is not double sa || b.StationMetres is not double sb) { return null; }
        double fraction = (time - a.TimeSeconds) / (b.TimeSeconds - a.TimeSeconds);
        double station = (1 - fraction) * sa + fraction * sb;
        return double.IsFinite(station) ? station : null;
    }
}

/// <summary>Immutable broad-phase index of continuous moving-envelope bounds.</summary>
/// <remarks>Use matching chronological coverage for each pair's narrow-phase screening. Overlap
/// of the full-trajectory bounds can represent components that pass at different times.</remarks>
public sealed class ClearanceMotionIndex
{
    private readonly SpatialIndex3d<ClearanceMotion> index;

    /// <summary>Creates a broad-phase index. Input order supplies stable zero-based numeric IDs.</summary>
    public ClearanceMotionIndex(IEnumerable<ClearanceMotion> motions)
    {
        ArgumentNullException.ThrowIfNull(motions);
        index = new(motions.Select((motion, id) =>
        {
            ArgumentNullException.ThrowIfNull(motion);
            return new SpatialItem<ClearanceMotion>(id, motion.ContinuousBounds, motion);
        }));
    }

    /// <summary>Gets the number of indexed trajectories.</summary>
    public int Count => index.Count;

    /// <summary>Looks up a motion by a zero-based input ID.</summary>
    /// <param name="id">Numeric ID returned by the broad phase.</param>
    /// <returns>The indexed motion with this ID, or null.</returns>
    public ClearanceMotion? GetMotion(long id) => index.TryGetItem(id, out var item) ? item.Value : null;

    /// <summary>Collects IDs whose trajectory bounds can admit separation below the requested margin.</summary>
    /// <param name="motion">Query trajectory.</param>
    /// <param name="settings">Required gap and uncertainty in metres. Explicit exclusions are applied by narrow-phase screening.</param>
    /// <param name="destination">Caller-owned output. Read the total count to detect a short buffer.</param>
    /// <returns>Total overlaps and the number of IDs written.</returns>
    public SpatialOverlapCount FindCandidates(ClearanceMotion motion, ClearanceSettings settings, Span<long> destination)
    {
        ArgumentNullException.ThrowIfNull(motion);
        ArgumentNullException.ThrowIfNull(settings);
        double margin = (Interval.Point(settings.RequiredGap) + Interval.Point(settings.Uncertainty)).High;
        return index.QueryOverlaps(motion.ContinuousBounds.Expand(margin), destination);
    }
}

/// <summary>Reference-point witness associated with a tested pair and instant.</summary>
/// <param name="TimeSeconds">Witness time in seconds.</param>
/// <param name="FirstStationMetres">First component's interpolated station, if available.</param>
/// <param name="SecondStationMetres">Second component's interpolated station, if available.</param>
/// <param name="FirstCenter">Approximate world centre of the first footprint in metres.</param>
/// <param name="SecondCenter">Approximate world centre of the second footprint in metres.</param>
public readonly record struct DynamicClearanceWitness(double TimeSeconds, double? FirstStationMetres,
    double? SecondStationMetres, Vector3d FirstCenter, Vector3d SecondCenter);

/// <summary>Clearance status, coverage diagnostics and distance bounds for one moving pair.</summary>
/// <param name="FirstId">First component ID.</param>
/// <param name="SecondId">Second component ID.</param>
/// <param name="Status">Physical interpretation under the supplied continuous model.</param>
/// <param name="Stop">Numerical termination or cancellation status.</param>
/// <param name="RelevantTime">Interference witness time, first unresolved or ambiguous interval, or complete requested window, in seconds.</param>
/// <param name="MinimumGapLowerBound">Lower bound in metres after the uncertainty allowance, when the full interval was bounded.</param>
/// <param name="MinimumGapUpperBound">Nominal upper bound in metres from a tested witness, if available.</param>
/// <param name="Witness">Geometric reference witness for the best evaluated distance bound, if available. It may be outside a separately reported ambiguous or unresolved interval.</param>
/// <param name="WorkUsed">Number of examined time nodes.</param>
public readonly record struct DynamicClearanceResult(string FirstId, string SecondId, ClearanceStatus Status,
    GeometryStop Stop, ParameterInterval RelevantTime, double? MinimumGapLowerBound,
    double? MinimumGapUpperBound, DynamicClearanceWitness? Witness, int WorkUsed);

/// <summary>Conservative time-aligned screening of moving envelope pairs.</summary>
public static class DynamicClearance
{
    /// <summary>Screens a moving pair over a closed time interval using outward-rounded bounds.</summary>
    /// <param name="first">First envelope and motion.</param>
    /// <param name="second">Second envelope and motion.</param>
    /// <param name="time">Requested time window in seconds, covered by both motions.</param>
    /// <param name="settings">Required gap, combined conservative uncertainty, exclusions and work budget.</param>
    /// <param name="minimumTimeIntervalSeconds">Smallest interval to subdivide, in seconds.</param>
    /// <param name="cancellationToken">Cooperative cancellation token.</param>
    /// <returns>Clearance classification, covered bounds, and witness information.</returns>
    public static DynamicClearanceResult Screen(ClearanceMotion first, ClearanceMotion second,
        ParameterInterval time, ClearanceSettings settings, double minimumTimeIntervalSeconds,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(settings);
        if (!(minimumTimeIntervalSeconds > 0) || !double.IsFinite(minimumTimeIntervalSeconds))
        {
            throw new ArgumentOutOfRangeException(nameof(minimumTimeIntervalSeconds));
        }
        var work = new GeometryWork(settings.Budget, cancellationToken);
        var relevant = time;
        double lower = double.PositiveInfinity;
        double upper = double.PositiveInfinity;
        DynamicClearanceWitness? witness = null;
        ParameterInterval? possible = null;
        ParameterInterval? unresolved = null;
        if (!double.IsFinite(time.Minimum) || !double.IsFinite(time.Maximum) || time.Minimum > time.Maximum
            || time.Minimum < System.Math.Max(first.StartTime, second.StartTime)
            || time.Maximum > System.Math.Min(first.EndTime, second.EndTime))
        {
            return Result(ClearanceStatus.InvalidGeometry, GeometryStop.NumericalFailure, fullBounds: false);
        }
        if (settings.IsExcluded(first.Id, second.Id))
        {
            return Result(ClearanceStatus.Excluded, GeometryStop.Complete, fullBounds: false);
        }

        try
        {
            Interval outer = Interval.Point(first.Envelope.EnclosingRadius) + Interval.Point(second.Envelope.EnclosingRadius);
            Interval? inner = first.Envelope.ContainedRadius is double a && second.Envelope.ContainedRadius is double b
                ? Interval.Point(a) + Interval.Point(b) : null;
            if (!outer.IsFinite) { throw new ArithmeticException("Combined envelope radius exceeds finite range."); }
            int i = first.SegmentAt(time.Minimum), j = second.SegmentAt(time.Minimum);
            double begin = time.Minimum;
            while (true)
            {
                double end = System.Math.Min(time.Maximum,
                    System.Math.Min(first.Knot(i + 1).TimeSeconds, second.Knot(j + 1).TimeSeconds));
                if (Visit(new(begin, end), 0))
                {
                    return Result(ClearanceStatus.DetectedInterference, GeometryStop.Complete, fullBounds: false);
                }
                if (end == time.Maximum) { break; }
                if (end == first.Knot(i + 1).TimeSeconds) { i++; }
                if (end == second.Knot(j + 1).TimeSeconds) { j++; }
                begin = end;
            }
            if (unresolved is ParameterInterval pending)
            {
                relevant = pending;
                return Result(ClearanceStatus.Unresolved, GeometryStop.Unresolved, fullBounds: true);
            }
            if (possible is ParameterInterval ambiguous)
            {
                relevant = ambiguous;
                return Result(ClearanceStatus.PossibleInterference, GeometryStop.Complete, fullBounds: true);
            }
            relevant = time;
            return Result(ClearanceStatus.ResolvedClear, GeometryStop.Complete, fullBounds: true);

            bool Visit(ParameterInterval interval, int depth)
            {
                relevant = interval;
                work.Charge(1);
                // Relative centre is affine on each common segment. Hulls of its endpoint components
                // enclose the entire interval, even for two moving envelopes with different knot grids.
                EnclosedVector from = first.Center(i, interval.Minimum) - second.Center(j, interval.Minimum);
                EnclosedVector to = first.Center(i, interval.Maximum) - second.Center(j, interval.Maximum);
                Interval distance = EnclosedVector.Hull(from, to).Norm();
                if (!distance.IsFinite) { throw new ArithmeticException("Relative motion exceeds finite bounds."); }
                double lowerHere = (distance - outer - Interval.Point(settings.Uncertainty)).Low;
                if (lowerHere >= settings.RequiredGap)
                {
                    lower = System.Math.Min(lower, lowerHere);
                    return false;
                }

                double t = ApproximateClosestTime(interval, from.Middle, to.Middle);
                EnclosedVector firstCenter = first.Center(i, t);
                EnclosedVector secondCenter = second.Center(j, t);
                Interval centerDistance = (firstCenter - secondCenter).Norm();
                if (inner is Interval contained)
                {
                    double nominalUpper = (centerDistance - contained).High;
                    if (nominalUpper < 0 || nominalUpper < upper)
                    {
                        upper = System.Math.Max(0, nominalUpper);
                        witness = new(t, first.Station(i, t), second.Station(j, t), firstCenter.Middle, secondCenter.Middle);
                    }
                    // A positive uncertainty allowance may displace the actual components.
                    if ((Interval.Point(nominalUpper) + Interval.Point(settings.Uncertainty)).High < 0)
                    {
                        relevant = new(t, t);
                        return true;
                    }
                    if (lowerHere > 0 && nominalUpper < settings.RequiredGap)
                    {
                        lower = System.Math.Min(lower, lowerHere);
                        possible ??= interval;
                        return false;
                    }
                }
                if (!interval.CanSplit || interval.Maximum - interval.Minimum <= minimumTimeIntervalSeconds
                    || distance.High - distance.Low <= settings.DistanceTolerance)
                {
                    lower = System.Math.Min(lower, lowerHere);
                    possible ??= interval;
                    witness ??= new(t, first.Station(i, t), second.Station(j, t), firstCenter.Middle, secondCenter.Middle);
                    return false;
                }
                if (depth >= work.Budget.MaximumDepth)
                {
                    lower = System.Math.Min(lower, lowerHere);
                    unresolved ??= interval;
                    return false;
                }
                var (left, right) = interval.Bisect();
                return Visit(left, depth + 1) || Visit(right, depth + 1);
            }
        }
        catch (GeometryHalt halt) { return Result(ClearanceStatus.Unresolved, halt.Stop, fullBounds: false); }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return Result(ClearanceStatus.InvalidGeometry, GeometryStop.NumericalFailure, fullBounds: false);
        }

        DynamicClearanceResult Result(ClearanceStatus status, GeometryStop stop, bool fullBounds) => new(first.Id,
            second.Id, status, stop, relevant, fullBounds && double.IsFinite(lower) ? lower : null,
            double.IsFinite(upper) ? upper : null, witness, work.Used);
    }

    private static double ApproximateClosestTime(ParameterInterval interval, Vector3d from, Vector3d to)
    {
        double scale = System.Math.Max(from.MaxAbsComponent, to.MaxAbsComponent);
        if (scale == 0) { return interval.Middle; }
        // This is solely a witness search hint. Every reported bound and overlap is established
        // using interval enclosures, so a poorly rounded trial time cannot prune a collision.
        Vector3d a = from / scale;
        Vector3d delta = to / scale - a;
        double squared = Vector3d.Dot(delta, delta);
        if (squared == 0) { return interval.Middle; }
        double u = System.Math.Clamp(-Vector3d.Dot(a, delta) / squared, 0, 1);
        double time = (1 - u) * interval.Minimum + u * interval.Maximum;
        return double.IsFinite(time) ? System.Math.Clamp(time, interval.Minimum, interval.Maximum) : interval.Middle;
    }
}
