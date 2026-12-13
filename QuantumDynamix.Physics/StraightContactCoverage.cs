using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Physics;

// Reduced fixed-normal flight only. Each supplied material branch has one
// interior radial witness, affine station and constant normal acceleration.
// The caller must establish this domain and supply all candidate branches.
// No inference of a global gap polynomial from sampled wheel queries.
internal static class StraightContactCoverage
{
    internal readonly record struct Chart(int Id, double Start, double End);
    internal readonly record struct Branch(int Wheel, int Rail, int Material, Chart[] Charts,
        double Station, double Speed, double Gap, double NormalSpeed, double Acceleration,
        double PositionError = 0, double SpeedError = 0, double AccelerationError = 0);
    internal readonly record struct Change(int Wheel, int Rail, int Material, int Owner,
        bool Engaging, double Earliest, double Latest, double MinimumRate, double MaximumRate);

    // Return only the earliest batch. Later events require new post-impact
    // motion and refreshed candidates. Null is unresolved, empty is no change.
    internal static Change[]? First(Branch[] branches, double seconds, double timeTolerance, int budget)
    {
        if (!(seconds > 0 && timeTolerance > 0) || !double.IsFinite(seconds + timeTolerance)
            || branches.Length == 0 || branches.Length > budget) { return null; }
        var seen = new HashSet<(int, int, int)>();
        var changes = new List<(Branch Branch, Change Event)>();
        Interval time = new(0, seconds);
        foreach (var b in branches)
        {
            if (--budget < 0 || !seen.Add((b.Wheel, b.Rail, b.Material))
                || b.Charts.Length > budget || b.PositionError < 0 || b.SpeedError < 0 || b.AccelerationError < 0)
            { return null; }
            budget -= b.Charts.Length;
            Interval station = Around(b.Station, b.PositionError) + time * Around(b.Speed, b.SpeedError);
            if (!station.IsFinite) { return null; }
            // Charts of one material are restrictions of the same straight line.
            // Require an interior owner over the entire swept station envelope.
            int? owner = null;
            foreach (var chart in b.Charts)
            {
                if (chart.Start < station.Low && station.High < chart.End && (owner is null || chart.Id < owner))
                { owner = chart.Id; }
            }
            if (owner is null) { return null; }
            Interval gap = Around(b.Gap, b.PositionError), speed = Around(b.NormalSpeed, b.SpeedError);
            Interval acceleration = Around(b.Acceleration, b.AccelerationError);
            if (!TryFirstRoot(b.Wheel, b.Rail, b.Material, owner.Value, gap, speed, acceleration,
                seconds, timeTolerance, ref budget, out var change)) { return null; }
            if (change is { } hit) { changes.Add((b, hit)); }
        }
        if (changes.Count == 0) { return []; }
        var first = changes.MinBy(x => x.Event.Earliest);
        var batch = new List<Change>();
        foreach (var (branch, change) in changes)
        {
            if (change.Earliest > first.Event.Latest) { continue; }
            if (change.Latest != 0 && branch != first.Branch && !SameExactGap(branch, first.Branch)) { return null; }
            batch.Add(change);
        }
        return batch.OrderBy(x => x.Engaging).ThenBy(x => x.Wheel).ThenBy(x => x.Rail).ThenBy(x => x.Material).ToArray();

        static Interval Around(double value, double error) => Interval.Point(value) + new Interval(-error, error);
        static bool SameExactGap(Branch x, Branch y) =>
            x.PositionError == 0 && x.SpeedError == 0 && x.AccelerationError == 0
            && y.PositionError == 0 && y.SpeedError == 0 && y.AccelerationError == 0
            && x.Gap == y.Gap && x.NormalSpeed == y.NormalSpeed && x.Acceleration == y.Acceleration;
    }

    // Isolate the first descending zero of a quadratic with enclosed coefficients.
    // The caller supplies the physical units of the polynomial and its rate.
    internal static bool TryFirstRoot(int wheel, int rail, int material, int owner,
        Interval gap, Interval speed, Interval acceleration, double seconds, double timeTolerance,
        ref int budget, out Change? change)
    {
        change = null;
        Interval time = new(0, seconds);
        Interval At(Interval t) => gap + t * (speed + Interval.Half * t * acceleration);
        Interval sweep = At(time), rates = speed + time * acceleration;
        if (!sweep.IsFinite || !rates.IsFinite || gap.Low < 0) { return false; }
        if (sweep.Low > 0) { return true; }
        bool touching = gap == default;
        if (touching && speed == default && acceleration == default) { return true; }
        if (touching && (rates.Low > 0 || speed == default && acceleration.Low > 0))
        {
            change = new(wheel, rail, material, owner, false, 0, 0, speed.Low, speed.High);
            return true;
        }
        if (touching && speed.High < 0)
        {
            change = new(wheel, rail, material, owner, true, 0, 0, speed.Low, speed.High);
            return true;
        }
        if (!(gap.Low > 0)) { return false; }
        double horizon = seconds;
        if (!(rates.High < 0 || speed == default && acceleration.High < 0))
        {
            // A convex gap can close and reopen between two clear endpoints.
            // Stop on the descending limb before every possible vertex.
            if (!(speed.High < 0 && acceleration.Low > 0)) { return false; }
            Interval vertex = (default(Interval) - speed).DividePositive(acceleration);
            if (At(vertex).Low > 0) { return true; }
            horizon = System.Math.Min(seconds, vertex.Low);
            if (!(horizon > 0)) { return false; }
        }
        Interval end = At(Interval.Point(horizon));
        if (end.Low > 0 && horizon == seconds) { return true; }
        if (!(end.High < 0)) { return false; }
        // Separate bisections for the earliest possible and latest possible
        // zero. An uncertain midpoint is never assigned a definite sign.
        double low = 0, high = horizon;
        for (int side = 0; side < 2; side++)
        {
            double l = 0, h = horizon;
            while ((Interval.Point(h) - Interval.Point(l)).High > timeTolerance / 4)
            {
                if (--budget < 0) { return false; }
                double mid = l + (h - l) / 2;
                if (!(l < mid && mid < h)) { return false; }
                Interval value = At(Interval.Point(mid));
                if (side == 0 ? value.Low > 0 : value.High >= 0) { l = mid; }
                else { h = mid; }
            }
            if (side == 0) { low = l; } else { high = h; }
        }
        Interval rate = speed + new Interval(low, high) * acceleration;
        if ((Interval.Point(high) - Interval.Point(low)).High > timeTolerance || !(rate.High < 0)) { return false; }
        change = new(wheel, rail, material, owner, true, low, high, rate.Low, rate.High);
        return true;
    }
}
