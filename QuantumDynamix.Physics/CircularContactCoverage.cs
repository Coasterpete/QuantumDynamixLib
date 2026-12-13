using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Mathematics;
using static QuantumDynamix.Physics.StraightContactCoverage;

namespace QuantumDynamix.Physics;

// In-plane guide flight beside the outside of a stationary circular tube.
// All lengths in m, rates in m/s. Wheel axis stays perpendicular to the
// plane. A crown C <= R lies inside the sphere of radius R and attains it
// at the equator. The radial witness therefore realizes the global gap.
// Sectors are restrictions of one material circle in x > 0, ordered by y/x.
internal static class CircularContactCoverage
{
    internal readonly record struct Sector(int Id, double MinimumSlope, double MaximumSlope);
    internal readonly record struct Flight(int Wheel, int Rail, int Material, Sector[] Sectors,
        double BendRadius, double TubeRadius, CrownedWheelTread Tread,
        double X, double Y, double Vx, double Vy, double PositionError = 0, double VelocityError = 0);

    // Requires all material candidates. A null batch refuses the entire horizon.
    internal static Change[]? First(Flight[] flights, double seconds, double tolerance, int budget)
    {
        if (!(seconds > 0 && tolerance > 0) || !double.IsFinite(seconds + tolerance)
            || flights.Length == 0 || flights.Length > budget) { return null; }
        var seen = new HashSet<(int, int, int)>();
        var events = new List<(Flight Source, Change Hit)>();
        Interval time = new(0, seconds);
        foreach (var f in flights)
        {
            if (!seen.Add((f.Wheel, f.Rail, f.Material)) || --budget < f.Sectors.Length
                || !(f.BendRadius > f.TubeRadius && f.TubeRadius > 0 && f.Tread.CrownRadius <= f.Tread.Radius)
                || !(f.PositionError >= 0 && f.VelocityError >= 0)) { return null; }
            budget -= f.Sectors.Length;
            Interval x = Around(f.X, f.PositionError), y = Around(f.Y, f.PositionError);
            Interval u = Around(f.Vx, f.VelocityError), v = Around(f.Vy, f.VelocityError);
            Interval sx = x + time * u, sy = y + time * v;
            if (!sx.IsFinite || !sy.IsFinite || sx.Low <= 0) { return null; }
            Interval slope = sy.DividePositive(sx);
            int? owner = null;
            foreach (var sector in f.Sectors)
            {
                if (sector.MinimumSlope < slope.Low && slope.High < sector.MaximumSlope
                    && (owner is null || sector.Id < owner)) { owner = sector.Id; }
            }
            if (owner is null || !slope.IsFinite) { return null; }

            // The sign of |p+vt|²-D² equals that of the gap. At a root
            // the physical normal rate is the polynomial rate divided by 2D.
            Interval distance = Interval.Point(f.BendRadius) + Interval.Point(f.TubeRadius) + Interval.Point(f.Tread.Radius);
            if (!distance.IsFinite) { return null; }
            Interval gap = x * x + y * y - distance * distance;
            // Two exact subtractions by Sterbenz for an axial, touching start.
            if (f.PositionError == 0 && f.Y == 0 && f.X >= f.BendRadius && f.X <= 2 * f.BendRadius)
            {
                double offset = f.X - f.BendRadius;
                if (offset >= f.TubeRadius && offset <= 2 * f.TubeRadius && offset - f.TubeRadius == f.Tread.Radius)
                { gap = default; }
            }
            if (!TryFirstRoot(f.Wheel, f.Rail, f.Material, owner.Value, gap, Interval.Two * (x * u + y * v),
                Interval.Two * (u * u + v * v), seconds, tolerance, ref budget, out var hit)) { return null; }
            if (hit is not { } e) { continue; }
            Interval rate = new Interval(e.MinimumRate, e.MaximumRate).DividePositive(Interval.Two * distance);
            if (!rate.IsFinite) { return null; }
            events.Add((f, e with { MinimumRate = rate.Low, MaximumRate = rate.High }));
        }
        if (events.Count == 0) { return []; }
        var first = events.MinBy(item => item.Hit.Earliest);
        var batch = new List<Change>();
        foreach (var (source, hit) in events)
        {
            if (hit.Earliest > first.Hit.Latest) { continue; }
            if (hit != first.Hit && hit.Latest != 0 && !Identical(source, first.Source)) { return null; }
            batch.Add(hit);
        }
        return batch.OrderBy(x => x.Engaging).ThenBy(x => x.Wheel).ThenBy(x => x.Rail).ThenBy(x => x.Material).ToArray();

        static Interval Around(double x, double error) => Interval.Point(x) + new Interval(-error, error);
        static bool Identical(Flight a, Flight b) =>
            a.PositionError == 0 && b.PositionError == 0 && a.VelocityError == 0 && b.VelocityError == 0
            && (a.X, a.Y, a.Vx, a.Vy, a.Tread.Radius, a.BendRadius, a.TubeRadius)
            == (b.X, b.Y, b.Vx, b.Vy, b.Tread.Radius, b.BendRadius, b.TubeRadius);
    }
}
