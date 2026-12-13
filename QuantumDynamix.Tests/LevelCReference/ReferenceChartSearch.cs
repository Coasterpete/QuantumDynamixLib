using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;
using Bcl = System.Math;

namespace QuantumDynamix.Tests.LevelCReference;

internal readonly record struct ReferenceChart(int RailSide, string MaterialBranch, double Start, double End,
    double MinimumAngle, double MaximumAngle);
internal readonly record struct ReferenceWheel(Vector3d Center, Vector3d Axle, double Radius, double HalfWidth, double CrownRadius);
internal readonly record struct ReferenceChartWitness(int RailSide, string MaterialBranch, double Station, double Angle,
    double Gap, Vector3d RailPoint, Vector3d WheelPoint);
internal enum ReferenceChartStatus { InteriorCandidate, Unresolved }
internal readonly record struct ReferenceChartResult(ReferenceChartStatus Status, ReferenceChartWitness? Witness = null);
internal readonly record struct ReferenceCoverage(ReferenceChartWitness[] Candidates, ReferenceChart[] Unresolved,
    int ExcludedCount);

internal static class ReferenceChartSearch
{
    internal static ReferenceCoverage ScreenCharts(ReferenceCourse course, IReadOnlyList<ReferenceChart> charts,
        ReferenceWheel wheel, double centerDeviationMetres, double? evaluationAllowanceMetres)
    {
        var candidates = new List<ReferenceChartWitness>();
        var unresolved = new List<ReferenceChart>();
        int excluded = 0;
        foreach (ReferenceChart chart in charts)
        {
            if (ExcludedOverInterval(chart, wheel, centerDeviationMetres, evaluationAllowanceMetres))
            {
                excluded++;
                continue;
            }
            // A local candidate remains useful for comparison. The chart stays open until all
            // other branches and the intervening time interval have conservative coverage.
            unresolved.Add(chart);
            if (Find(course, chart, wheel).Witness is ReferenceChartWitness found
                && !candidates.Any(other => SameWitness(found, other, 1e-5)))
            { candidates.Add(found); }
        }
        return new(candidates.ToArray(), unresolved.ToArray(), excluded);
    }

    // Nominal output ownership for witness station, independent of the search chart that found it.
    internal static int OwnerAt(double station) => station < 12 ? 0 : station < 24 ? 1 : 2;

    // Enclose a whole chart by a sphere around its centerline midpoint, for any rail frame.
    // A wheel envelope translated by a certified center-deviation bound covers wheel rotation as well.
    internal static bool ExcludedOverInterval(ReferenceChart chart, ReferenceWheel wheel, double centerDeviationMetres,
        double? evaluationAllowanceMetres)
    {
        Validate(chart, wheel);
        if (!double.IsFinite(centerDeviationMetres) || centerDeviationMetres < 0)
        { throw new ArgumentOutOfRangeException(nameof(centerDeviationMetres)); }
        if (evaluationAllowanceMetres is not double allowance) { return false; }
        double middle = (chart.Start + chart.End) / 2;
        var (center, radius) = ReferenceCourse.EncloseCenterline(middle, 0.02, allowance);
        double chartRadius = Bcl.BitIncrement(radius + (chart.End - chart.Start) / 2 + ReferenceCourse.HalfGauge + ReferenceCourse.RailRadius);
        double wheelRadius = Bcl.BitIncrement(double.Hypot(wheel.Radius, wheel.HalfWidth) + centerDeviationMetres);
        double separation = (wheel.Center - center).Length;
        // Include a world-scale arithmetic allowance in the comparison in addition to the supplied center bound.
        double roundoff = 64 * (Bcl.BitIncrement(1) - 1) * (center.Length + wheel.Center.Length + chartRadius + wheelRadius);
        return separation - roundoff > Bcl.BitIncrement(chartRadius + wheelRadius);
    }

    // Certify only separation. Each retained box still needs a branch or event proof.
    // The caller supplies an independent enclosure for the reference rail point and
    // for the wheel center over the entire proposed time interval.
    internal static bool ExcludedByMaterialSubdivision(ReferenceCourse course, ReferenceChart chart, ReferenceWheel wheel,
        double centerDeviationMetres, double? railPointAllowanceMetres, int maximumBoxes)
    {
        Validate(chart, wheel);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumBoxes);
        if (!double.IsFinite(centerDeviationMetres) || centerDeviationMetres < 0)
        { throw new ArgumentOutOfRangeException(nameof(centerDeviationMetres)); }
        if (railPointAllowanceMetres is not double allowance) { return false; }
        if (!double.IsFinite(allowance) || allowance < 0) { throw new ArgumentOutOfRangeException(nameof(railPointAllowanceMetres)); }

        double wheelSquared = Up(Up(wheel.Radius * wheel.Radius) + Up(wheel.HalfWidth * wheel.HalfWidth));
        double padding = Up(Up(Up(Bcl.Sqrt(wheelSquared)) + centerDeviationMetres) + allowance);
        var pending = new Stack<ReferenceChart>();
        pending.Push(chart);
        for (int i = 0; i < maximumBoxes && pending.TryPop(out var cell); i++)
        {
            double s = cell.Start / 2 + cell.End / 2;
            double a = cell.MinimumAngle / 2 + cell.MaximumAngle / 2;
            var point = course.Rail(s, chart.RailSide, a).Position;
            // On this course ||T'|| <= .05, ||bank' T + T x T'|| <= .086,
            // ||left''|| <= .09, and the offset-rail speed is >= .9484. The
            // normalized rail tangent rate is <= .11; the section-left and
            // section-up rates are <= .086 and .196. Thus ||d rail/ds|| < 1.08.
            double axial = Up(1.08 * Extent(cell.Start, cell.End, s));
            double radial = Up(ReferenceCourse.RailRadius * Extent(cell.MinimumAngle, cell.MaximumAngle, a));
            double distanceSquared = Down(Down(SquareLower(point.X, wheel.Center.X) + SquareLower(point.Y, wheel.Center.Y))
                + SquareLower(point.Z, wheel.Center.Z));
            double reach = Up(Up(padding + axial) + radial);
            if (distanceSquared > Up(reach * reach)) { continue; }

            if (axial >= radial)
            {
                if (!(cell.Start < s && s < cell.End)) { return false; }
                pending.Push(cell with { Start = s });
                pending.Push(cell with { End = s });
            }
            else
            {
                if (!(cell.MinimumAngle < a && a < cell.MaximumAngle)) { return false; }
                pending.Push(cell with { MinimumAngle = a });
                pending.Push(cell with { MaximumAngle = a });
            }
        }
        return pending.Count == 0;

        static double Up(double value) => Bcl.BitIncrement(value);
        static double Down(double value) => Bcl.Max(0, Bcl.BitDecrement(value));
        static double Extent(double low, double high, double midpoint) => Up(Bcl.Max(midpoint - low, high - midpoint));
        static double SquareLower(double a, double b)
        {
            double lower = Down(Bcl.Abs(a - b));
            return Down(lower * lower);
        }
    }

    // Independent 2-D trimmed-surface search. A local interior candidate is useful for comparison.
    // Ambiguous minima or a boundary witness retain unresolved coverage.
    internal static ReferenceChartResult Find(ReferenceCourse course, ReferenceChart chart, ReferenceWheel wheel)
    {
        Validate(chart, wheel);
        var axis = wheel.Axle.Normalized();
        var minima = new List<ReferenceChartWitness>();
        // The synthetic course is strictly increasing in world X. Use that to seed the
        // local search and keep the independent grid as a check for distinct branches.
        double low = 0, high = 1;
        for (int i = 0; i < 22; i++)
        {
            double middle = (low + high) / 2;
            if (course.Centerline(Station(middle)).X < wheel.Center.X) { low = middle; } else { high = middle; }
        }
        double stationSeed = Bcl.Clamp((low + high) / 2, 0.01, 0.99);
        var at = course.Rail(Station(stationSeed), chart.RailSide, 0);
        Vector3d radial = wheel.Center - (at.Position - ReferenceCourse.RailRadius * at.SectionLeft);
        double angleMiddle = Angle(0.5);
        double angle = Bcl.Atan2(Vector3d.Dot(radial, at.SectionUp), Vector3d.Dot(radial, at.SectionLeft));
        double angleSeed = 0.5 + Bcl.IEEERemainder(angle - angleMiddle, 2 * Bcl.PI) / (chart.MaximumAngle - chart.MinimumAngle);
        Record(Refine(stationSeed, Bcl.Clamp(angleSeed, 0.01, 0.99)));
        for (int i = 1; i <= 3; i++)
        {
            for (int j = 1; j <= 3; j++)
            {
                Record(Refine(i * 0.25, j * 0.25));
            }
        }
        return minima.Count == 1 ? new(ReferenceChartStatus.InteriorCandidate, minima[0]) : new(ReferenceChartStatus.Unresolved);

        void Record(ReferenceChartWitness? candidate)
        {
            if (candidate is ReferenceChartWitness witness && !minima.Any(prior => SameWitness(prior, witness, 1e-6)))
            { minima.Add(witness); }
        }

        ReferenceChartWitness? Refine(double s, double a)
        {
            const double h = 3e-5;
            for (int it = 0; it < 40; it++)
            {
                Probe center = Evaluate(s, a);
                if (!center.Regular || s <= h || s >= 1 - h || a <= h || a >= 1 - h) { return null; }
                double sp = Evaluate(s + h, a).Gap, sm = Evaluate(s - h, a).Gap;
                double ap = Evaluate(s, a + h).Gap, am = Evaluate(s, a - h).Gap;
                double g1 = (sp - sm) / (2 * h), g2 = (ap - am) / (2 * h);
                double h11 = (sp + sm - 2 * center.Gap) / (h * h), h22 = (ap + am - 2 * center.Gap) / (h * h);
                double h12 = (Evaluate(s + h, a + h).Gap - Evaluate(s + h, a - h).Gap
                    - Evaluate(s - h, a + h).Gap + Evaluate(s - h, a - h).Gap) / (4 * h * h);
                double determinant = h11 * h22 - h12 * h12;
                bool minimum = h11 > 0 && h22 > 0 && determinant > 1e-12 * h11 * h22;
                if (double.Hypot(g1, g2) < 5e-9 && minimum)
                {
                    if (Bcl.Abs(center.Axial) >= wheel.HalfWidth) { return null; }
                    return new(chart.RailSide, chart.MaterialBranch, Station(s), Angle(a), center.Gap, center.Rail, center.Wheel);
                }
                double ds = minimum ? (-h22 * g1 + h12 * g2) / determinant : -g1;
                double da = minimum ? (h12 * g1 - h11 * g2) / determinant : -g2;
                double scale = Bcl.Max(1, 4 * Bcl.Max(Bcl.Abs(ds), Bcl.Abs(da)));
                bool moved = false;
                for (double factor = 1 / scale; factor >= 1 / (4096 * scale); factor /= 2)
                {
                    double nextS = Bcl.Clamp(s + factor * ds, h, 1 - h), nextA = Bcl.Clamp(a + factor * da, h, 1 - h);
                    Probe next = Evaluate(nextS, nextA);
                    if (next.Regular && next.Gap < center.Gap)
                    { (s, a) = (nextS, nextA); moved = true; break; }
                }
                if (!moved) { return null; }
            }
            return null;
        }

        Probe Evaluate(double s, double a)
        {
            Vector3d point = course.Rail(Station(s), chart.RailSide, Angle(a)).Position;
            Vector3d delta = point - wheel.Center;
            double axial = Vector3d.Dot(delta, axis);
            Vector3d radial = delta - axial * axis;
            double radialLength = radial.Length;
            double meridian = radialLength - (wheel.Radius - wheel.CrownRadius);
            if (!(meridian > 0) || !(radialLength > 0)) { return new(double.PositiveInfinity, 0, default, default, false); }
            double meridianLength = double.Hypot(axial, meridian);
            double treadAxial = wheel.CrownRadius * axial / meridianLength;
            double treadRadial = wheel.Radius - wheel.CrownRadius + wheel.CrownRadius * meridian / meridianLength;
            Vector3d wheelPoint = wheel.Center + treadAxial * axis + treadRadial / radialLength * radial;
            return new(meridianLength - wheel.CrownRadius, treadAxial, point, wheelPoint, true);
        }

        double Station(double s) => chart.Start + s * (chart.End - chart.Start);
        double Angle(double a) => chart.MinimumAngle + a * (chart.MaximumAngle - chart.MinimumAngle);
    }

    internal static bool SameWitness(ReferenceChartWitness a, ReferenceChartWitness b, double positionTolerance) =>
        a.RailSide == b.RailSide && a.MaterialBranch == b.MaterialBranch
        && Bcl.Abs(a.Station - b.Station) <= positionTolerance
        && (a.RailPoint - b.RailPoint).Length <= positionTolerance && (a.WheelPoint - b.WheelPoint).Length <= positionTolerance;

    private static void Validate(ReferenceChart chart, ReferenceWheel wheel)
    {
        if (chart.RailSide is not (-1 or 1) || string.IsNullOrWhiteSpace(chart.MaterialBranch)
            || !double.IsFinite(chart.Start) || !double.IsFinite(chart.End) || chart.Start < 0 || chart.End > ReferenceCourse.Length
            || !(chart.Start < chart.End) || !double.IsFinite(chart.MinimumAngle) || !double.IsFinite(chart.MaximumAngle)
            || !(chart.MinimumAngle < chart.MaximumAngle) || !(wheel.Radius > 0) || !(wheel.HalfWidth > 0)
            || !(wheel.CrownRadius > wheel.HalfWidth) || wheel.Axle == default || !double.IsFinite(wheel.Radius)
            || !double.IsFinite(wheel.HalfWidth) || !double.IsFinite(wheel.CrownRadius))
        { throw new ArgumentException("Supply a bounded reference chart and finite crowned wheel."); }
    }

    private readonly record struct Probe(double Gap, double Axial, Vector3d Rail, Vector3d Wheel, bool Regular);
}
