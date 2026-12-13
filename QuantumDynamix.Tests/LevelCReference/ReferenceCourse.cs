using System;
using QuantumDynamix.Math;
using Bcl = System.Math;

namespace QuantumDynamix.Tests.LevelCReference;

internal readonly record struct ReferenceRailPoint(Vector3d Position, Vector3d Forward, Vector3d SectionLeft, Vector3d SectionUp);

// Independent arc-length integration and rotation-minimizing transport for the approved synthetic course.
// The frame integration supplies a numerical reference. Its refinement residual is not a geometry enclosure.
internal sealed class ReferenceCourse
{
    internal const double Length = 36;
    internal const double RailRadius = 0.08;
    internal const double HalfGauge = 0.60;
    private const double CurveStart = 10;
    private const double CurveEnd = 28;
    private const double Span = CurveEnd - CurveStart;
    private readonly double step;
    private readonly FrameState[] nodes;

    internal ReferenceCourse(int curvedSteps)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(curvedSteps);
        step = Span / curvedSteps;
        nodes = new FrameState[curvedSteps + 1];
        nodes[0] = new(new(CurveStart, 0, 0), Vector3d.UnitY);
        for (int i = 1; i < nodes.Length; i++)
        {
            double start = CurveStart + step * (i - 1);
            double end = i == curvedSteps ? CurveEnd : CurveStart + step * i;
            nodes[i] = Integrate(nodes[i - 1], start, end);
        }
    }

    internal ReferenceRailPoint Rail(double station, int side, double angle)
    {
        if (side is not (-1 or 1) || !double.IsFinite(angle)) { throw new ArgumentOutOfRangeException(nameof(side)); }
        FrameState frame = Frame(station);
        var (tangent, tangentRate, bank, bankRate) = Shape(station);
        Vector3d up = Vector3d.Cross(tangent, frame.Left);
        var (sin, cos) = Bcl.SinCos(bank);
        Vector3d left = cos * frame.Left + sin * up;
        Vector3d rotationRate = Vector3d.Cross(tangent, tangentRate) + bankRate * tangent;
        Vector3d center = frame.Center + side * HalfGauge * left;
        Vector3d forward = (tangent + side * HalfGauge * Vector3d.Cross(rotationRate, left)).Normalized();
        Vector3d sectionLeft = (left - Vector3d.Dot(left, forward) * forward).Normalized();
        Vector3d sectionUp = Vector3d.Cross(forward, sectionLeft);
        var (radialUp, radialLeft) = Bcl.SinCos(angle);
        return new(center + RailRadius * (radialLeft * sectionLeft + radialUp * sectionUp), forward, sectionLeft, sectionUp);
    }

    internal Vector3d Centerline(double station) => Frame(station).Center;

    // The midpoint integration error follows ||T''|| <= 0.05 m^-2 on [10,28]. The extra
    // allowance is an independent bound on floating-point/evaluation error, supplied by the caller.
    internal static (Vector3d Center, double Radius) EncloseCenterline(double station, double maximumPanel,
        double evaluationAllowanceMetres)
    {
        ValidateStation(station);
        if (!double.IsFinite(maximumPanel) || maximumPanel <= 0 || !double.IsFinite(evaluationAllowanceMetres) || evaluationAllowanceMetres < 0)
        { throw new ArgumentOutOfRangeException(nameof(maximumPanel)); }
        if (station <= CurveStart) { return (new(station, 0, 0), evaluationAllowanceMetres); }
        double stop = Bcl.Min(station, CurveEnd);
        int count = checked((int)Bcl.Ceiling((stop - CurveStart) / maximumPanel));
        double width = (stop - CurveStart) / count;
        Vector3d area = new(CurveStart, 0, 0);
        for (int i = 0; i < count; i++) { area += width * Shape(CurveStart + width * (i + 0.5)).Tangent; }
        if (station > CurveEnd) { area += (station - CurveEnd) * Shape(CurveEnd).Tangent; }
        double truncation = (stop - CurveStart) * width * width * 0.05 / 24;
        return (area, Bcl.BitIncrement(truncation + evaluationAllowanceMetres));
    }

    private FrameState Frame(double station)
    {
        ValidateStation(station);
        if (station <= CurveStart) { return new(new(station, 0, 0), Vector3d.UnitY); }
        if (station >= CurveEnd) { return nodes[^1] with { Center = nodes[^1].Center + (station - CurveEnd) * Shape(CurveEnd).Tangent }; }
        int panel = Bcl.Min((int)((station - CurveStart) / step), nodes.Length - 2);
        return Integrate(nodes[panel], CurveStart + panel * step, station);
    }

    private static FrameState Integrate(FrameState initial, double start, double end)
    {
        double width = end - start;
        double middle = start + width / 2;
        FrameState a = Rate(start, initial.Left);
        FrameState b = Rate(middle, initial.Left + width / 2 * a.Left);
        FrameState c = Rate(middle, initial.Left + width / 2 * b.Left);
        FrameState d = Rate(end, initial.Left + width * c.Left);
        Vector3d center = initial.Center + width / 6 * (a.Center + 2 * b.Center + 2 * c.Center + d.Center);
        Vector3d left = initial.Left + width / 6 * (a.Left + 2 * b.Left + 2 * c.Left + d.Left);
        left = (left - Vector3d.Dot(left, d.Center) * d.Center).Normalized();
        return new(center, left);

        static FrameState Rate(double at, Vector3d left)
        {
            var (tangent, derivative, _, _) = Shape(at);
            return new(tangent, -Vector3d.Dot(derivative, left) * tangent);
        }
    }

    private static (Vector3d Tangent, Vector3d Derivative, double Bank, double BankRate) Shape(double station)
    {
        if (station <= CurveStart) { return (Vector3d.UnitX, default, 0, 0); }
        if (station >= CurveEnd) { return (new(Bcl.Cos(0.12), Bcl.Sin(0.12), 0), default, 0, 0); }
        double u = (station - CurveStart) / Span;
        double theta = 0.12 * u * u * u * (10 + u * (-15 + 6 * u));
        double thetaRate = 0.12 * 30 * u * u * (1 - u) * (1 - u) / Span;
        var (g, gCos) = Bcl.SinCos(2 * Bcl.PI * u);
        double grade = 0.035 * g * g * g;
        double gradeRate = 0.035 * 3 * g * g * gCos * 2 * Bcl.PI / Span;
        var (b, bCos) = Bcl.SinCos(Bcl.PI * u);
        double bank = 0.05 * b * b * b * b;
        double bankRate = 0.05 * 4 * b * b * bCos * b * Bcl.PI / Span;
        var (s, c) = Bcl.SinCos(theta);
        var (sg, cg) = Bcl.SinCos(grade);
        Vector3d tangent = new(cg * c, cg * s, sg);
        Vector3d derivative = thetaRate * new Vector3d(-cg * s, cg * c, 0)
            + gradeRate * new Vector3d(-sg * c, -sg * s, cg);
        return (tangent, derivative, bank, bankRate);
    }

    private static void ValidateStation(double station)
    {
        if (!double.IsFinite(station) || station < 0 || station > Length) { throw new ArgumentOutOfRangeException(nameof(station)); }
    }

    private readonly record struct FrameState(Vector3d Center, Vector3d Left);
}
