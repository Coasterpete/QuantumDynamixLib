using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

namespace QuantumDynamix.Geometry;

internal readonly record struct EnclosedControl(EnclosedVector A, Interval W)
{
    internal EnclosedVector Project() => A.Divide(W);
    internal static EnclosedControl Blend(EnclosedControl a, EnclosedControl b, KnotBlend blend) => Mix(a, b, blend.Enclosure);
    internal static EnclosedControl Mix(EnclosedControl a, EnclosedControl b, Interval fraction)
    {
        if (fraction == Interval.Point(0)) { return a; }
        if (fraction == Interval.One) { return b; }
        Interval complement = (Interval.One - fraction).Unit();
        return new(a.A * complement + b.A * fraction, a.W * complement + b.W * fraction);
    }

    internal static EnclosedControl Hull(EnclosedControl a, EnclosedControl b) =>
        new(EnclosedVector.Hull(a.A, b.A), Enclosure.Hull(a.W, b.W));
    internal EnclosedVector DerivativeNumerator(EnclosedControl derivative) => derivative.A * W - A * derivative.W;
    public static EnclosedControl operator -(EnclosedControl a, EnclosedControl b) =>
        new(a.A - b.A, Enclosure.Subtract(a.W, b.W));
    public static EnclosedControl operator *(EnclosedControl a, Interval s) => new(a.A * s, a.W * s);
}

internal static class BezierEnclosures
{
    internal static BoundedCurveSpan[] Extract(SplineCurve3d curve, GeometryWork work) =>
        CurveSpans(curve.Definition, curve.ControlPoints, work);

    internal static BoundedCurveSpan[] Extract(ScalarSpline scalar, GeometryWork work)
    {
        work.Charge(scalar.Coefficients.Count);
        return CurveSpans(scalar.Definition, scalar.Coefficients.Select(x => new Vector3d(x, 0, 0)).ToArray(), work);
    }

    private static BoundedCurveSpan[] CurveSpans(SplineDefinition axis, IReadOnlyList<Vector3d> points, GeometryWork work)
    {
        var (origin, controls) = Enclose(points, axis.Weights, work);
        var spans = SplineEditing.Extract(new SplineNet<EnclosedControl>(axis.Degree, axis.Knots.ToArray(), controls),
            EnclosedControl.Blend, charge: work.Charge);
        return spans.Select(s => new BoundedCurveSpan(new(s.Minimum, s.Maximum), s.Controls, origin)).ToArray();
    }

    internal static BoundedSurfacePatch[] Extract(SplineSurface3d surface, GeometryWork work)
    {
        var (origin, controls) = Enclose(surface.ControlPoints, surface.Weights, work);
        var u = surface.UAxis;
        var v = surface.VAxis;
        double[] uKnots = u.Knots.ToArray();
        double[] vKnots = v.Knots.ToArray();
        var rowSpans = new BezierSpan<EnclosedControl>[v.ControlPointCount][];
        for (int j = 0; j < rowSpans.Length; j++)
        {
            var row = controls.AsSpan(j * u.ControlPointCount, u.ControlPointCount).ToArray();
            rowSpans[j] = SplineEditing.Extract(new SplineNet<EnclosedControl>(u.Degree, uKnots, row),
                EnclosedControl.Blend, charge: work.Charge);
        }

        var patches = new List<BoundedSurfacePatch>();
        int nu = u.Degree + 1;
        int nv = v.Degree + 1;
        var column = new EnclosedControl[v.ControlPointCount];
        for (int a = 0; a < rowSpans[0].Length; a++)
        {
            BezierSpan<EnclosedControl>[][] columns = new BezierSpan<EnclosedControl>[nu][];
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < column.Length; j++) { column[j] = rowSpans[j][a].Controls[i]; }
                columns[i] = SplineEditing.Extract(new SplineNet<EnclosedControl>(v.Degree, vKnots, column),
                    EnclosedControl.Blend, charge: work.Charge);
            }
            var uSpan = rowSpans[0][a];
            for (int b = 0; b < columns[0].Length; b++)
            {
                work.Charge((long)nu * nv);
                var grid = new EnclosedControl[checked(nu * nv)];
                for (int j = 0; j < nv; j++)
                {
                    for (int i = 0; i < nu; i++) { grid[j * nu + i] = columns[i][b].Controls[j]; }
                }
                var vSpan = columns[0][b];
                patches.Add(new(new(uSpan.Minimum, uSpan.Maximum), new(vSpan.Minimum, vSpan.Maximum), nu, nv, grid, origin));
            }
        }
        return patches.ToArray();
    }

    private static (EnclosedVector Origin, EnclosedControl[] Controls) Enclose(IReadOnlyList<Vector3d> points,
        IReadOnlyList<double> weights, GeometryWork work)
    {
        work.Charge(points.Count);
        EnclosedVector origin = EnclosedVector.Point(points[0]);
        double max = weights.Max();
        var controls = new EnclosedControl[points.Count];
        for (int i = 0; i < controls.Length; i++)
        {
            Interval w = weights[i] == max ? Interval.One : Interval.Point(weights[i]).DividePositive(Interval.Point(max));
            controls[i] = new((EnclosedVector.Point(points[i]) - origin) * w, w);
        }
        return (origin, controls);
    }

    internal static (EnclosedControl[] Left, EnclosedControl[] Right) Split(ReadOnlySpan<EnclosedControl> vertices, Interval fraction)
    {
        var copy = vertices.ToArray();
        var left = new EnclosedControl[copy.Length];
        var right = new EnclosedControl[copy.Length];
        left[0] = copy[0];
        right[^1] = copy[^1];
        for (int i = 1; i < copy.Length; i++)
        {
            for (int j = 0; j < copy.Length - i; j++)
            { copy[j] = EnclosedControl.Mix(copy[j], copy[j + 1], fraction); }
            left[i] = copy[0];
            right[^(i + 1)] = copy[copy.Length - i - 1];
        }
        return (left, right);
    }

    internal static EnclosedControl Sample(ReadOnlySpan<EnclosedControl> vertices, Interval fraction)
    {
        if (fraction == Interval.Point(0)) { return vertices[0]; }
        if (fraction == Interval.One) { return vertices[^1]; }
        Span<EnclosedControl> copy = vertices.Length <= 32 ? stackalloc EnclosedControl[vertices.Length]
            : new EnclosedControl[vertices.Length];
        vertices.CopyTo(copy);
        for (int n = copy.Length - 1; n > 0; n--)
        {
            for (int i = 0; i < n; i++) { copy[i] = EnclosedControl.Mix(copy[i], copy[i + 1], fraction); }
        }
        return copy[0];
    }

    internal static AxisAlignedBox3d Hull(EnclosedControl[] controls, EnclosedVector origin)
    {
        EnclosedVector limits = controls[0].Project();
        for (int i = 1; i < controls.Length; i++) { limits = EnclosedVector.Hull(limits, controls[i].Project()); }
        return (limits + origin).Box;
    }
}

internal sealed class BoundedCurveSpan(ParameterInterval domain, EnclosedControl[] controls, EnclosedVector origin)
{
    internal ParameterInterval Domain { get; } = domain;
    internal EnclosedControl[] Controls { get; } = controls;
    internal EnclosedVector Origin { get; } = origin;
    internal GeometryRegion Region => new(Domain);
    internal AxisAlignedBox3d Bounds => BezierEnclosures.Hull(Controls, Origin);
    internal EnclosedVector Start => Controls[0].Project() + Origin;
    internal EnclosedVector End => Controls[^1].Project() + Origin;
    internal int Degree => Controls.Length - 1;

    internal EnclosedVector At(double p) => BezierEnclosures.Sample(Controls,
        new KnotBlend(p, Domain.Minimum, Domain.Maximum).Enclosure).Project() + Origin;

    internal (BoundedCurveSpan Left, BoundedCurveSpan Right) Split()
    {
        var (leftDomain, rightDomain) = Domain.Bisect();
        var (left, right) = BezierEnclosures.Split(Controls,
            new KnotBlend(Domain.Middle, Domain.Minimum, Domain.Maximum).Enclosure);
        return (new(leftDomain, left, Origin), new(rightDomain, right, Origin));
    }

    internal double ChordDeviation(Vector3d start, Vector3d end)
    {
        EnclosedVector a = EnclosedVector.Point(start) - Origin;
        EnclosedVector b = EnclosedVector.Point(end) - Origin;
        double maximum = 0;
        double minWeight = Controls.Min(x => x.W.Low);
        // Bernstein coefficients of A - W*L, with L the segment's affine parameterization.
        for (int i = 0; i <= Degree + 1; i++)
        {
            EnclosedVector residual = default;
            Interval fraction = new KnotBlend(i, 0, Degree + 1).Enclosure;
            if (i <= Degree)
            { residual += (Controls[i].A - a * Controls[i].W) * (Interval.One - fraction).Unit(); }
            if (i > 0)
            { residual += (Controls[i - 1].A - b * Controls[i - 1].W) * fraction; }
            maximum = System.Math.Max(maximum, residual.Norm().High);
        }
        return Interval.Point(maximum).DividePositive(Interval.Point(minWeight)).High;
    }

    internal double TangentAngle()
    {
        EnclosedControl hull = Controls.Aggregate(EnclosedControl.Hull);
        EnclosedControl d = Controls[1] - Controls[0];
        for (int i = 2; i < Controls.Length; i++) { d = EnclosedControl.Hull(d, Controls[i] - Controls[i - 1]); }
        return hull.DerivativeNumerator(d).AngleDiameter();
    }
}

internal sealed class BoundedSurfacePatch(ParameterInterval u, ParameterInterval v, int nu, int nv,
    EnclosedControl[] controls, EnclosedVector origin, int depthU = 0, int depthV = 0)
{
    internal ParameterInterval U { get; } = u;
    internal ParameterInterval V { get; } = v;
    internal int DepthU { get; } = depthU;
    internal int DepthV { get; } = depthV;
    internal int ControlCount => controls.Length;
    internal GeometryRegion Region => new(U, V);
    internal AxisAlignedBox3d Bounds => BezierEnclosures.Hull(controls, origin);

    internal EnclosedVector At(double pu, double pv)
    {
        Interval fu = new KnotBlend(pu, U.Minimum, U.Maximum).Enclosure;
        Interval fv = new KnotBlend(pv, V.Minimum, V.Maximum).Enclosure;
        Span<EnclosedControl> line = nv <= 32 ? stackalloc EnclosedControl[nv] : new EnclosedControl[nv];
        for (int j = 0; j < nv; j++) { line[j] = BezierEnclosures.Sample(controls.AsSpan(j * nu, nu), fu); }
        return BezierEnclosures.Sample(line, fv).Project() + origin;
    }

    internal (BoundedSurfacePatch Left, BoundedSurfacePatch Right) Split(bool alongU)
    {
        ParameterInterval axis = alongU ? U : V;
        var (leftDomain, rightDomain) = axis.Bisect();
        var left = new EnclosedControl[controls.Length];
        var right = new EnclosedControl[controls.Length];
        Interval fraction = new KnotBlend(axis.Middle, axis.Minimum, axis.Maximum).Enclosure;
        var line = new EnclosedControl[alongU ? nu : nv];
        for (int j = 0; j < (alongU ? nv : nu); j++)
        {
            for (int i = 0; i < line.Length; i++) { line[i] = controls[alongU ? j * nu + i : i * nu + j]; }
            var (a, b) = BezierEnclosures.Split(line, fraction);
            for (int i = 0; i < line.Length; i++)
            {
                int index = alongU ? j * nu + i : i * nu + j;
                left[index] = a[i];
                right[index] = b[i];
            }
        }
        return alongU
            ? (new(leftDomain, V, nu, nv, left, origin, DepthU + 1, DepthV),
                new(rightDomain, V, nu, nv, right, origin, DepthU + 1, DepthV))
            : (new(U, leftDomain, nu, nv, left, origin, DepthU, DepthV + 1),
                new(U, rightDomain, nu, nv, right, origin, DepthU, DepthV + 1));
    }

    internal double TriangleDeviation(Vector3d p00, Vector3d p10, Vector3d p01, Vector3d p11)
    {
        // First enclose S - B with B the bilinear corner interpolant. Then use the
        // same-parameter error between B and the two planar triangles: |twist|/4.
        Span<EnclosedVector> corners = [EnclosedVector.Point(p00) - origin, EnclosedVector.Point(p10) - origin,
            EnclosedVector.Point(p01) - origin, EnclosedVector.Point(p11) - origin];
        double maximum = 0;
        for (int j = 0; j <= nv; j++)
        {
            Interval vPart = new KnotBlend(j, 0, nv).Enclosure;
            for (int i = 0; i <= nu; i++)
            {
                Interval uPart = new KnotBlend(i, 0, nu).Enclosure;
                EnclosedVector residual = default;
                for (int b = 0; b <= 1; b++)
                {
                    for (int a = 0; a <= 1; a++)
                    {
                        if (i - a < 0 || i - a >= nu || j - b < 0 || j - b >= nv) { continue; }
                        Interval fraction = (a == 0 ? (Interval.One - uPart).Unit() : uPart)
                            * (b == 0 ? (Interval.One - vPart).Unit() : vPart);
                        EnclosedControl control = controls[(j - b) * nu + i - a];
                        residual += (control.A - corners[b * 2 + a] * control.W) * fraction;
                    }
                }
                maximum = System.Math.Max(maximum, residual.Norm().High);
            }
        }
        double floor = controls.Min(c => c.W.Low);
        Interval bilinearError = Interval.Point(maximum).DividePositive(Interval.Point(floor));
        Interval twist = (corners[3] - corners[2] - corners[1] + corners[0]).Norm();
        return (bilinearError + twist * Interval.Point(0.25)).High;
    }

    internal double NormalAngle()
    {
        EnclosedControl hull = controls.Aggregate(EnclosedControl.Hull);
        EnclosedControl du = controls[1] - controls[0];
        EnclosedControl dv = controls[nu] - controls[0];
        for (int j = 0; j < nv; j++)
        {
            for (int i = 0; i < nu; i++)
            {
                int k = j * nu + i;
                if (i + 1 < nu) { du = EnclosedControl.Hull(du, controls[k + 1] - controls[k]); }
                if (j + 1 < nv) { dv = EnclosedControl.Hull(dv, controls[k + nu] - controls[k]); }
            }
        }
        return hull.DerivativeNumerator(du).Cross(hull.DerivativeNumerator(dv)).AngleDiameter();
    }
}
