using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.Splines.Surfaces;

/// <summary>A parameter direction of a tensor-product surface.</summary>
public enum SurfaceDirection
{
    /// <summary>The U parameter direction.</summary>
    U,
    /// <summary>The V parameter direction.</summary>
    V
}

/// <summary>Immutable polynomial or positive-weight rational FP64 tensor-product surface.</summary>
/// <remarks>Grid index is v * UAxis.ControlPointCount + u. Controls are in metres in a right-handed coordinate system.</remarks>
public sealed class SplineSurface3d
{
    private readonly Vector3d[] controls;
    private readonly double[] scaledWeights;
    private readonly bool polynomial;

    /// <summary>Creates a surface by copying the U-fast control and optional weight grids. Omitted weights are all one.</summary>
    public SplineSurface3d(SplineSurfaceAxis uAxis, SplineSurfaceAxis vAxis,
        IEnumerable<Vector3d> controlPoints, IEnumerable<double>? weights = null)
    {
        ArgumentNullException.ThrowIfNull(uAxis);
        ArgumentNullException.ThrowIfNull(vAxis);
        ArgumentNullException.ThrowIfNull(controlPoints);
        UAxis = uAxis;
        VAxis = vAxis;
        int count = checked(UCount * VCount);
        controls = controlPoints.ToArray();
        if (controls.Length != count) { throw new ArgumentException("Control grid size does not match its axes.", nameof(controlPoints)); }
        double[] supplied = weights?.ToArray() ?? Enumerable.Repeat(1.0, count).ToArray();
        if (supplied.Length != count || supplied.Any(w => !(w > 0) || !double.IsFinite(w)))
        { throw new ArgumentException("Supply one positive finite weight per control.", nameof(weights)); }
        double scale = supplied.Max();
        scaledWeights = supplied.Select(w => w / scale).ToArray();
        if (scaledWeights.Any(w => w == 0))
        { throw new ArgumentException("Surface weight ratios underflow double precision.", nameof(weights)); }
        polynomial = scaledWeights.All(w => w == 1);
        ControlPoints = Array.AsReadOnly(controls);
        Weights = Array.AsReadOnly(supplied);
        ValidateClosure(SurfaceDirection.U);
        ValidateClosure(SurfaceDirection.V);
    }

    /// <summary>Gets the U knot axis.</summary>
    public SplineSurfaceAxis UAxis { get; }

    /// <summary>Gets the V knot axis.</summary>
    public SplineSurfaceAxis VAxis { get; }

    /// <summary>Gets the immutable U-fast grid of control positions in metres.</summary>
    public IReadOnlyList<Vector3d> ControlPoints { get; }

    /// <summary>Gets the immutable U-fast grid of positive rational weights.</summary>
    public IReadOnlyList<double> Weights { get; }

    private int UCount => UAxis.ControlPointCount;
    private int VCount => VAxis.ControlPointCount;

    /// <summary>Evaluates a surface position in metres without computing derivatives.</summary>
    public Vector3d EvaluatePosition(double u, double v, EvaluationSide uSide = EvaluationSide.Automatic,
        EvaluationSide vSide = EvaluationSide.Automatic) => EvaluateOne(u, v, uSide, vSide, 0).Position;

    /// <summary>Evaluates a surface position and the available partials through total order two.</summary>
    /// <remarks>Automatic selects the right side at an interior knot and the inward side at an outer endpoint.
    /// Availability follows the axis multiplicity. Coordinates are not implicitly wrapped.</remarks>
    public SurfaceJet3d Evaluate(double u, double v, EvaluationSide uSide = EvaluationSide.Automatic,
        EvaluationSide vSide = EvaluationSide.Automatic) => EvaluateOne(u, v, uSide, vSide, 2);

    private SurfaceJet3d EvaluateOne(double u, double v, EvaluationSide uSide, EvaluationSide vSide, int order)
    {
        int entries = checked((order + 1) * (UAxis.Degree + VAxis.Degree + 2));
        Span<double> basis = entries <= 128 ? stackalloc double[entries] : new double[entries];
        return Evaluate(u, v, uSide, vSide, order, basis);
    }

    /// <summary>Evaluates surface jets into a caller-owned buffer. Successful preceding entries remain written if a sample fails.</summary>
    public void EvaluateBatch(ReadOnlySpan<SurfaceParameter> parameters, Span<SurfaceJet3d> destination,
        EvaluationSide uSide = EvaluationSide.Automatic, EvaluationSide vSide = EvaluationSide.Automatic)
    {
        if (destination.Length < parameters.Length) { throw new ArgumentException("The jet buffer is too short.", nameof(destination)); }
        int entries = checked(3 * (UAxis.Degree + VAxis.Degree + 2));
        Span<double> basis = entries <= 128 ? stackalloc double[entries] : new double[entries];
        for (int i = 0; i < parameters.Length; i++)
        {
            destination[i] = Evaluate(parameters[i].U, parameters[i].V, uSide, vSide, 2, basis);
        }
    }

    private SurfaceJet3d Evaluate(double u, double v, EvaluationSide uSide, EvaluationSide vSide, int order, Span<double> basis)
    {
        int nu = UAxis.Degree + 1;
        int nv = VAxis.Degree + 1;
        Span<double> ub = basis[..((order + 1) * nu)];
        Span<double> vb = basis[((order + 1) * nu)..];
        int orderU = order == 0 ? 0 : UAxis.AvailableOrder(u, uSide);
        int orderV = order == 0 ? 0 : VAxis.AvailableOrder(v, vSide);
        int firstU = UAxis.EvaluateBasis(u, uSide, orderU, ub);
        int firstV = VAxis.EvaluateBasis(v, vSide, orderV, vb);
        Span<HomogeneousPoint> sums = stackalloc HomogeneousPoint[6];
        sums.Clear();
        Vector3d origin = controls[firstV * UCount + firstU];
        for (int j = 0; j < nv; j++)
        {
            int index = (firstV + j) * UCount + firstU;
            for (int i = 0; i < nu; i++, index++)
            {
                Vector3d point = controls[index] - origin;
                double w = scaledWeights[index];
                double u0 = ub[i];
                double v0 = vb[j];
                Add(ref sums[0], point, (u0 * v0) * w);
                if (orderU >= 1) { Add(ref sums[1], point, (ub[nu + i] * v0) * w); }
                if (orderV >= 1) { Add(ref sums[2], point, (u0 * vb[nv + j]) * w); }
                if (orderU >= 2) { Add(ref sums[3], point, (ub[2 * nu + i] * v0) * w); }
                if (orderU >= 1 && orderV >= 1) { Add(ref sums[4], point, (ub[nu + i] * vb[nv + j]) * w); }
                if (orderV >= 2) { Add(ref sums[5], point, (u0 * vb[2 * nv + j]) * w); }
            }
        }

        double denominator = polynomial ? 1 : sums[0].W;
        if (!(denominator > 0) || !double.IsFinite(denominator))
        { throw new ArithmeticException("The surface denominator could not be resolved."); }
        Vector3d s = Numerator(sums[0]) / denominator;
        double wu = Weight(sums[1], polynomial);
        double wv = Weight(sums[2], polynomial);
        Vector3d su = orderU >= 1 ? (Numerator(sums[1]) - s * wu) / denominator : default;
        Vector3d sv = orderV >= 1 ? (Numerator(sums[2]) - s * wv) / denominator : default;
        Vector3d suu = orderU >= 2 ? (Numerator(sums[3]) - su * (2 * wu) - s * Weight(sums[3], polynomial)) / denominator : default;
        Vector3d suv = orderU >= 1 && orderV >= 1
            ? (Numerator(sums[4]) - su * wv - sv * wu - s * Weight(sums[4], polynomial)) / denominator : default;
        Vector3d svv = orderV >= 2 ? (Numerator(sums[5]) - sv * (2 * wv) - s * Weight(sums[5], polynomial)) / denominator : default;
        return new(origin + s, su, sv, suu, suv, svv, orderU, orderV);

        static void Add(ref HomogeneousPoint sum, Vector3d p, double coefficient)
        {
            sum += new HomogeneousPoint(p.X * coefficient, p.Y * coefficient, p.Z * coefficient, coefficient);
        }
        static Vector3d Numerator(HomogeneousPoint h) => new(h.X, h.Y, h.Z);
        static double Weight(HomogeneousPoint value, bool isPolynomial) => isPolynomial ? 0 : value.W;
    }

    /// <summary>Extracts the exact isoparametric curve, holding the selected axis at the supplied parameter.</summary>
    /// <remarks>The returned curve follows the domain and orientation of the other axis.</remarks>
    public SplineCurve3d ExtractIsoCurve(SurfaceDirection fixedDirection, double parameter,
        EvaluationSide side = EvaluationSide.Automatic)
    {
        var (fixedAxis, varyingAxis) = Axes(fixedDirection);
        Span<double> basis = fixedAxis.Degree < 128 ? stackalloc double[fixedAxis.Degree + 1] : new double[fixedAxis.Degree + 1];
        int start = fixedAxis.EvaluateBasis(parameter, side, 0, basis);
        var line = new HomogeneousPoint[varyingAxis.ControlPointCount];
        for (int current = 0; current < line.Length; current++)
        {
            for (int local = 0; local < basis.Length; local++)
            {
                int index = GridIndex(fixedDirection, start + local, current);
                if (basis[local] != 0) { line[current] += HomogeneousPoint.FromPoint(controls[index], scaledWeights[index]) * basis[local]; }
            }
        }
        return CurveSource.FromNet(new(varyingAxis.Degree, varyingAxis.Knots.ToArray(), line), varyingAxis.IsPeriodic).Spatial();
    }

    /// <summary>Inserts an interior knot along an open axis, preserving the parameterized surface.</summary>
    public SplineSurface3d InsertKnot(SurfaceDirection direction, double parameter, int count = 1)
    {
        var (axis, _) = Axes(direction);
        CheckEditable(axis);
        SplineCurveEditing.CheckInterior(axis.Definition, parameter);
        double[] knots = axis.Knots.ToArray();
        if (count < 1 || count > axis.Degree + 1 - SplineEditing.Multiplicity(knots, parameter))
        { throw new ArgumentOutOfRangeException(nameof(count), "The requested copies would exceed degree plus one."); }
        return EditAxis(direction, net =>
        {
            for (int i = 0; i < count; i++) { net = SplineEditing.Insert(net, parameter, HomogeneousPoint.Blend); }
            return net;
        });
    }

    /// <summary>Divides the surface along an open axis into two clamped pieces, retaining their original parameter intervals.</summary>
    public (SplineSurface3d Left, SplineSurface3d Right) Split(SurfaceDirection direction, double parameter)
    {
        var (axis, _) = Axes(direction);
        CheckEditable(axis);
        SplineCurveEditing.CheckInterior(axis.Definition, parameter);
        return (EditAxis(direction, net => SplineEditing.Restrict(net, axis.Minimum, parameter, HomogeneousPoint.Blend)),
            EditAxis(direction, net => SplineEditing.Restrict(net, parameter, axis.Maximum, HomogeneousPoint.Blend)));
    }

    private SplineSurface3d EditAxis(SurfaceDirection direction, Func<SplineNet<HomogeneousPoint>, SplineNet<HomogeneousPoint>> edit)
    {
        var (axis, other) = Axes(direction);
        double[] knots = axis.Knots.ToArray();
        var input = new HomogeneousPoint[axis.ControlPointCount];
        SplineSurfaceAxis? editedAxis = null;
        Vector3d[] points = [];
        double[] weights = [];
        for (int line = 0; line < other.ControlPointCount; line++)
        {
            for (int i = 0; i < input.Length; i++)
            {
                int index = GridIndex(direction, i, line);
                input[i] = HomogeneousPoint.FromPoint(controls[index], scaledWeights[index]);
            }
            SplineNet<HomogeneousPoint> current = edit(new(axis.Degree, knots, input));
            if (editedAxis is null)
            {
                editedAxis = new(axis.Degree, current.Knots);
                points = new Vector3d[checked(current.Controls.Length * other.ControlPointCount)];
                weights = new double[points.Length];
            }
            for (int i = 0; i < current.Controls.Length; i++)
            {
                int index = direction == SurfaceDirection.U ? line * current.Controls.Length + i : i * UCount + line;
                points[index] = current.Controls[i].ToPoint();
                weights[index] = current.Controls[i].W;
            }
        }
        return direction == SurfaceDirection.U ? new(editedAxis!, other, points, weights) : new(other, editedAxis!, points, weights);
    }

    private void ValidateClosure(SurfaceDirection direction)
    {
        var (axis, other) = Axes(direction);
        if (!axis.IsPeriodic) { return; }
        int unique = axis.ControlPointCount - axis.Degree;
        for (int line = 0; line < other.ControlPointCount; line++)
        {
            for (int i = 0; i < axis.Degree; i++)
            {
                int first = GridIndex(direction, i, line);
                int copy = GridIndex(direction, i + unique, line);
                if (controls[first] != controls[copy] || Weights[first] != Weights[copy])
                { throw new ArgumentException("Periodic grid lines must repeat the leading controls and weights exactly."); }
            }
        }
    }

    private (SplineSurfaceAxis First, SplineSurfaceAxis Second) Axes(SurfaceDirection direction) => direction switch
    {
        SurfaceDirection.U => (UAxis, VAxis),
        SurfaceDirection.V => (VAxis, UAxis),
        _ => throw new ArgumentOutOfRangeException(nameof(direction))
    };

    private int GridIndex(SurfaceDirection direction, int along, int other) =>
        direction == SurfaceDirection.U ? other * UCount + along : along * UCount + other;

    private static void CheckEditable(SplineSurfaceAxis axis)
    {
        if (axis.IsPeriodic) { throw new NotSupportedException("Edits along a periodic surface axis require a cyclic knot edit."); }
    }
}
