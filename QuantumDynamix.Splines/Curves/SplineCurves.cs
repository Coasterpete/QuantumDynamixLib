using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;

namespace QuantumDynamix.Splines.Curves;

/// <summary>A point and available derivatives through third order with respect to curve parameter.</summary>
public readonly record struct CurveJet3d
{
    private readonly Vector3d first;
    private readonly Vector3d second;
    private readonly Vector3d third;
    /// <summary>Point in the coordinate frame of the geometry.</summary>
    public Vector3d Position { get; }
    /// <summary>Highest available derivative order, with zero denoting the value.</summary>
    public int DerivativeOrder { get; }
    /// <summary>First derivative with respect to the independent variable, if available.</summary>
    public Vector3d FirstDerivative => Derivative(1);
    /// <summary>Second derivative with respect to the independent variable, if available.</summary>
    public Vector3d SecondDerivative => Derivative(2);
    /// <summary>Third derivative with respect to the independent variable, if available.</summary>
    public Vector3d ThirdDerivative => Derivative(3);
    internal CurveJet3d(Vector3d position, Vector3d first, Vector3d second, Vector3d third, int order)
    { Position = position; this.first = first; this.second = second; this.third = third; DerivativeOrder = order; }
    /// <summary>Returns the requested derivative, or the value at order zero. An unavailable order fails.</summary>
    public Vector3d Derivative(int order)
    {
        if (order is < 0 or > 3) { throw new ArgumentOutOfRangeException(nameof(order)); }
        if (order > DerivativeOrder) { throw new InvalidOperationException("Requested derivative is discontinuous; request a sided limit."); }
        return order switch { 0 => Position, 1 => first, 2 => second, _ => third };
    }
}

/// <summary>Immutable spatial B-spline/NURBS curve. Parameter derivatives are not station derivatives.</summary>
public sealed class SplineCurve3d
{
    private readonly Vector3d[] controls;
    private readonly bool useReducedTangentJet;
    private readonly bool constant;
    /// <summary>Knot, degree and weight data shared by all evaluations.</summary>
    public SplineDefinition Definition { get; }
    /// <summary>Ordered control polygon of the curve.</summary>
    public IReadOnlyList<Vector3d> ControlPoints { get; }
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Definition.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Definition.Maximum;

    /// <summary>Copies one control point per coefficient of the supplied basis.</summary>
    public SplineCurve3d(SplineDefinition definition, IEnumerable<Vector3d> controlPoints)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(controlPoints);
        controls = controlPoints.ToArray();
        if (controls.Length != definition.ControlPointCount) { throw new ArgumentException("Control count does not match the spline definition.", nameof(controlPoints)); }
        Definition = definition;
        ControlPoints = Array.AsReadOnly(controls);
        constant = controls.AsSpan().IndexOfAnyExcept(controls[0]) < 0;
        useReducedTangentJet = definition.SupportsReducedSpatialJet
            && controls.All(point => point.MaxAbsComponent <= 1e100);
        if (definition.IsPeriodic)
        {
            double positionScale = System.Math.Max(1, controls.Max(p => (p - controls[0]).Length));
            for (int order = 0; order < definition.Degree; order++)
            {
                Vector3d a = EvaluateDerivative(Minimum, order, EvaluationSide.Right);
                Vector3d b = EvaluateDerivative(Maximum, order, EvaluationSide.Left);
                double scale = order == 0 ? positionScale : System.Math.Max(1, System.Math.Max(a.Length, b.Length));
                if ((a - b).Length > 1e-9 * scale)
                { throw new ArgumentException("Periodic curve does not match through degree minus one derivatives.", nameof(controlPoints)); }
            }
        }
    }

    /// <summary>Constructs an endpoint-clamped spline with the supplied degree.</summary>
    public static SplineCurve3d Clamped(IEnumerable<Vector3d> controls, int degree = 5, IEnumerable<double>? weights = null)
    {
        ArgumentNullException.ThrowIfNull(controls);
        Vector3d[] points = controls.ToArray();
        return new(SplineDefinition.Clamped(points.Length, degree, weights), points);
    }

    /// <summary>Constructs a repeating spline with periodic boundary treatment.</summary>
    public static SplineCurve3d Periodic(IEnumerable<Vector3d> controls, int degree = 5, IEnumerable<double>? weights = null)
    {
        ArgumentNullException.ThrowIfNull(controls);
        Vector3d[] points = controls.ToArray();
        double[] supplied = weights?.ToArray() ?? Enumerable.Repeat(1.0, points.Length).ToArray();
        if (supplied.Length != points.Length) { throw new ArgumentException("Weight count must match controls.", nameof(weights)); }
        return new(SplineDefinition.UniformPeriodic(points.Length, degree, supplied.Concat(supplied.Take(degree))),
            points.Concat(points.Take(degree)));
    }

    /// <summary>Evaluates position and available derivatives through third order with the selected knot side.</summary>
    public CurveJet3d Evaluate(double parameter, EvaluationSide side = EvaluationSide.Automatic) =>
        Evaluate(parameter, side, 3);

    internal CurveJet3d EvaluateTangentJet(double parameter, EvaluationSide side) =>
        Evaluate(parameter, side, useReducedTangentJet ? 1 : 3);

    internal CurveJet3d Evaluate(double parameter, EvaluationSide side, int derivativeOrder)
    {
        CheckJetOrder(derivativeOrder);
        long entries = BasisEntries(derivativeOrder);
        Span<double> basis = entries <= 128 ? stackalloc double[(int)entries] : new double[entries];
        return Evaluate(parameter, side, derivativeOrder, basis);
    }

    /// <summary>Evaluates into a caller-owned buffer. If a sample fails, successful preceding entries remain written.</summary>
    /// <remarks>The derivative order ranges from zero to three. Automatic side retains the usual sided knot conventions.</remarks>
    public void EvaluateBatch(ReadOnlySpan<double> parameters, Span<CurveJet3d> destination,
        EvaluationSide side = EvaluationSide.Automatic, int derivativeOrder = 3)
    {
        CheckJetOrder(derivativeOrder);
        if (destination.Length < parameters.Length) { throw new ArgumentException("The jet buffer is too short.", nameof(destination)); }
        long entries = BasisEntries(derivativeOrder);
        Span<double> basis = entries <= 128 ? stackalloc double[(int)entries] : new double[entries];
        for (int i = 0; i < parameters.Length; i++)
        {
            destination[i] = Evaluate(parameters[i], side, derivativeOrder, basis);
        }
    }

    private long BasisEntries(int order) => (order + 1L) * (Definition.Degree + 1);

    private static void CheckJetOrder(int derivativeOrder)
    {
        if (derivativeOrder is < 0 or > 3) { throw new ArgumentOutOfRangeException(nameof(derivativeOrder)); }
    }

    private CurveJet3d Evaluate(double parameter, EvaluationSide side, int derivativeOrder, Span<double> basis)
    {
        Check.Argument(parameter, Minimum, Maximum, side);
        int available = side == EvaluationSide.Automatic && derivativeOrder > 0
            ? System.Math.Clamp(Definition.ContinuityAt(parameter), 0, derivativeOrder) : derivativeOrder;
        if (constant) { return new(controls[0], default, default, default, available); }
        int first = Definition.EvaluateBasisInto(parameter, derivativeOrder, side, basis);
        int count = Definition.Degree + 1;
        // Partition of unity removes the origin from every derivative. Omit the
        // dominant basis function, whose quotient derivative can lose precision.
        int pivot = 0;
        for (int j = 1; j < count; j++) { if (basis[j] > basis[pivot]) { pivot = j; } }
        Vector3d origin = controls[first + pivot];
        Span<Vector3d> values = stackalloc Vector3d[4];
        values.Clear();
        for (int order = 0; order <= derivativeOrder; order++)
        {
            ReadOnlySpan<double> row = basis.Slice(order * count, count);
            double x = 0, y = 0, z = 0;
            for (int j = 0; j < count; j++)
            {
                Vector3d p = controls[first + j];
                x += (p.X - origin.X) * row[j];
                y += (p.Y - origin.Y) * row[j];
                z += (p.Z - origin.Z) * row[j];
            }
            values[order] = new(x, y, z);
        }
        // Keep the established two-term interpolation rounding for linear geometry.
        Vector3d position = count == 2 && controls[first] != controls[first + 1]
            ? controls[first] * basis[0] + controls[first + 1] * basis[1]
            : origin + values[0];
        return new(position, values[1], values[2], values[3], available);
    }

    private Vector3d EvaluateDerivative(double parameter, int order, EvaluationSide side)
    {
        SplineBasisSample basis = Definition.EvaluateBasis(parameter, order, side);
        Vector3d value = default;
        for (int j = 0; j < basis.Count; j++) { value += controls[basis.FirstControlPoint + j] * basis[order, j]; }
        return value;
    }
}

/// <summary>A single-valued scalar profile using the same rational basis as spatial geometry.</summary>
public sealed class ScalarSpline : IScalarFunction
{
    private readonly double[] coefficients;
    private readonly bool constant;
    /// <summary>Knot, degree and weight data shared by all evaluations.</summary>
    public SplineDefinition Definition { get; }
    /// <summary>Scalar control values in basis order.</summary>
    public IReadOnlyList<double> Coefficients { get; }
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => Definition.Minimum;
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => Definition.Maximum;
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints => Definition.Breakpoints;

    /// <summary>Binds scalar coefficients in control order to the spline basis.</summary>
    public ScalarSpline(SplineDefinition definition, IEnumerable<double> coefficients)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(coefficients);
        this.coefficients = coefficients.ToArray();
        if (this.coefficients.Length != definition.ControlPointCount || this.coefficients.Any(c => !double.IsFinite(c)))
        { throw new ArgumentException("Supply one finite coefficient per control point.", nameof(coefficients)); }
        Definition = definition;
        Coefficients = Array.AsReadOnly(this.coefficients);
        constant = this.coefficients.AsSpan().IndexOfAnyExcept(this.coefficients[0]) < 0;
        if (definition.IsPeriodic && !constant)
        {
            double valueScale = System.Math.Max(1, this.coefficients.Max(c => System.Math.Abs(c - this.coefficients[0])));
            SplineBasisSample left = definition.EvaluateBasis(Minimum, definition.Degree - 1, EvaluationSide.Right);
            SplineBasisSample right = definition.EvaluateBasis(Maximum, definition.Degree - 1, EvaluationSide.Left);
            for (int order = 0; order < definition.Degree; order++)
            {
                double a = Sum(left, order);
                double b = Sum(right, order);
                bool matches = order == 0 ? System.Math.Abs(a - b) <= 1e-9 * valueScale : Check.Near(a, b, 1e-9);
                if (!matches) { throw new ArgumentException("Periodic coefficients do not close smoothly.", nameof(coefficients)); }
            }
        }
    }

    /// <summary>Constructs an endpoint-clamped spline with the supplied degree.</summary>
    public static ScalarSpline Clamped(IEnumerable<double> coefficients, int degree = 3, IEnumerable<double>? weights = null)
    {
        ArgumentNullException.ThrowIfNull(coefficients);
        double[] values = coefficients.ToArray();
        return new(SplineDefinition.Clamped(values.Length, degree, weights), values);
    }

    /// <summary>Constructs a repeating spline with periodic boundary treatment.</summary>
    public static ScalarSpline Periodic(IEnumerable<double> coefficients, int degree = 3, IEnumerable<double>? weights = null)
    {
        ArgumentNullException.ThrowIfNull(coefficients);
        double[] values = coefficients.ToArray();
        double[] supplied = weights?.ToArray() ?? Enumerable.Repeat(1.0, values.Length).ToArray();
        if (supplied.Length != values.Length) { throw new ArgumentException("Weight count must match coefficients.", nameof(weights)); }
        return new(SplineDefinition.UniformPeriodic(values.Length, degree, supplied.Concat(supplied.Take(degree))), values.Concat(values.Take(degree)));
    }

    /// <summary>Evaluates the value and available derivatives at the requested coordinate and side.</summary>
    public ScalarJet Evaluate(double parameter, EvaluationSide side = EvaluationSide.Automatic)
    {
        Check.Argument(parameter, Minimum, Maximum, side);
        int available = side == EvaluationSide.Automatic ? System.Math.Clamp(Definition.ContinuityAt(parameter), 0, 3) : 3;
        if (constant) { return new(coefficients[0], 0, 0, 0, available); }
        SplineBasisSample basis = Definition.EvaluateBasis(parameter, 3, side);
        return new(Sum(basis, 0), Sum(basis, 1), Sum(basis, 2), Sum(basis, 3), available);
    }

    private double Sum(SplineBasisSample basis, int order)
    {
        int pivot = 0;
        for (int j = 1; j < basis.Count; j++) { if (basis[0, j] > basis[0, pivot]) { pivot = j; } }
        double origin = coefficients[basis.FirstControlPoint + pivot];
        double value = 0;
        for (int j = 0; j < basis.Count; j++) { value += (coefficients[basis.FirstControlPoint + j] - origin) * basis[order, j]; }
        if (order == 0) { value += origin; }
        if (!double.IsFinite(value)) { throw new ArithmeticException("Spline value exceeds finite range."); }
        return value;
    }
}
