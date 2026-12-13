using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines;

/// <summary>Immutable degree, knots, and positive weights shared by scalar and spatial curves.</summary>
public sealed class SplineDefinition
{
    private readonly double[] knots;
    private readonly double[] scaledWeights;
    /// <summary>Polynomial degree of the underlying basis.</summary>
    public int Degree { get; }
    /// <summary>Number of coefficients required by the basis.</summary>
    public int ControlPointCount => scaledWeights.Length;
    /// <summary>Nondecreasing knot sequence including multiplicities.</summary>
    public IReadOnlyList<double> Knots { get; }
    /// <summary>Rational basis weights in control order.</summary>
    public IReadOnlyList<double> Weights { get; }
    /// <summary>Ordered coordinates where the active piece or derivative continuity may change.</summary>
    public IReadOnlyList<double> Breakpoints { get; }
    /// <summary>Lower endpoint of the independent variable.</summary>
    public double Minimum => knots[Degree];
    /// <summary>Upper endpoint of the independent variable.</summary>
    public double Maximum => knots[ControlPointCount];
    /// <summary>Whether the parameter domain repeats.</summary>
    public bool IsPeriodic { get; }
    internal bool SupportsReducedSpatialJet { get; }

    /// <summary>Validates degree, knots and rational weights for the basis.</summary>
    public SplineDefinition(int degree, IEnumerable<double> knots, IEnumerable<double>? weights = null, bool isPeriodic = false)
    {
        ArgumentNullException.ThrowIfNull(knots);
        this.knots = knots.ToArray();
        if (degree < 1 || degree > (this.knots.Length - 2) / 2) { throw new ArgumentOutOfRangeException(nameof(degree)); }
        Degree = degree;
        int count = this.knots.Length - degree - 1;
        for (int i = 0; i < this.knots.Length; i++)
        {
            Check.Finite(this.knots[i], nameof(knots));
            if (i > 0 && this.knots[i] < this.knots[i - 1]) { throw new ArgumentException("Knots must be nondecreasing.", nameof(knots)); }
            if (i > degree && this.knots[i] == this.knots[i - degree - 1])
            {
                throw new ArgumentException("Knot multiplicity exceeds degree plus one.", nameof(knots));
            }
        }
        Check.Interval(this.knots[degree], this.knots[count]);
        if (!double.IsFinite(this.knots[^1] - this.knots[0])) { throw new ArgumentException("Knot range is not finite.", nameof(knots)); }
        double[] supplied = weights?.ToArray() ?? Enumerable.Repeat(1.0, count).ToArray();
        if (supplied.Length != count || supplied.Any(w => !double.IsFinite(w) || w <= 0))
        {
            throw new ArgumentException("Supply one positive finite weight per control point.", nameof(weights));
        }
        double maximumWeight = supplied.Max();
        scaledWeights = supplied.Select(w => w / maximumWeight).ToArray();
        if (scaledWeights.Any(w => w == 0)) { throw new ArgumentException("Weight ratios underflow double precision.", nameof(weights)); }
        Knots = Array.AsReadOnly(this.knots);
        Weights = Array.AsReadOnly(supplied);
        Breakpoints = Array.AsReadOnly(this.knots.Where(x => x > Minimum && x < Maximum).Distinct().ToArray());
        IsPeriodic = isPeriodic;
        SupportsReducedSpatialJet = SupportsReducedJet();
    }

    /// <summary>Constructs an endpoint-clamped spline with the supplied degree.</summary>
    public static SplineDefinition Clamped(int controlPointCount, int degree = 3, IEnumerable<double>? weights = null)
    {
        if (degree < 1 || controlPointCount <= degree) { throw new ArgumentOutOfRangeException(nameof(controlPointCount)); }
        double[] values = new double[controlPointCount + degree + 1];
        for (int i = 0; i < values.Length; i++)
        {
            values[i] = i <= degree ? 0 : i >= controlPointCount ? 1 : (double)(i - degree) / (controlPointCount - degree);
        }
        return new(degree, values, weights);
    }

    /// <summary>Use with controls and weights extended by their first degree entries.</summary>
    public static SplineDefinition UniformPeriodic(int uniqueControlPointCount, int degree, IEnumerable<double>? extendedWeights = null)
    {
        if (degree < 1 || uniqueControlPointCount <= degree) { throw new ArgumentOutOfRangeException(nameof(uniqueControlPointCount)); }
        double[] values = Enumerable.Range(0, uniqueControlPointCount + 2 * degree + 1)
            .Select(i => (double)(i - degree) / uniqueControlPointCount).ToArray();
        return new(degree, values, extendedWeights, true);
    }

    /// <summary>Guaranteed continuity; -1 denotes a possible value discontinuity.</summary>
    public int ContinuityAt(double parameter)
    {
        Check.Argument(parameter, Minimum, Maximum, EvaluationSide.Automatic);
        if (parameter == Minimum || parameter == Maximum) { return IsPeriodic ? Degree - 1 : int.MaxValue; }
        int match = Array.BinarySearch(knots, parameter);
        if (match < 0) { return int.MaxValue; }
        int first = match;
        int after = match + 1;
        while (first > 0 && knots[first - 1] == parameter) { first--; }
        while (after < knots.Length && knots[after] == parameter) { after++; }
        return Degree - (after - first);
    }

    /// <summary>Local rational basis derivatives. Polynomial basis derivatives above degree are zero;
    /// rational basis derivatives can remain nonzero.</summary>
    public SplineBasisSample EvaluateBasis(double parameter, int derivativeOrder = 3, EvaluationSide side = EvaluationSide.Automatic)
    {
        Check.Argument(parameter, Minimum, Maximum, side);
        if (derivativeOrder < 0 || derivativeOrder > Degree + 3) { throw new ArgumentOutOfRangeException(nameof(derivativeOrder)); }
        long entries = (derivativeOrder + 1L) * (Degree + 1);
        double[] values = new double[entries];
        int first = EvaluateBasisInto(parameter, derivativeOrder, side, values);
        return new(first, Degree + 1, derivativeOrder, values);
    }

    internal int FirstActive(double parameter, EvaluationSide side) =>
        SplineBasis.FindSpan(knots, Degree, ControlPointCount, parameter, side == EvaluationSide.Left) - Degree;

    // Internal fixed-order callers supply a buffer of (order + 1) * (Degree + 1) entries.
    internal int EvaluateBasisInto(double parameter, int derivativeOrder, EvaluationSide side, Span<double> values) =>
        SplineBasis.Evaluate(knots, scaledWeights, Degree, parameter,
            side == EvaluationSide.Left, derivativeOrder, values);

    private bool SupportsReducedJet()
    {
        // Keep the full jet for extreme definitions where an unused higher row can fail.
        // With these limits each polynomial derivative step is bounded by 32 / 1e-20
        // and the rational denominator stays above roundoff, near or above 1e-3.
        if (Degree > 16 || scaledWeights.Any(weight => weight < 1e-3)) { return false; }
        for (int i = 1; i < knots.Length; i++)
        {
            double gap = knots[i] - knots[i - 1];
            if (gap > 0 && gap < 1e-20) { return false; }
        }
        return true;
    }

    /// <summary>Reduces a parameter to the repeating domain.</summary>
    public double WrapParameter(double parameter)
    {
        Check.Finite(parameter, nameof(parameter));
        if (!IsPeriodic) { throw new InvalidOperationException("Wrapping requires an explicitly periodic definition."); }
        double shifted = parameter - Minimum;
        if (!double.IsFinite(shifted)) { throw new ArgumentOutOfRangeException(nameof(parameter)); }
        double remainder = shifted % (Maximum - Minimum);
        return Minimum + (remainder < 0 ? remainder + Maximum - Minimum : remainder);
    }
}

/// <summary>Read-only local basis values and derivatives; coefficient indices begin at FirstControlPoint.</summary>
public sealed class SplineBasisSample
{
    private readonly double[] values;
    /// <summary>Index of the first locally active control.</summary>
    public int FirstControlPoint { get; }
    /// <summary>Number of active local basis entries.</summary>
    public int Count { get; }
    /// <summary>Highest computed basis derivative order.</summary>
    public int DerivativeOrder { get; }

    internal SplineBasisSample(int first, int count, int derivativeOrder, double[] values)
    {
        FirstControlPoint = first;
        Count = count;
        DerivativeOrder = derivativeOrder;
        this.values = values;
    }

    /// <summary>Basis coefficient for the requested derivative order and local index.</summary>
    public double this[int order, int localControlPoint]
    {
        get
        {
            if ((uint)order > (uint)DerivativeOrder || (uint)localControlPoint >= (uint)Count)
            { throw new IndexOutOfRangeException(); }
            return values[order * Count + localControlPoint];
        }
    }
}
