using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines.Surfaces;

/// <summary>One immutable knot axis of a tensor-product spline surface.</summary>
public sealed class SplineSurfaceAxis
{
    private readonly double[] knots;
    internal SplineDefinition Definition { get; }

    /// <summary>Creates an axis. Periodic axes require a cyclic extension of simple seam knots.</summary>
    public SplineSurfaceAxis(int degree, IEnumerable<double> knots, bool isPeriodic = false)
        : this(new(degree, knots, isPeriodic: isPeriodic)) { }

    private SplineSurfaceAxis(SplineDefinition definition)
    {
        Definition = definition;
        knots = definition.Knots.ToArray();
        if (IsPeriodic) { ValidatePeriodic(); }
    }

    /// <summary>Gets the degree along this axis.</summary>
    public int Degree => Definition.Degree;

    /// <summary>Gets the immutable knot vector, including any exterior knots.</summary>
    public IReadOnlyList<double> Knots => Definition.Knots;

    /// <summary>Gets the minimum active parameter.</summary>
    public double Minimum => Definition.Minimum;

    /// <summary>Gets the maximum active parameter.</summary>
    public double Maximum => Definition.Maximum;

    /// <summary>Gets the number of controls along this axis, including periodic copies.</summary>
    public int ControlPointCount => Definition.ControlPointCount;

    /// <summary>Indicates whether the axis uses a cyclic knot extension.</summary>
    public bool IsPeriodic => Definition.IsPeriodic;

    /// <summary>Creates a uniformly spaced clamped axis with domain [0, 1].</summary>
    public static SplineSurfaceAxis Clamped(int controlPointCount, int degree) =>
        new(SplineDefinition.Clamped(controlPointCount, degree));

    /// <summary>Creates a uniform periodic axis. Repeat the first degree controls and weights at the end of each line.</summary>
    public static SplineSurfaceAxis UniformPeriodic(int uniqueControlPointCount, int degree) =>
        new(SplineDefinition.UniformPeriodic(uniqueControlPointCount, degree));

    /// <summary>Maps a finite parameter into the half-open active domain of a periodic axis.</summary>
    public double WrapParameter(double parameter)
    {
        if (!IsPeriodic) { throw new InvalidOperationException("Wrapping requires a periodic axis."); }
        if (parameter >= Minimum && parameter < Maximum) { return parameter; }
        double shift = parameter - Minimum;
        if (!double.IsFinite(shift)) { throw new ArgumentOutOfRangeException(nameof(parameter)); }
        double period = Maximum - Minimum;
        double offset = shift % period;
        double wrapped = offset < 0 ? Maximum + offset : Minimum + offset;
        return wrapped == Maximum ? Minimum : wrapped;
    }

    internal int EvaluateBasis(double parameter, EvaluationSide side, int order, Span<double> values)
    {
        Check.Argument(parameter, Minimum, Maximum, side);
        return SplineBasis.Evaluate(knots, [], Degree, parameter, side == EvaluationSide.Left, order, values);
    }

    internal int AvailableOrder(double parameter, EvaluationSide side) => side == EvaluationSide.Automatic
        ? System.Math.Clamp(Definition.ContinuityAt(parameter), 0, 2) : 2;

    private void ValidatePeriodic()
    {
        int unique = ControlPointCount - Degree;
        if (unique <= Degree || SplineEditing.Multiplicity(knots, Minimum) != 1
            || SplineEditing.Multiplicity(knots, Maximum) != 1)
        { throw new ArgumentException("A periodic axis requires more unique controls than its degree and simple seam knots."); }
        double period = Maximum - Minimum;
        const double Rounding = 16 * 2.2204460492503131e-16;
        for (int i = 0; i < knots.Length - unique; i++)
        {
            bool repeatsDiffer = i > 0 && (knots[i] == knots[i - 1]) != (knots[i + unique] == knots[i + unique - 1]);
            if (repeatsDiffer || System.Math.Abs((knots[i + unique] - knots[i]) / period - 1) > Rounding)
            { throw new ArgumentException("Exterior knots do not form a cyclic extension of the active domain."); }
        }
    }
}
