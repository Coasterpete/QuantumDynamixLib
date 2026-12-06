namespace QuantumDynamix.Mathematics;

/// <summary>A finite outward enclosure of function values.</summary>
/// <param name="Lower">Lower bound in output units.</param>
/// <param name="Upper">Upper bound in output units.</param>
public readonly record struct MathRange(double Lower, double Upper);

/// <summary>Observed agreement of analytic sided limits at an interior breakpoint.</summary>
/// <param name="Coordinate">Breakpoint in argument units.</param>
/// <param name="ContinuousOrder">Highest compared order that agrees. Minus one denotes a value jump.</param>
/// <param name="LeftAvailableOrder">Analytic information available from the left.</param>
/// <param name="RightAvailableOrder">Analytic information available from the right.</param>
public readonly record struct MathContinuity(double Coordinate, int ContinuousOrder, int LeftAvailableOrder, int RightAvailableOrder);

/// <summary>Result of comparing a function's values with prescribed output limits.</summary>
public enum MathRangeStatus
{
    /// <summary>Conservative enclosures establish containment.</summary>
    WithinLimits,
    /// <summary>An evaluated value or sided limit violates the limits.</summary>
    Overshoots,
    /// <summary>The available enclosure and observations are inconclusive.</summary>
    Unresolved
}

/// <summary>Containment result, with an enclosure and violation witness when available.</summary>
/// <param name="Status">Containment, violation, or an inconclusive calculation.</param>
/// <param name="Enclosure">Conservative enclosure of the complete domain, if supported.</param>
/// <param name="WitnessCoordinate">Coordinate at which a violation is observed, if any.</param>
/// <param name="WitnessValue">Value or sided limit observed at that coordinate.</param>
/// <param name="WitnessSide">Side used to evaluate the witness.</param>
public readonly record struct MathRangeDiagnostic(MathRangeStatus Status, MathRange? Enclosure,
    double? WitnessCoordinate = null, double? WitnessValue = null, MathEvaluationSide? WitnessSide = null);

internal static class FunctionAnalysis
{
    internal static IReadOnlyList<MathContinuity> Continuity(IKernelFunction function, IReadOnlyList<double>? tolerances)
    {
        double[] limits = tolerances?.ToArray() ?? [0, 0, 0, 0];
        if (limits.Length is < 1 or > 4 || limits.Any(limit => !double.IsFinite(limit) || limit < 0))
        { throw new ArgumentException("Supply one to four finite nonnegative absolute tolerances.", nameof(tolerances)); }
        return Array.AsReadOnly(function.Breakpoints.Select(point =>
        {
            KernelJet left = function.Evaluate(point, KernelSide.Left), right = function.Evaluate(point, KernelSide.Right);
            double value = function.Evaluate(point).Value;
            int order = Math.Abs(value - left.Value) > limits[0] || Math.Abs(value - right.Value) > limits[0]
                ? -1 : ScalarCheck.Continuity(left, right, limits);
            return new MathContinuity(point, order, left.DerivativeOrder, right.DerivativeOrder);
        }).ToArray());
    }

    internal static MathRange? Enclose(IKernelFunction function, double minimum, double maximum)
    {
        ScalarCheck.Argument(minimum, function.Minimum, function.Maximum, KernelSide.Automatic);
        ScalarCheck.Argument(maximum, minimum, function.Maximum, KernelSide.Automatic);
        return FunctionRanges.TryGet(function, new(minimum, maximum)) is Interval range ? new(range.Low, range.High) : null;
    }

    internal static MathRangeDiagnostic Diagnose(IKernelFunction function, double lower, double upper)
    {
        ScalarCheck.Finite(lower, nameof(lower));
        ScalarCheck.Finite(upper, nameof(upper));
        if (lower > upper) { throw new ArgumentOutOfRangeException(nameof(upper)); }
        MathRange? whole = Enclose(function, function.Minimum, function.Maximum);
        if (whole is MathRange known && Contained(known)) { return new(MathRangeStatus.WithinLimits, whole); }
        double[] points = MonotonePartitions.TryGet(function) ?? function.Breakpoints
            .Prepend(function.Minimum).Append(function.Maximum).Distinct().Order().ToArray();
        foreach (double point in points)
        {
            if (Witness(point, KernelSide.Automatic) is MathRangeDiagnostic value) { return value; }
            if (point > function.Minimum && Witness(point, KernelSide.Left) is MathRangeDiagnostic left) { return left; }
            if (point < function.Maximum && Witness(point, KernelSide.Right) is MathRangeDiagnostic right) { return right; }
        }
        bool resolved = whole.HasValue;
        int remaining = 1024;
        var intervals = new Queue<Interval>();
        for (int i = 1; i < points.Length; i++) { intervals.Enqueue(new(points[i - 1], points[i])); }
        while (intervals.Count > 0 && remaining-- > 0)
        {
            Interval interval = intervals.Dequeue();
            MathRange? bound = Enclose(function, interval.Low, interval.High);
            if (bound is MathRange enclosure && Contained(enclosure)) { continue; }
            double midpoint = interval.Low + (interval.High - interval.Low) / 2;
            if (midpoint > interval.Low && midpoint < interval.High)
            {
                if (Witness(midpoint, KernelSide.Automatic) is MathRangeDiagnostic violation) { return violation; }
                if (bound.HasValue)
                {
                    intervals.Enqueue(new(interval.Low, midpoint));
                    intervals.Enqueue(new(midpoint, interval.High));
                    continue;
                }
            }
            resolved = false;
        }
        return new(resolved && intervals.Count == 0 ? MathRangeStatus.WithinLimits : MathRangeStatus.Unresolved, whole);

        bool Contained(MathRange value) => value.Lower >= lower && value.Upper <= upper;
        MathRangeDiagnostic? Witness(double coordinate, KernelSide side)
        {
            double value;
            try { value = function.Evaluate(coordinate, side).Value; }
            catch (Exception ex) when (ex is ArithmeticException or ArgumentOutOfRangeException or InvalidOperationException)
            { return null; }
            return value < lower || value > upper
                ? new(MathRangeStatus.Overshoots, whole, coordinate, value, (MathEvaluationSide)side) : null;
        }
    }
}
