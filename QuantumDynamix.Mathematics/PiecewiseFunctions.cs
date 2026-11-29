namespace QuantumDynamix.Mathematics;

internal enum KernelBoundary { Reject, Hold, Zero, Repeat }
internal readonly record struct KernelContinuity(double Coordinate, int ContinuousDerivativeOrder);

/// <summary>Maps a normalized function into a physical interval and scales its value and derivatives.</summary>
internal sealed class KernelSegment : IKernelFunction
{
    private readonly Dictionary<double, double>? breakpointSources;
    private readonly double? exactEnd;

    public double Minimum { get; }
    public double Maximum { get; }
    public double Offset { get; }
    public double Scale { get; }
    public IKernelFunction Function { get; }
    public IReadOnlyList<double> Breakpoints { get; }

    public KernelSegment(double minimum, double maximum, IKernelFunction function, double scale = 1, double offset = 0, double? exactEnd = null)
    {
        ScalarCheck.Interval(minimum, maximum);
        ArgumentNullException.ThrowIfNull(function);
        if (function.Minimum != 0 || function.Maximum != 1) { throw new ArgumentException("Segment functions require domain [0,1].", nameof(function)); }
        ScalarCheck.Finite(scale, nameof(scale));
        ScalarCheck.Finite(offset, nameof(offset));
        Minimum = minimum;
        Maximum = maximum;
        Function = function;
        Offset = offset;
        Scale = scale;
        this.exactEnd = exactEnd;
        var points = function.Breakpoints.Select(x => (Mapped: minimum + (maximum - minimum) * x, Source: x)).ToArray();
        Breakpoints = Array.AsReadOnly(points.Select(point => point.Mapped).ToArray());
        breakpointSources = points.Length == 0 ? null : BreakpointMapping.UniqueSources(points);
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        if (Scale == 0) { return new(Offset); }
        double x = argument == Maximum ? 1 : (argument - Minimum) / (Maximum - Minimum);
        if (breakpointSources is not null && argument > Minimum && argument < Maximum
            && breakpointSources.TryGetValue(argument, out double source))
        {
            x = source;
        }
        KernelJet transformed = Function.Evaluate(x, side).Transform(Offset, Scale, 1 / (Maximum - Minimum));
        return argument == Maximum && exactEnd.HasValue ? transformed.WithValue(exactEnd.Value) : transformed;
    }
}

/// <summary>Immutable, contiguous piecewise scalar mathematics; no integration, clocks, or physical state.</summary>
internal sealed class KernelTimeline : IKernelFunction
{
    private readonly IKernelFunction[] segments;
    private readonly bool compareInternalBreakpoints;
    private readonly double[] breakpoints;
    public KernelBoundary Boundary { get; }
    public bool AllowsDiscontinuities { get; }
    public double ContinuityTolerance { get; }
    public double Minimum => segments[0].Minimum;
    public double Maximum => segments[^1].Maximum;
    public IReadOnlyList<IKernelFunction> Segments { get; }
    public IReadOnlyList<double> Breakpoints { get; }

    public KernelTimeline(IEnumerable<IKernelFunction> segments, KernelBoundary boundary = KernelBoundary.Reject,
        bool allowDiscontinuities = false, double continuityTolerance = 1e-10, bool compareInternalBreakpoints = false)
    {
        ArgumentNullException.ThrowIfNull(segments);
        if (!Enum.IsDefined(boundary)) { throw new ArgumentOutOfRangeException(nameof(boundary)); }
        if (!double.IsFinite(continuityTolerance) || continuityTolerance < 0) { throw new ArgumentOutOfRangeException(nameof(continuityTolerance)); }
        this.segments = segments.ToArray();
        if (this.segments.Length == 0 || this.segments.Any(s => s is null)) { throw new ArgumentException("Supply at least one non-null segment.", nameof(segments)); }
        for (int i = 0; i < this.segments.Length; i++)
        {
            ScalarCheck.Interval(this.segments[i].Minimum, this.segments[i].Maximum);
            if (i > 0 && this.segments[i - 1].Maximum != this.segments[i].Minimum)
            { throw new ArgumentException("Segments must be ordered and exactly contiguous; overlaps and gaps are not implicit.", nameof(segments)); }
        }
        ScalarCheck.Interval(Minimum, Maximum);
        this.compareInternalBreakpoints = compareInternalBreakpoints;
        Boundary = boundary;
        AllowsDiscontinuities = allowDiscontinuities;
        ContinuityTolerance = continuityTolerance;
        Segments = Array.AsReadOnly(this.segments);
        breakpoints = this.segments.SelectMany(s => s.Breakpoints.Append(s.Minimum))
            .Where(x => x > Minimum && x < Maximum).Distinct().Order().ToArray();
        Breakpoints = Array.AsReadOnly(breakpoints);
        if (!allowDiscontinuities && ValidateContinuity(0).Count != 0)
        { throw new ArgumentException("A value discontinuity requires explicit permission.", nameof(allowDiscontinuities)); }
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Finite(argument, nameof(argument));
        if (!Enum.IsDefined(side)) { throw new ArgumentOutOfRangeException(nameof(side)); }
        if (Boundary == KernelBoundary.Repeat)
        {
            double shifted = argument - Minimum;
            if (!double.IsFinite(shifted)) { throw new ArgumentOutOfRangeException(nameof(argument)); }
            double length = Maximum - Minimum;
            double remainder = shifted % length;
            argument = Minimum + (remainder < 0 ? remainder + length : remainder);
        }
        if (argument < Minimum || argument > Maximum)
        {
            return Boundary switch
            {
                KernelBoundary.Hold => new(argument < Minimum ? segments[0].Evaluate(Minimum, KernelSide.Right).Value : segments[^1].Evaluate(Maximum, KernelSide.Left).Value),
                KernelBoundary.Zero => new(0),
                _ => throw new ArgumentOutOfRangeException(nameof(argument))
            };
        }
        if (argument == Minimum || argument == Maximum)
        {
            bool atStart = argument == Minimum;
            KernelJet inside = atStart ? segments[0].Evaluate(Minimum, KernelSide.Right) : segments[^1].Evaluate(Maximum, KernelSide.Left);
            if (Boundary == KernelBoundary.Reject) { return inside; }
            KernelJet outside = Boundary switch
            {
                KernelBoundary.Hold => new(inside.Value),
                KernelBoundary.Zero => new(0),
                _ => segments[^1].Evaluate(Maximum, KernelSide.Left)
            };
            KernelJet left = atStart ? outside : inside;
            KernelJet right = atStart ? inside : outside;
            return Choose(left, right, side);
        }
        int index = 0;
        for (; index < segments.Length; index++)
        {
            if (argument < segments[index].Maximum) { break; }
        }
        if (index > 0 && argument == segments[index].Minimum)
        {
            return Choose(segments[index - 1].Evaluate(argument, KernelSide.Left), segments[index].Evaluate(argument, KernelSide.Right), side);
        }
        IKernelFunction segment = segments[index];
        if (compareInternalBreakpoints && side == KernelSide.Automatic && Array.BinarySearch(breakpoints, argument) >= 0)
        {
            return Choose(segment.Evaluate(argument, KernelSide.Left), segment.Evaluate(argument, KernelSide.Right), side);
        }
        return segment.Evaluate(argument, side);
    }

    /// <summary>Returns only joins that fail the requested order. -1 means the values jump.</summary>
    public IReadOnlyList<KernelContinuity> ValidateContinuity(int requiredOrder)
    {
        if (requiredOrder is < 0 or > 3) { throw new ArgumentOutOfRangeException(nameof(requiredOrder)); }
        var failures = new List<KernelContinuity>();
        foreach (double point in Breakpoints)
        {
            int order = ScalarCheck.Continuity(Evaluate(point, KernelSide.Left), Evaluate(point, KernelSide.Right), ContinuityTolerance);
            if (order < requiredOrder) { failures.Add(new(point, order)); }
        }
        if (Boundary != KernelBoundary.Reject)
        {
            foreach (double point in new[] { Minimum, Maximum })
            {
                int order = ScalarCheck.Continuity(Evaluate(point, KernelSide.Left), Evaluate(point, KernelSide.Right), ContinuityTolerance);
                if (order < requiredOrder) { failures.Add(new(point, order)); }
            }
        }
        return failures.AsReadOnly();
    }

    private KernelJet Choose(KernelJet left, KernelJet right, KernelSide side) => side switch
    {
        KernelSide.Left => left,
        KernelSide.Right => right,
        _ => right.LimitOrder(System.Math.Max(0, ScalarCheck.Continuity(left, right, ContinuityTolerance)))
    };
}
