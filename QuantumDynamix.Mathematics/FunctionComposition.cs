namespace QuantumDynamix.Mathematics;

internal sealed class KernelComposition : IKernelFunction
{
    private readonly Dictionary<double, CompositionContact[]> contactsByCoordinate;
    private readonly double? constantValue;
    internal IKernelFunction Outer { get; }
    internal IKernelFunction Inner { get; }
    internal IReadOnlyList<CompositionContact> Contacts { get; }
    public double Minimum => Inner.Minimum;
    public double Maximum => Inner.Maximum;
    public IReadOnlyList<double> Breakpoints { get; }

    internal KernelComposition(IKernelFunction outer, IKernelFunction inner, IEnumerable<CompositionContact>? contacts)
    {
        ArgumentNullException.ThrowIfNull(outer);
        ArgumentNullException.ThrowIfNull(inner);
        Outer = outer;
        Inner = inner;
        Interval? inputRange = FunctionRanges.TryGet(inner, new(inner.Minimum, inner.Maximum));
        if (inputRange is Interval input && input.Low >= outer.Minimum && input.High <= outer.Maximum)
        {
            if (input.Low == input.High) { constantValue = outer.Evaluate(input.Low).Value; }
            else if (outer is KernelConstant constant) { constantValue = constant.Value; }
        }
        if (constantValue.HasValue && contacts is null)
        {
            Contacts = Array.Empty<CompositionContact>();
            Breakpoints = Array.Empty<double>();
            contactsByCoordinate = [];
            return;
        }
        var levels = outer.Breakpoints.ToHashSet();
        CompositionContact[] entries = contacts?.ToArray() ?? Discover(levels, inputRange);
        foreach (CompositionContact entry in entries)
        {
            ScalarCheck.Argument(entry.Coordinate, Minimum, Maximum, KernelSide.Automatic);
            if (!levels.Contains(entry.OuterBreakpoint) || !Enum.IsDefined(entry.Left) || !Enum.IsDefined(entry.Right)
                || entry.Left == FunctionApproach.Unspecified && entry.Right == FunctionApproach.Unspecified)
            { throw new ArgumentException("Supply a valid outer breakpoint and at least one approach.", nameof(contacts)); }
            CheckLimit(entry, KernelSide.Left, entry.Left);
            CheckLimit(entry, KernelSide.Right, entry.Right);
        }
        Contacts = Array.AsReadOnly(entries);
        contactsByCoordinate = entries.GroupBy(entry => entry.Coordinate).ToDictionary(group => group.Key, group =>
        {
            var values = group.ToArray();
            if (values.Count(entry => entry.Left != FunctionApproach.Unspecified) > 1
                || values.Count(entry => entry.Right != FunctionApproach.Unspecified) > 1)
            { throw new ArgumentException("The domain cannot resolve multiple contacts on the same side.", nameof(contacts)); }
            return values;
        });
        Breakpoints = Array.AsReadOnly(inner.Breakpoints.Concat(contactsByCoordinate.Keys)
            .Where(point => point > inner.Minimum && point < inner.Maximum).Distinct().Order().ToArray());
    }

    public KernelJet Evaluate(double argument, KernelSide side = KernelSide.Automatic)
    {
        ScalarCheck.Argument(argument, Minimum, Maximum, side);
        if (constantValue is double valueAtAllArguments) { return new(valueAtAllArguments); }
        contactsByCoordinate.TryGetValue(argument, out CompositionContact[]? contacts);
        if (argument == Minimum) { return AtBoundary(KernelSide.Right); }
        if (argument == Maximum) { return AtBoundary(KernelSide.Left); }
        if (side != KernelSide.Automatic) { return EvaluateSide(argument, side, contacts); }
        if (contacts is null && !Inner.Breakpoints.Contains(argument))
        {
            KernelJet inside = Inner.Evaluate(argument);
            return ComposeJet(inside, argument, KernelSide.Automatic);
        }
        KernelJet left = EvaluateSide(argument, KernelSide.Left, contacts);
        KernelJet right = EvaluateSide(argument, KernelSide.Right, contacts);
        double value = PointValue(argument, contacts);
        return value == left.Value && value == right.Value
            ? right.LimitOrder(Math.Max(0, ScalarCheck.Continuity(left, right, 0))) : new(value, derivativeOrder: 0);

        KernelJet AtBoundary(KernelSide inward)
        {
            KernelJet limit = EvaluateSide(argument, inward, contacts);
            if (side != KernelSide.Automatic) { return limit; }
            double value = PointValue(argument, contacts);
            return value == limit.Value ? limit : new(value, derivativeOrder: 0);
        }
    }

    private double PointValue(double argument, CompositionContact[]? contacts)
    {
        double inner = Inner.Evaluate(argument).Value;
        if (contacts is { Length: 1 } && !Inner.Breakpoints.Contains(argument))
        { inner = contacts[0].OuterBreakpoint; }
        return Outer.Evaluate(inner).Value;
    }

    private KernelJet EvaluateSide(double argument, KernelSide side, CompositionContact[]? contacts)
    {
        KernelJet inner = Inner.Evaluate(argument, side);
        if (contacts is not null)
        {
            foreach (CompositionContact contact in contacts)
            {
                FunctionApproach approach = side == KernelSide.Left ? contact.Left : contact.Right;
                switch (approach)
                {
                    case FunctionApproach.Below: return Chain(Outer.Evaluate(contact.OuterBreakpoint, KernelSide.Left), inner);
                    case FunctionApproach.Above: return Chain(Outer.Evaluate(contact.OuterBreakpoint, KernelSide.Right), inner);
                    case FunctionApproach.On: return new(Outer.Evaluate(contact.OuterBreakpoint).Value);
                }
            }
        }
        return ComposeJet(inner, argument, side);
    }

    private KernelJet ComposeJet(KernelJet inner, double argument, KernelSide side)
    {
        if (!Outer.Breakpoints.Contains(inner.Value)) { return Chain(Outer.Evaluate(inner.Value), inner); }
        // FP64 evaluation can round the inner value to the level for several neighbouring arguments.
        // A known interval approach selects the limit independently of that rounded value.
        CompositionContact? preceding = null, following = null;
        foreach (CompositionContact contact in Contacts)
        {
            if (contact.OuterBreakpoint != inner.Value) { continue; }
            if (contact.Right != FunctionApproach.Unspecified && contact.Coordinate < argument
                && (preceding is null || contact.Coordinate > preceding.Value.Coordinate))
            { preceding = contact; }
            if (contact.Left != FunctionApproach.Unspecified && contact.Coordinate > argument
                && (following is null || contact.Coordinate < following.Value.Coordinate))
            { following = contact; }
        }
        bool atInnerJoin = Inner.Breakpoints.Contains(argument);
        FunctionApproach from = preceding is CompositionContact p && (!atInnerJoin || side != KernelSide.Right)
            && !HasInnerBreakpointBetween(p.Coordinate, argument)
            ? p.Right : FunctionApproach.Unspecified;
        FunctionApproach to = following is CompositionContact n && (!atInnerJoin || side != KernelSide.Left)
            && !HasInnerBreakpointBetween(argument, n.Coordinate)
            ? n.Left : FunctionApproach.Unspecified;
        if (from != FunctionApproach.Unspecified && to != FunctionApproach.Unspecified && from != to)
        { throw new InvalidOperationException("The composition has conflicting approaches to an outer breakpoint."); }
        return (from != FunctionApproach.Unspecified ? from : to) switch
        {
            FunctionApproach.Below => Chain(Outer.Evaluate(inner.Value, KernelSide.Left), inner),
            FunctionApproach.Above => Chain(Outer.Evaluate(inner.Value, KernelSide.Right), inner),
            FunctionApproach.On => new(Outer.Evaluate(inner.Value).Value),
            _ => throw new InvalidOperationException("The composition requires an approach certificate at this outer breakpoint.")
        };
    }

    private bool HasInnerBreakpointBetween(double start, double end)
    {
        IReadOnlyList<double> points = Inner.Breakpoints;
        for (int i = 0; i < points.Count; i++)
        {
            if (points[i] > start && points[i] < end) { return true; }
        }
        return false;
    }

    private void CheckLimit(CompositionContact entry, KernelSide side, FunctionApproach approach)
    {
        if (approach == FunctionApproach.Unspecified) { return; }
        double coordinate = entry.Coordinate;
        double limit = Inner.Evaluate(coordinate, side).Value;
        if (limit == entry.OuterBreakpoint) { return; }
        if (approach == FunctionApproach.On || Inner.Breakpoints.Contains(coordinate))
        { throw new ArgumentException("The certified outer breakpoint does not match the inner limit."); }
        double first = Inner.Evaluate(Math.Max(Minimum, Math.BitDecrement(coordinate)), KernelSide.Right).Value;
        double last = Inner.Evaluate(Math.Min(Maximum, Math.BitIncrement(coordinate)), KernelSide.Left).Value;
        if (entry.OuterBreakpoint < Math.Min(first, last) || entry.OuterBreakpoint > Math.Max(first, last))
        { throw new ArgumentException("The specified coordinate does not resolve the outer breakpoint in FP64."); }
    }

    private CompositionContact[] Discover(HashSet<double> levels, Interval? inputRange)
    {
        if (levels.Count == 0) { return []; }
        if (inputRange is Interval range)
        { levels.RemoveWhere(level => level < range.Low || level > range.High); }
        if (levels.Count == 0) { return []; }
        double[] points = MonotonePartitions.TryGet(Inner)
            ?? throw new ArgumentException("Supply complete breakpoint approaches for this inner function.");
        var found = new Dictionary<(double X, double Level), CompositionContact>();
        for (int i = 0; i < points.Length - 1; i++)
        {
            double a = points[i], b = points[i + 1];
            double first = Inner.Evaluate(a, KernelSide.Right).Value;
            double last = Inner.Evaluate(b, KernelSide.Left).Value;
            foreach (double level in levels)
            {
                FunctionApproach from = Relative(first, level), to = Relative(last, level);
                if (from == FunctionApproach.On) { Add(a, level, FunctionApproach.Unspecified, to); }
                if (to == FunctionApproach.On) { Add(b, level, from, FunctionApproach.Unspecified); }
                if (from == to || from == FunctionApproach.On || to == FunctionApproach.On) { continue; }
                double x = FindCrossing(a, b, level, from);
                if (!(x > a && x < b) || found.ContainsKey((x, level)))
                { throw new ArgumentException("The argument cannot represent a crossing separately from its neighbouring join."); }
                Add(x, level, from, to);
            }
        }
        return found.Values.OrderBy(entry => entry.Coordinate).ToArray();

        void Add(double x, double level, FunctionApproach left, FunctionApproach right)
        {
            var key = (x, level);
            if (found.TryGetValue(key, out CompositionContact previous))
            {
                if (left == FunctionApproach.Unspecified) { left = previous.Left; }
                if (right == FunctionApproach.Unspecified) { right = previous.Right; }
            }
            found[key] = new(x, level, left, right);
        }
    }

    private double FindCrossing(double left, double right, double level, FunctionApproach firstSide)
    {
        double a = left, b = right;
        while (Math.BitIncrement(a) < b)
        {
            double middle = a + (b - a) / 2;
            if (!(middle > a && middle < b)) { break; }
            FunctionApproach at = Relative(Inner.Evaluate(middle).Value, level);
            if (at == FunctionApproach.On) { return middle; }
            if (at == firstSide) { a = middle; }
            else { b = middle; }
        }
        if (a == left) { return b; }
        if (b == right) { return a; }
        return Math.Abs(Inner.Evaluate(a).Value - level) <= Math.Abs(Inner.Evaluate(b).Value - level) ? a : b;
    }

    private static FunctionApproach Relative(double value, double level) => value < level ? FunctionApproach.Below
        : value > level ? FunctionApproach.Above : FunctionApproach.On;

    private static KernelJet Chain(KernelJet outer, KernelJet inner)
    {
        int order = Math.Min(outer.DerivativeOrder, inner.DerivativeOrder);
        double g1 = inner.RawFirst, g2 = inner.RawSecond, g3 = inner.RawThird;
        double f1 = outer.RawFirst, f2 = outer.RawSecond, f3 = outer.RawThird;
        return KernelJet.Available(outer.Value, f1 * g1, f2 * g1 * g1 + f1 * g2,
            f3 * g1 * g1 * g1 + 3 * f2 * g1 * g2 + f1 * g3, order);
    }
}

internal static class MonotonePartitions
{
    internal static double[]? TryGet(IKernelFunction function)
    {
        IEnumerable<double>? candidates = function switch
        {
            KernelConstant or KernelStep => function.Breakpoints,
            KernelEasing easing => Easing(easing),
            KernelEnvelope envelope => envelope.Breakpoints,
            KernelPolynomial polynomial => Polynomial(polynomial),
            KernelAffineFunction affine => affine.Scale == 0 ? [] : TryGet(affine.Source)?.Select(affine.Unmap),
            KernelSegment segment => segment.Scale == 0 ? [] : TryGet(segment.Function)?
                .Select(point => segment.Minimum + (segment.Maximum - segment.Minimum) * point),
            KernelTimeline timeline => Timeline(timeline),
            _ => null
        };
        return candidates?.Where(x => x > function.Minimum && x < function.Maximum).Concat(function.Breakpoints)
            .Append(function.Minimum).Append(function.Maximum).Distinct().Order().ToArray();
    }

    private static IEnumerable<double>? Timeline(KernelTimeline timeline)
    {
        var points = new List<double>();
        foreach (IKernelFunction segment in timeline.Segments)
        {
            if (TryGet(segment) is not double[] candidates) { return null; }
            points.AddRange(candidates);
        }
        return points;
    }

    private static IEnumerable<double>? Polynomial(KernelPolynomial polynomial)
    {
        ReadOnlySpan<double> c = polynomial.Coefficients;
        while (c.Length > 1 && c[^1] == 0) { c = c[..^1]; }
        if (c.Length <= 2) { return []; }
        if (c.Length == 3)
        { return [polynomial.Minimum - (c[1] / c[2]) / 2]; }
        if (c.Length != 4) { return null; }
        double scale = Math.Max(Math.Abs(c[1]), Math.Max(Math.Abs(c[2]), Math.Abs(c[3])));
        double a = 3 * (c[3] / scale), b = 2 * (c[2] / scale), d = c[1] / scale;
        if (a == 0) { return null; }
        double discriminant = Math.FusedMultiplyAdd(b, b, -4 * a * d);
        if (discriminant < 0) { return []; }
        double q = -0.5 * (b + Math.CopySign(Math.Sqrt(discriminant), b));
        return q == 0 ? [polynomial.Minimum] : [polynomial.Minimum + q / a, polynomial.Minimum + d / q];
    }

    private static IEnumerable<double>? Easing(KernelEasing easing)
    {
        if (easing.Kind == KernelEasingKind.Custom) { return null; }
        if (easing.Extended is not ExtendedEasing extended) { return easing.Breakpoints; }
        IEnumerable<double> outwardExtrema;
        switch (extended.Kind)
        {
            case KernelEasingKind.Back:
                double s = extended.Parameter * (extended.Direction == KernelEasingDirection.InOut ? 1.525 : 1);
                outwardExtrema = [1 - 2 * s / (3 * (1 + s))];
                break;
            case KernelEasingKind.Elastic:
                double w = 2 * Math.PI / extended.Period;
                double offset = Math.Atan2(extended.Parameter, w);
                int count = (int)Math.Floor((w + offset) / Math.PI);
                outwardExtrema = Enumerable.Range(1, count).Select(k => (k * Math.PI - offset) / w);
                break;
            case KernelEasingKind.Bounce:
                outwardExtrema = [4.0 / 11, 6.0 / 11, 8.0 / 11, 9.0 / 11, 10.0 / 11, 21.0 / 22];
                break;
            default:
                return easing.Breakpoints;
        }
        return (extended.Direction switch
        {
            KernelEasingDirection.In => outwardExtrema.Select(x => 1 - x),
            KernelEasingDirection.Out => outwardExtrema,
            _ => outwardExtrema.Select(x => (1 - x) / 2).Concat(outwardExtrema.Select(x => 0.5 + x / 2))
        }).Concat(easing.Breakpoints);
    }
}
