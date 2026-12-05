namespace QuantumDynamix.Mathematics;

internal readonly record struct KnotBlend(double Parameter, double Start, double End)
{
    internal double Fraction => (Parameter - Start) / (End - Start);
    internal double Complement => (End - Parameter) / (End - Start);

    internal Interval Enclosure
    {
        get
        {
            if (Parameter == Start) { return Interval.Point(0); }
            if (Parameter == End) { return Interval.One; }
            Interval numerator = Interval.Point(Parameter) - Interval.Point(Start);
            Interval denominator = Interval.Point(End) - Interval.Point(Start);
            Interval fraction = numerator.DividePositive(denominator);
            if (!fraction.IsFinite) { throw new ArithmeticException("The knot insertion fraction could not be enclosed."); }
            return fraction.Unit();
        }
    }
}

internal readonly record struct SplineNet<T>(int Degree, double[] Knots, T[] Controls)
{
    internal double Minimum => Knots[Degree];
    internal double Maximum => Knots[Controls.Length];
}

internal readonly record struct BezierSpan<T>(double Minimum, double Maximum, T[] Controls);

internal static class SplineEditing
{
    internal static int Multiplicity(double[] knots, double parameter)
    {
        int index = Array.BinarySearch(knots, parameter);
        if (index < 0) { return 0; }
        int first = index;
        int last = index;
        while (first > 0 && knots[first - 1] == parameter) { first--; }
        while (last + 1 < knots.Length && knots[last + 1] == parameter) { last++; }
        return last - first + 1;
    }

    internal static SplineNet<T> Insert<T>(SplineNet<T> net, double parameter, Func<T, T, KnotBlend, T> blend)
    {
        // At an unclamped maximum, reflect so the upper-bound insertion acts on the interior side.
        if (parameter == net.Maximum)
        {
            return Reflect(Insert(Reflect(net), -parameter, blend));
        }
        double[] knots = net.Knots;
        int degree = net.Degree;
        int span = UpperBound(knots, parameter) - 1;
        int multiplicity = Multiplicity(knots, parameter);
        int left = span - degree;
        int right = span - multiplicity;
        var controls = new T[net.Controls.Length + 1];
        Array.Copy(net.Controls, controls, left + 1);
        Array.Copy(net.Controls, right, controls, right + 1, net.Controls.Length - right);
        for (int i = left + 1; i <= right; i++)
        {
            controls[i] = blend(net.Controls[i - 1], net.Controls[i], new(parameter, knots[i], knots[i + degree]));
        }
        double[] insertedKnots = new double[knots.Length + 1];
        Array.Copy(knots, insertedKnots, span + 1);
        insertedKnots[span + 1] = parameter;
        Array.Copy(knots, span + 1, insertedKnots, span + 2, knots.Length - span - 1);
        return new(degree, insertedKnots, controls);
    }

    internal static SplineNet<T> Restrict<T>(SplineNet<T> net, double minimum, double maximum,
        Func<T, T, KnotBlend, T> blend)
    {
        net = RaiseMultiplicity(net, minimum, net.Degree + 1, blend);
        net = RaiseMultiplicity(net, maximum, net.Degree + 1, blend);
        int first = UpperBound(net.Knots, minimum) - net.Degree - 1;
        int after = UpperBound(net.Knots, maximum);
        return new(net.Degree, net.Knots[first..after], net.Controls[first..(after - net.Degree - 1)]);
    }

    internal static BezierSpan<T>[] Extract<T>(SplineNet<T> net, Func<T, T, KnotBlend, T> blend,
        IEnumerable<double>? additionalBreaks = null, Action<long>? charge = null)
    {
        double[] breaks = net.Knots.Where(k => k > net.Minimum && k < net.Maximum)
            .Concat(additionalBreaks ?? []).Distinct().Order().ToArray();
        charge?.Invoke((long)net.Knots.Length * (2L * net.Degree + 1));
        net = Restrict(net, net.Minimum, net.Maximum, blend);
        foreach (double knot in breaks)
        {
            int insertions = System.Math.Max(0, net.Degree - Multiplicity(net.Knots, knot));
            charge?.Invoke((long)insertions * (net.Knots.Length + (long)insertions));
            net = RaiseMultiplicity(net, knot, net.Degree, blend);
        }
        charge?.Invoke((long)(breaks.Length + 1) * (net.Degree + 1));
        var result = new BezierSpan<T>[breaks.Length + 1];
        int next = 0;
        for (int k = net.Degree; k < net.Controls.Length; k++)
        {
            if (net.Knots[k] < net.Knots[k + 1])
            {
                result[next++] = new(net.Knots[k], net.Knots[k + 1], net.Controls[(k - net.Degree)..(k + 1)]);
            }
        }
        return result;
    }

    internal static T[] ElevateBezier<T>(T[] controls, int targetDegree, Func<T, T, KnotBlend, T> blend)
    {
        while (controls.Length <= targetDegree)
        {
            int degree = controls.Length;
            var elevated = new T[degree + 1];
            elevated[0] = controls[0];
            elevated[^1] = controls[^1];
            for (int i = 1; i < degree; i++)
            {
                elevated[i] = blend(controls[i], controls[i - 1], new(i, 0, degree));
            }
            controls = elevated;
        }
        return controls;
    }

    internal static SplineNet<T> Remove<T>(SplineNet<T> net, double parameter,
        Func<T, T, double, double, T> solve)
    {
        int removed = UpperBound(net.Knots, parameter) - 1;
        var knots = new double[net.Knots.Length - 1];
        Array.Copy(net.Knots, knots, removed);
        Array.Copy(net.Knots, removed + 1, knots, removed, knots.Length - removed);
        int span = UpperBound(knots, parameter) - 1;
        int left = span - net.Degree;
        int right = span - Multiplicity(knots, parameter);
        var controls = new T[net.Controls.Length - 1];
        Array.Copy(net.Controls, controls, left + 1);
        // With no blended controls, retain the left witness at a possible full break.
        int rightCopy = System.Math.Max(right, left + 1);
        Array.Copy(net.Controls, rightCopy + 1, controls, rightCopy, controls.Length - rightCopy);
        while (right - left > 1)
        {
            double leftAlpha = new KnotBlend(parameter, knots[left + 1], knots[left + 1 + net.Degree]).Fraction;
            double rightAlpha = new KnotBlend(parameter, knots[right], knots[right + net.Degree]).Fraction;
            if (leftAlpha >= 1 - rightAlpha)
            {
                controls[left + 1] = solve(net.Controls[left + 1], controls[left], 1 - leftAlpha, leftAlpha);
                left++;
            }
            else
            {
                controls[right - 1] = solve(net.Controls[right], controls[right], rightAlpha, 1 - rightAlpha);
                right--;
            }
        }
        return new(net.Degree, knots, controls);
    }

    internal static int UpperBound(double[] knots, double key)
    {
        int low = 0;
        int high = knots.Length;
        while (low < high)
        {
            int middle = low + (high - low) / 2;
            if (knots[middle] <= key) { low = middle + 1; }
            else { high = middle; }
        }
        return low;
    }

    private static SplineNet<T> RaiseMultiplicity<T>(SplineNet<T> net, double parameter, int count,
        Func<T, T, KnotBlend, T> blend)
    {
        for (int current = Multiplicity(net.Knots, parameter); current < count; current++)
        {
            net = Insert(net, parameter, blend);
        }
        return net;
    }

    private static SplineNet<T> Reflect<T>(SplineNet<T> net) => new(net.Degree,
        net.Knots.Reverse().Select(k => -k).ToArray(), net.Controls.Reverse().ToArray());
}
