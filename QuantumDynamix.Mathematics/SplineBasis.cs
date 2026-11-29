namespace QuantumDynamix.Mathematics;

internal static class SplineBasis
{
    // The active domain is [U[p], U[n]]. At the outer limits select the inward span.
    internal static int FindSpan(ReadOnlySpan<double> knots, int degree, int count, double parameter, bool left)
    {
        double minimum = knots[degree];
        double maximum = knots[count];
        int span;
        if (parameter == maximum)
        {
            span = count - 1;
            while (span > degree && knots[span] == maximum) { span--; }
        }
        else if (parameter == minimum)
        {
            span = degree;
            while (span + 1 < count && knots[span + 1] == minimum) { span++; }
        }
        else
        {
            int low = degree;
            int high = count;
            while (low + 1 < high)
            {
                int middle = low + (high - low) / 2;
                if (knots[middle] < parameter || (!left && knots[middle] == parameter)) { low = middle; }
                else { high = middle; }
            }
            span = low;
        }
        return span;
    }

    // Store derivative rows contiguously, starting at the first of the p+1 active controls.
    internal static int Evaluate(ReadOnlySpan<double> knots, ReadOnlySpan<double> scaledWeights, int splineDegree,
        double parameter, bool useLeftLimit, int derivativeOrder, Span<double> destination)
    {
        int count = knots.Length - splineDegree - 1;
        int span = FindSpan(knots, splineDegree, count, parameter, useLeftLimit);
        // Work only on the p+1 local basis functions; differentiate the degree recurrence.
        int p = splineDegree;
        int first = span - p;
        int columns = p + 2;
        long bufferLength = (derivativeOrder + 1L) * columns;
        const int MaximumStackEntries = 128;
        Span<double> previous = bufferLength <= MaximumStackEntries
            ? stackalloc double[(int)bufferLength] : new double[bufferLength];
        Span<double> current = bufferLength <= MaximumStackEntries
            ? stackalloc double[(int)bufferLength] : new double[bufferLength];
        // Each pass overwrites a growing region. Inactive cells and the right sentinel stay zero.
        previous.Clear();
        current.Clear();
        previous[p] = 1;
        for (int degree = 1; degree <= p; degree++)
        {
            for (int local = p - degree; local <= p; local++)
            {
                int i = first + local;
                double left = knots[i + degree] - knots[i];
                double right = knots[i + degree + 1] - knots[i + 1];
                current[local] = (left == 0 ? 0 : (parameter - knots[i]) / left * previous[local])
                    + (right == 0 ? 0 : (knots[i + degree + 1] - parameter) / right * previous[local + 1]);
                for (int order = 1; order <= System.Math.Min(degree, derivativeOrder); order++)
                {
                    int index = order * columns + local;
                    int previousIndex = index - columns;
                    current[index] = (left == 0 ? 0 : degree / left * previous[previousIndex])
                        - (right == 0 ? 0 : degree / right * previous[previousIndex + 1]);
                }
            }
            Span<double> reusable = previous;
            previous = current;
            current = reusable;
        }
        if (scaledWeights.IsEmpty)
        {
            for (int order = 0; order <= derivativeOrder; order++)
            {
                previous.Slice(order * columns, p + 1).CopyTo(destination.Slice(order * (p + 1), p + 1));
                for (int j = 0; j <= p; j++)
                {
                    if (!double.IsFinite(destination[order * (p + 1) + j]))
                    { throw new ArithmeticException("Spline basis derivative exceeds finite range."); }
                }
            }
            return first;
        }

        Span<double> denominator = derivativeOrder < MaximumStackEntries
            ? stackalloc double[derivativeOrder + 1] : new double[derivativeOrder + 1];
        denominator.Clear();
        for (int order = 0; order <= derivativeOrder; order++)
        {
            int row = order * columns;
            for (int j = 0; j <= p; j++) { denominator[order] += previous[row + j] * scaledWeights[first + j]; }
        }
        if (!(denominator[0] > 0) || !double.IsFinite(denominator[0])) { throw new ArithmeticException("Rational denominator is not resolvable."); }
        for (int order = 0; order <= derivativeOrder; order++)
        {
            int row = order * columns;
            for (int j = 0; j <= p; j++)
            {
                double numerator = previous[row + j] * scaledWeights[first + j];
                double binomial = 1;
                for (int k = 1; k <= order; k++)
                {
                    binomial *= (double)(order - k + 1) / k;
                    numerator -= binomial * denominator[k] * destination[(order - k) * (p + 1) + j];
                }
                destination[order * (p + 1) + j] = numerator / denominator[0];
                if (!double.IsFinite(destination[order * (p + 1) + j])) { throw new ArithmeticException("Spline basis derivative exceeds finite range."); }
            }
        }
        return first;
    }
}
