namespace QuantumDynamix.Mathematics;

internal sealed class DenseFactorException(double pivot, string message) : ArithmeticException(message)
{
    internal double Pivot { get; } = pivot;
}

// Store row swaps and elimination multipliers in their original elimination order.
// Applying those operations to any right-hand side reproduces in-place Gaussian elimination.
internal sealed class RowScaledLu
{
    private readonly double[,] factors;
    private readonly double[] scales;
    private readonly int[] swaps;

    internal RowScaledLu(double[,] matrix, double minimumScaledPivot, CancellationToken cancellationToken = default)
    {
        int n = matrix.GetLength(0);
        factors = (double[,])matrix.Clone();
        scales = new double[n];
        swaps = new int[n];
        for (int i = 0; i < n; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            double scale = 0;
            for (int j = 0; j < n; j++) scale = Math.Max(scale, Math.Abs(factors[i, j]));
            if (!(scale > 0) || !double.IsFinite(scale)) throw new DenseFactorException(scale, "Zero or nonfinite row scale.");
            scales[i] = scale;
            for (int j = 0; j < n; j++) factors[i, j] /= scale;
        }

        for (int k = 0; k < n; k++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            int pivotRow = k;
            for (int i = k + 1; i < n; i++)
                if (Math.Abs(factors[i, k]) > Math.Abs(factors[pivotRow, k])) pivotRow = i;
            double pivot = Math.Abs(factors[pivotRow, k]);
            if (!double.IsFinite(pivot) || pivot <= minimumScaledPivot)
                throw new DenseFactorException(pivot, "Numerically singular scaled LU pivot.");

            swaps[k] = pivotRow;
            if (pivotRow != k)
                for (int j = k; j < n; j++) (factors[k, j], factors[pivotRow, j]) = (factors[pivotRow, j], factors[k, j]);
            for (int i = k + 1; i < n; i++)
            {
                double multiplier = factors[i, k] / factors[k, k];
                factors[i, k] = multiplier;
                for (int j = k + 1; j < n; j++) factors[i, j] -= multiplier * factors[k, j];
            }
        }
    }

    internal double[] Solve(double[] rhs)
    {
        int n = rhs.Length;
        var transformed = new double[n];
        for (int i = 0; i < n; i++) transformed[i] = rhs[i] / scales[i];
        for (int k = 0; k < n; k++)
        {
            int pivot = swaps[k];
            if (pivot != k) (transformed[k], transformed[pivot]) = (transformed[pivot], transformed[k]);
            for (int i = k + 1; i < n; i++) transformed[i] -= factors[i, k] * transformed[k];
        }
        var solution = new double[n];
        for (int i = n - 1; i >= 0; i--)
        {
            double value = transformed[i];
            for (int j = i + 1; j < n; j++) value -= factors[i, j] * solution[j];
            solution[i] = value / factors[i, i];
        }
        return solution;
    }
}

internal sealed class SymmetricScaledCholesky
{
    private readonly double[,] lower;
    private readonly double[] diagonalScale;

    internal double[,] Scaled { get; }
    internal double MinimumPivot { get; }

    internal SymmetricScaledCholesky(double[,] matrix, double minimumScaledPivot,
        CancellationToken cancellationToken = default)
    {
        int n = matrix.GetLength(0);
        diagonalScale = new double[n];
        Scaled = new double[n, n];
        lower = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            double diagonal = matrix[i, i];
            if (!(diagonal > 0) || !double.IsFinite(diagonal))
                throw new DenseFactorException(diagonal, "Nonpositive or nonfinite diagonal.");
            diagonalScale[i] = Math.Sqrt(diagonal);
        }

        double minimumPivot = 1;
        for (int i = 0; i < n; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (int j = 0; j <= i; j++)
            {
                double entry = i == j ? 1 : (matrix[i, j] / diagonalScale[i]) / diagonalScale[j];
                Scaled[i, j] = entry;
                Scaled[j, i] = entry;
                double value = entry;
                for (int k = 0; k < j; k++) value -= lower[i, k] * lower[j, k];
                if (i == j)
                {
                    if (!double.IsFinite(value) || value <= minimumScaledPivot)
                        throw new DenseFactorException(value, "Cholesky pivot is nonpositive or below the scaled pivot floor.");
                    minimumPivot = Math.Min(minimumPivot, value);
                    lower[i, j] = Math.Sqrt(value);
                }
                else
                {
                    lower[i, j] = value / lower[j, j];
                }
            }
        }
        MinimumPivot = minimumPivot;
    }

    internal double[] Solve(double[] rhs)
    {
        double[] scaled = SolveScaled(rhs, out _);
        return Unscale(scaled);
    }

    internal double[] SolveScaled(double[] rhs, out double[] scaledRightHandSide)
    {
        int n = rhs.Length;
        var scaled = new double[n];
        scaledRightHandSide = new double[n];
        SolveScaled(rhs, scaled, scaledRightHandSide);
        return scaled;
    }

    internal void SolveScaled(ReadOnlySpan<double> rhs, Span<double> scaled, Span<double> scaledRightHandSide)
    {
        int n = rhs.Length;
        for (int i = 0; i < n; i++)
        {
            scaledRightHandSide[i] = rhs[i] / diagonalScale[i];
            double value = scaledRightHandSide[i];
            for (int j = 0; j < i; j++) value -= lower[i, j] * scaled[j];
            scaled[i] = value / lower[i, i];
        }
        for (int i = n - 1; i >= 0; i--)
        {
            double value = scaled[i];
            for (int j = i + 1; j < n; j++) value -= lower[j, i] * scaled[j];
            scaled[i] = value / lower[i, i];
        }
    }

    internal double[] Unscale(double[] scaled)
    {
        var result = new double[scaled.Length];
        Unscale(scaled, result);
        return result;
    }

    internal void Unscale(ReadOnlySpan<double> scaled, Span<double> result)
    {
        for (int i = 0; i < result.Length; i++) { result[i] = scaled[i] / diagonalScale[i]; }
    }
}
