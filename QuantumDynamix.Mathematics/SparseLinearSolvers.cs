namespace QuantumDynamix.Mathematics;

public static partial class LinearSolvers
{
    /// <summary>Solves a symmetric positive-definite sparse system by diagonally preconditioned conjugate gradients.</summary>
    /// <param name="matrix">Finite square coefficients with identical mirrored entries.</param>
    /// <param name="rightHandSide">Exactly one finite value per row.</param>
    /// <param name="options">Optional backward-error tolerance and iteration budget.</param>
    /// <param name="cancellationToken">Cooperative cancellation checked once per iteration.</param>
    /// <remarks>Positive definiteness is a precondition. Nonpositive curvature on an explored search direction
    /// is reported, but a successful iteration does not establish rank or definiteness on unexplored directions.
    /// The method does not estimate a reciprocal condition number.</remarks>
    public static LinearSolveResult SolveConjugateGradient(SparseMatrix matrix, ReadOnlySpan<double> rightHandSide,
        LinearSolveOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(matrix);
        options = ValidateOptions(options);
        int n = matrix.RowCount;
        if (matrix.ColumnCount != n || rightHandSide.Length != n || !matrix.IsSymmetric())
            throw new ArgumentException("A symmetric square matrix must match the right-hand side.", nameof(matrix));
        foreach (double value in rightHandSide)
            if (!double.IsFinite(value)) throw new ArgumentException("Targets must be finite.", nameof(rightHandSide));
        if (cancellationToken.IsCancellationRequested) return new(LinearSolveStatus.Cancelled);

        double aScale = matrix.MaxAbsCoefficient();
        double bScale = MaxAbs(rightHandSide);
        if (aScale == 0) return new(LinearSolveStatus.RankDeficient, rank: 0, reciprocalConditionEstimate: 0);

        SparseMatrix scaled = matrix.Normalize(aScale);
        double norm = scaled.ScaledInfinityNorm(1);
        var diagonal = new double[n];
        var targets = new double[n];
        for (int i = 0; i < n; i++)
        {
            double value = matrix[i, i];
            if (value <= 0) return new(LinearSolveStatus.NotPositiveDefinite);
            diagonal[i] = value / aScale;
            if (diagonal[i] == 0) return new(LinearSolveStatus.IllConditioned);
            targets[i] = bScale == 0 ? 0 : rightHandSide[i] / bScale;
        }
        if (bScale == 0) return new(LinearSolveStatus.Success, new double[n], 0);

        var solution = new double[n];
        var residual = (double[])targets.Clone();
        var direction = new double[n];
        var product = new double[n];
        double residualProduct = PreconditionedNormSquared(residual, diagonal, direction, 0);
        int completed = 0;
        try
        {
            for (; completed < options.MaximumIterations; completed++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!(residualProduct > 0) || !double.IsFinite(residualProduct))
                    return new(LinearSolveStatus.NonRepresentable, iterations: completed);
                scaled.MultiplyCore(direction, product);
                double curvature = Dot(direction, product);
                if (!double.IsFinite(curvature)) return new(LinearSolveStatus.NonRepresentable, iterations: completed);
                if (curvature <= 0) return new(LinearSolveStatus.NotPositiveDefinite, iterations: completed);

                double step = residualProduct / curvature;
                for (int i = 0; i < n; i++)
                {
                    solution[i] += step * direction[i];
                    residual[i] -= step * product[i];
                }
                RequireFinite(solution);
                RequireFinite(residual);

                double bError = BackwardError(MaxAbs(residual), norm * MaxAbs(solution) + 1);
                if (bError <= options.BackwardErrorTolerance)
                {
                    LinearSolveResult candidate = FinishSparse(scaled, solution, rightHandSide, product, norm,
                        aScale, bScale, options, completed + 1, LinearSolveStatus.ResidualNotMet);
                    if (candidate.Status != LinearSolveStatus.ResidualNotMet) return candidate;
                    // Recursive residual drifted below its true value. Restart with the explicitly evaluated residual.
                    scaled.MultiplyCore(solution, product);
                    for (int i = 0; i < n; i++) residual[i] = targets[i] - product[i];
                    residualProduct = PreconditionedNormSquared(residual, diagonal, direction, 0);
                }
                else
                {
                    double next = 0;
                    for (int i = 0; i < n; i++) next += residual[i] * (residual[i] / diagonal[i]);
                    residualProduct = PreconditionedNormSquared(residual, diagonal, direction, next / residualProduct);
                }
            }

            return FinishSparse(scaled, solution, rightHandSide, product, norm, aScale, bScale, options, completed,
                LinearSolveStatus.IterationLimit);
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return new(LinearSolveStatus.Cancelled, iterations: completed);
        }
        catch (ArithmeticException)
        {
            return new(LinearSolveStatus.NonRepresentable, iterations: completed);
        }
    }

    private static LinearSolveResult FinishSparse(SparseMatrix scaled, double[] solution, ReadOnlySpan<double> rhs,
        double[] product, double norm, double aScale, double bScale, LinearSolveOptions options, int iterations,
        LinearSolveStatus failure)
    {
        var actual = (double[])solution.Clone();
        UnscaleSolution(actual, aScale, bScale);
        (double xWeight, double bWeight, double xScale, _) = ResidualScales(actual, rhs, aScale);
        var normalized = new double[actual.Length];
        if (xScale > 0)
            for (int i = 0; i < actual.Length; i++) normalized[i] = actual[i] / xScale;

        scaled.MultiplyCore(normalized, product);
        double maxResidual = 0;
        for (int i = 0; i < rhs.Length; i++)
            maxResidual = Math.Max(maxResidual, Math.Abs(xWeight * product[i] - bWeight * (rhs[i] / bScale)));
        double error = BackwardError(maxResidual, xWeight * norm + bWeight);
        LinearSolveStatus status = error <= options.BackwardErrorTolerance ? LinearSolveStatus.Success : failure;
        return new(status, actual, error, iterations: iterations);
    }

    private static double Dot(ReadOnlySpan<double> left, ReadOnlySpan<double> right)
    {
        double result = 0;
        for (int i = 0; i < left.Length; i++) result += left[i] * right[i];
        return result;
    }

    private static double PreconditionedNormSquared(double[] residual, double[] diagonal, double[] direction, double beta)
    {
        double product = 0;
        for (int i = 0; i < residual.Length; i++)
        {
            double scaledResidual = residual[i] / diagonal[i];
            direction[i] = beta == 0 ? scaledResidual : scaledResidual + beta * direction[i];
            product += residual[i] * scaledResidual;
        }
        return product;
    }
}
