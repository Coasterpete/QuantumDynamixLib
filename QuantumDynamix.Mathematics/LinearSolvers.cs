namespace QuantumDynamix.Mathematics;

/// <summary>Outcome of an FP64 linear solve.</summary>
public enum LinearSolveStatus
{
    /// <summary>The requested numerical checks passed.</summary>
    Success,
    /// <summary>The factors do not resolve the rank required for a unique solution.</summary>
    RankDeficient,
    /// <summary>The system was sensitive at the requested condition threshold.</summary>
    IllConditioned,
    /// <summary>The positive-definite method encountered a nonpositive pivot or curvature.</summary>
    NotPositiveDefinite,
    /// <summary>Equality rows conflict within the supplied numerical contract.</summary>
    Infeasible,
    /// <summary>Arithmetic or reported quantities exceeded representable range.</summary>
    NonRepresentable,
    /// <summary>The computed candidate did not pass the residual test.</summary>
    ResidualNotMet,
    /// <summary>The allowed iterative work was exhausted.</summary>
    IterationLimit,
    /// <summary>Cancellation was observed.</summary>
    Cancelled
}

/// <summary>Numerical thresholds and iteration budget for the linear solvers.</summary>
public sealed class LinearSolveOptions
{
    /// <summary>Relative floor used to decide numerical rank or reject small scaled pivots.</summary>
    public double RankTolerance { get; init; } = 1e-12;
    /// <summary>Normwise backward-error limit for square systems.</summary>
    public double BackwardErrorTolerance { get; init; } = 1e-12;
    /// <summary>Condition estimates below this relative threshold are reported as ill-conditioned.</summary>
    public double MinimumReciprocalCondition { get; init; } = 1e-10;
    /// <summary>Equality residual limit in least squares, relative to the larger of one and the absolute target.</summary>
    public double EqualityTolerance { get; init; } = 1e-10;
    /// <summary>Maximum number of conjugate-gradient iterations.</summary>
    public int MaximumIterations { get; init; } = 10_000;
    /// <summary>Whether dense solvers estimate conditioning with repeated triangular solves.</summary>
    public bool EstimateCondition { get; init; } = true;

    internal void Validate()
    {
        ValidateUnitFraction(RankTolerance, nameof(RankTolerance));
        ValidateUnitFraction(BackwardErrorTolerance, nameof(BackwardErrorTolerance));
        ValidateUnitFraction(MinimumReciprocalCondition, nameof(MinimumReciprocalCondition));
        ValidateUnitFraction(EqualityTolerance, nameof(EqualityTolerance));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(MaximumIterations);
    }

    private static void ValidateUnitFraction(double value, string name)
    {
        if (!double.IsFinite(value) || value <= 0 || value >= 1)
            throw new ArgumentOutOfRangeException(name, "Supply a finite value between zero and one.");
    }
}

/// <summary>Immutable numerical result. A caller may share a completed result between threads.</summary>
public sealed class LinearSolveResult
{
    /// <summary>Numerical outcome.</summary>
    public LinearSolveStatus Status { get; }
    /// <summary>Independent copy of the finite candidate, when available, in the original variable units.</summary>
    public IReadOnlyList<double>? Solution { get; }
    /// <summary>Infinity-norm backward error for a square system, when evaluated.</summary>
    public double? BackwardError { get; }
    /// <summary>Unweighted two-norm objective residual in the caller's supplied least-squares equation scale.</summary>
    public double? LeastSquaresResidualNorm { get; }
    /// <summary>Maximum absolute equality residual scaled by the larger of one and the absolute row target.</summary>
    public double? EqualityResidual { get; }
    /// <summary>Estimated reciprocal infinity-norm condition of the square system or the triangular least-squares factor.</summary>
    public double? ReciprocalConditionEstimate { get; }
    /// <summary>Estimated numerical rank, when evaluated. For constrained least squares this includes the resolved equality rank.</summary>
    public int? Rank { get; }
    /// <summary>Number of completed iterations of an iterative solver.</summary>
    public int Iterations { get; }

    internal LinearSolveResult(LinearSolveStatus status, double[]? solution = null, double? backwardError = null,
        double? leastSquaresResidualNorm = null, double? equalityResidual = null,
        double? reciprocalConditionEstimate = null, int? rank = null, int iterations = 0)
    {
        Status = status;
        Solution = solution == null ? null : Array.AsReadOnly(solution);
        BackwardError = backwardError;
        LeastSquaresResidualNorm = leastSquaresResidualNorm;
        EqualityResidual = equalityResidual;
        ReciprocalConditionEstimate = reciprocalConditionEstimate;
        Rank = rank;
        Iterations = iterations;
    }
}

/// <summary>Finite, managed FP64 linear solvers. Input equation and variable units are set by the caller.</summary>
/// <remarks>Inputs are read synchronously and must remain stable during a call. Callers own input scaling that weights equations.</remarks>
public static partial class LinearSolvers
{
    /// <summary>Solves a square system using row scaling, partial pivoting, and LU factorization.</summary>
    /// <param name="matrix">Finite nonempty square coefficients.</param>
    /// <param name="rightHandSide">Finite right-hand-side vector.</param>
    /// <param name="options">Optional numerical thresholds.</param>
    /// <param name="cancellationToken">Cooperative cancellation between factor rows and condition-estimation solves.</param>
    public static LinearSolveResult SolveSquare(double[,] matrix, ReadOnlySpan<double> rightHandSide,
        LinearSolveOptions? options = null, CancellationToken cancellationToken = default) =>
        SolveDense(matrix, rightHandSide, false, options, cancellationToken);

    /// <summary>Solves a symmetric positive-definite system using diagonally scaled Cholesky factorization.</summary>
    /// <param name="matrix">Finite nonempty square coefficients with identical mirrored entries.</param>
    /// <param name="rightHandSide">Finite right-hand-side vector.</param>
    /// <param name="options">Optional numerical thresholds.</param>
    /// <param name="cancellationToken">Cooperative cancellation between factor rows and condition-estimation solves.</param>
    public static LinearSolveResult SolvePositiveDefinite(double[,] matrix, ReadOnlySpan<double> rightHandSide,
        LinearSolveOptions? options = null, CancellationToken cancellationToken = default) =>
        SolveDense(matrix, rightHandSide, true, options, cancellationToken);

    /// <summary>Minimizes the Euclidean equation residual by pivoted Householder QR, optionally subject to hard equalities.</summary>
    /// <param name="matrix">Finite objective coefficients with at least one row and column.</param>
    /// <param name="rightHandSide">Finite objective row targets.</param>
    /// <param name="equalities">Optional finite equality matrix with the same columns as <paramref name="matrix"/>.</param>
    /// <param name="equalityTargets">One target per equality row, or an empty span for unconstrained least squares.</param>
    /// <param name="options">Optional rank, equality, and conditioning thresholds.</param>
    /// <param name="cancellationToken">Cooperative cancellation between factorizations and factor steps.</param>
    /// <remarks>A rank-deficient objective on the feasible null space does not yield a unique solution.</remarks>
    public static LinearSolveResult SolveLeastSquares(double[,] matrix, ReadOnlySpan<double> rightHandSide,
        double[,]? equalities = null, ReadOnlySpan<double> equalityTargets = default, LinearSolveOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        options = ValidateOptions(options);
        ValidateDense(matrix, rightHandSide, false, false);
        int columns = matrix.GetLength(1);
        if (equalities is null)
        {
            if (!equalityTargets.IsEmpty) throw new ArgumentException("Equality targets require an equality matrix.", nameof(equalityTargets));
        }
        else
        {
            ValidateDense(equalities, equalityTargets, false, false, allowEmptyRows: true);
            if (equalities.GetLength(1) != columns)
                throw new ArgumentException("Equality and objective columns must coincide.", nameof(equalities));
        }

        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            double[] targets = rightHandSide.ToArray();
            if (equalities != null && equalities.GetLength(0) != 0)
            {
                var equations = new LinearEquation[equalityTargets.Length];
                for (int i = 0; i < equations.Length; i++)
                {
                    var row = new double[columns];
                    for (int j = 0; j < columns; j++) row[j] = equalities[i, j];
                    equations[i] = new(row, equalityTargets[i]);
                }

                LeastSquaresSolution result = ConstrainedLeastSquares.Solve(matrix, targets, equations,
                    fixedValues: null, tolerance: options.EqualityTolerance, rankTolerance: options.RankTolerance,
                    estimateCondition: options.EstimateCondition, cancellationToken: cancellationToken);
                int rank = result.Rank + result.ConstraintRank;
                if (result.Infeasible)
                {
                    int checkedRank = EqualityRankAtWorkingPrecision(equations, result.ConstraintRank,
                        options, cancellationToken, out bool explicitConflict);
                    LinearSolveStatus conflictStatus = !explicitConflict && checkedRank > result.ConstraintRank
                        ? LinearSolveStatus.IllConditioned : LinearSolveStatus.Infeasible;
                    return new(conflictStatus, equalityResidual: result.ConstraintResidual, rank: checkedRank);
                }
                if (result.Values == null)
                    return new(LinearSolveStatus.RankDeficient, rank: rank, reciprocalConditionEstimate: 0);

                double equalityError = EqualityError(equalities, result.Values, equalityTargets);
                LinearSolveStatus status = equalityError > options.EqualityTolerance
                    ? LinearSolveStatus.ResidualNotMet
                    : DetermineStatus(result.ReducedReciprocalConditionEstimate, options);
                return new(status, result.Values, leastSquaresResidualNorm: result.Residual,
                    equalityResidual: equalityError, reciprocalConditionEstimate: result.ReducedReciprocalConditionEstimate, rank: rank);
            }

            var qr = new ConstrainedLeastSquares.PivotedQr(matrix, false, options.RankTolerance, cancellationToken);
            if (qr.Rank != columns) return new(LinearSolveStatus.RankDeficient, rank: qr.Rank, reciprocalConditionEstimate: 0);
            double[] solution = qr.Solve(targets);
            RequireFinite(solution);
            double residualNorm = ConstrainedLeastSquares.Norm(Residuals(matrix, solution, targets));
            double? reciprocalCondition = options.EstimateCondition ? qr.ReciprocalCondition(cancellationToken) : null;
            return new(DetermineStatus(reciprocalCondition, options), solution, leastSquaresResidualNorm: residualNorm,
                reciprocalConditionEstimate: reciprocalCondition, rank: qr.Rank);
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return new(LinearSolveStatus.Cancelled);
        }
        catch (ArithmeticException)
        {
            return new(LinearSolveStatus.NonRepresentable);
        }
    }

    private static LinearSolveResult SolveDense(double[,] matrix, ReadOnlySpan<double> rhs, bool cholesky,
        LinearSolveOptions? options, CancellationToken cancellationToken)
    {
        options = ValidateOptions(options);
        double aScale = ValidateDense(matrix, rhs, true, cholesky);
        int n = rhs.Length;
        if (cancellationToken.IsCancellationRequested) return new(LinearSolveStatus.Cancelled);
        if (aScale == 0) return new(LinearSolveStatus.RankDeficient, rank: 0, reciprocalConditionEstimate: 0);

        double bScale = MaxAbs(rhs);
        // Solve with independent normalized coefficient and target scales, allowing the residual
        // check and condition estimate to operate on finite numbers at both extremes of FP64.
        var normalized = new double[n, n];
        var targets = new double[n];
        for (int row = 0; row < n; row++)
        {
            targets[row] = bScale == 0 ? 0 : rhs[row] / bScale;
            for (int column = 0; column < n; column++) normalized[row, column] = matrix[row, column] / aScale;
        }

        try
        {
            Func<double[], double[]> solve = cholesky
                ? new SymmetricScaledCholesky(normalized, options.RankTolerance, cancellationToken).Solve
                : new RowScaledLu(normalized, options.RankTolerance, cancellationToken).Solve;
            double[] solution = solve(targets);
            UnscaleSolution(solution, aScale, bScale);
            double error = DenseBackwardError(matrix, solution, rhs, aScale);
            double? reciprocalCondition = options.EstimateCondition
                ? ReciprocalCondition(n, (row, column) => normalized[row, column], solve, cancellationToken)
                : null;
            LinearSolveStatus status = error > options.BackwardErrorTolerance
                ? LinearSolveStatus.ResidualNotMet : DetermineStatus(reciprocalCondition, options);
            return new(status, solution, error, reciprocalConditionEstimate: reciprocalCondition, rank: n);
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return new(LinearSolveStatus.Cancelled);
        }
        catch (DenseFactorException error)
        {
            if (!double.IsFinite(error.Pivot)) return new(LinearSolveStatus.NonRepresentable);
            if (cholesky && error.Pivot < -options.RankTolerance) return new(LinearSolveStatus.NotPositiveDefinite);
            try
            {
                int rank = new ConstrainedLeastSquares.PivotedQr(normalized, false, options.RankTolerance, cancellationToken).Rank;
                return rank == n
                    ? new(LinearSolveStatus.IllConditioned, rank: rank)
                    : new(LinearSolveStatus.RankDeficient, rank: rank, reciprocalConditionEstimate: 0);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                return new(LinearSolveStatus.Cancelled);
            }
            catch (ArithmeticException)
            {
                return new(LinearSolveStatus.NonRepresentable);
            }
        }
        catch (ArithmeticException)
        {
            return new(LinearSolveStatus.NonRepresentable);
        }
    }

    internal static double ReciprocalCondition(int n, Func<int, int, double> coefficient,
        Func<double[], double[]> solve, CancellationToken cancellationToken = default)
    {
        if (n == 0) return 1;
        double norm = 0;
        for (int row = 0; row < n; row++)
        {
            double sum = 0;
            for (int column = 0; column < n; column++) sum += Math.Abs(coefficient(row, column));
            norm = Math.Max(norm, sum);
        }
        double[] inverseRowSums = new double[n];
        double[] unit = new double[n];
        for (int column = 0; column < n; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            unit[column] = 1;
            double[] inverseColumn = solve(unit);
            unit[column] = 0;
            for (int row = 0; row < n; row++) inverseRowSums[row] += Math.Abs(inverseColumn[row]);
        }
        double inverseNorm = MaxAbs(inverseRowSums);
        if (!(inverseNorm > 0) || !double.IsFinite(norm)) return 0;
        double condition = ScaleRatio(1, 1, norm, inverseNorm);
        return Math.Min(1, condition);
    }

    private static double DenseBackwardError(double[,] matrix, double[] solution, ReadOnlySpan<double> rhs, double aScale)
    {
        (double xWeight, double bWeight, double xScale, double bScale) = ResidualScales(solution, rhs, aScale);
        double error = 0;
        double norm = 0;
        for (int i = 0; i < rhs.Length; i++)
        {
            double residual = bScale == 0 ? 0 : -bWeight * (rhs[i] / bScale);
            double rowSum = 0;
            for (int j = 0; j < solution.Length; j++)
            {
                double a = matrix[i, j] / aScale;
                rowSum += Math.Abs(a);
                if (xScale != 0) residual += xWeight * a * (solution[j] / xScale);
            }
            error = Math.Max(error, Math.Abs(residual));
            norm = Math.Max(norm, rowSum);
        }
        return BackwardError(error, xWeight * norm + bWeight);
    }

    private static double BackwardError(double error, double scale) => scale == 0 ? 0 : error / scale;

    private static (double XWeight, double BWeight, double XScale, double BScale) ResidualScales(
        ReadOnlySpan<double> solution, ReadOnlySpan<double> rhs, double aScale)
    {
        double xScale = MaxAbs(solution);
        double bScale = MaxAbs(rhs);
        if (xScale == 0 || bScale == 0) return (xScale == 0 ? 0 : 1, bScale == 0 ? 0 : 1, xScale, bScale);
        double ratio = ScaleRatio(aScale, xScale, bScale, 1);
        return ratio <= 1 ? (ratio, 1, xScale, bScale) : (1, ScaleRatio(bScale, 1, aScale, xScale), xScale, bScale);
    }

    private static double[] Residuals(double[,] matrix, double[] solution, ReadOnlySpan<double> rhs)
    {
        var residual = new double[rhs.Length];
        for (int row = 0; row < residual.Length; row++)
        {
            double sum = -rhs[row];
            for (int j = 0; j < solution.Length; j++) sum += matrix[row, j] * solution[j];
            residual[row] = sum;
        }
        return residual;
    }

    private static double EqualityError(double[,] matrix, double[] solution, ReadOnlySpan<double> targets)
    {
        double[] residuals = Residuals(matrix, solution, targets);
        RequireFinite(residuals);
        double max = 0;
        for (int i = 0; i < residuals.Length; i++) max = Math.Max(max, Math.Abs(residuals[i]) / Math.Max(1, Math.Abs(targets[i])));
        return max;
    }

    private static int EqualityRankAtWorkingPrecision(LinearEquation[] equations, int reportedRank,
        LinearSolveOptions options, CancellationToken cancellationToken, out bool explicitConflict)
    {
        explicitConflict = false;
        int n = equations[0].Row.Length;
        var transpose = new double[n, equations.Length];
        for (int row = 0; row < equations.Length; row++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            LinearEquation equation = equations[row];
            double scale = ConstrainedLeastSquares.Norm(equation.Row);
            if (scale == 0)
            {
                if (Math.Abs(equation.Target) > options.EqualityTolerance * Math.Max(1, Math.Abs(equation.Target)))
                {
                    explicitConflict = true;
                    return reportedRank;
                }
                continue;
            }
            for (int column = 0; column < n; column++) transpose[column, row] = equation.Row[column] / scale;
        }

        // A contradiction created only by truncating a small nonzero pivot cannot establish infeasibility.
        const double machineEpsilon = 2.220446049250313e-16;
        double floor = machineEpsilon * Math.Max(n, equations.Length);
        return options.RankTolerance <= floor
            ? reportedRank
            : new ConstrainedLeastSquares.PivotedQr(transpose, false, floor, cancellationToken).Rank;
    }

    private static double ValidateDense(double[,] matrix, ReadOnlySpan<double> rhs, bool requireSquare,
        bool requireSymmetry, bool allowEmptyRows = false)
    {
        ArgumentNullException.ThrowIfNull(matrix);
        int rows = matrix.GetLength(0);
        int columns = matrix.GetLength(1);
        if (columns == 0 || rows == 0 && !allowEmptyRows || rhs.Length != rows || requireSquare && rows != columns)
            throw new ArgumentException("Coefficient and target dimensions do not match the requested system.", nameof(matrix));
        double scale = 0;
        for (int i = 0; i < rows; i++)
        {
            if (!double.IsFinite(rhs[i])) throw new ArgumentException("Targets must be finite.", nameof(rhs));
            for (int j = 0; j < columns; j++)
            {
                double a = matrix[i, j];
                if (!double.IsFinite(a) || requireSymmetry && a != matrix[j, i])
                    throw new ArgumentException("Coefficients must be finite and exactly symmetric for Cholesky.", nameof(matrix));
                scale = Math.Max(scale, Math.Abs(a));
            }
        }
        return scale;
    }

    private static LinearSolveOptions ValidateOptions(LinearSolveOptions? options)
    {
        options ??= new();
        options.Validate();
        return options;
    }

    private static double MaxAbs(ReadOnlySpan<double> values)
    {
        double max = 0;
        foreach (double value in values) max = Math.Max(max, Math.Abs(value));
        return max;
    }

    private static void RequireFinite(ReadOnlySpan<double> values)
    {
        foreach (double value in values)
            if (!double.IsFinite(value)) throw new ArithmeticException("Numerical calculation exceeded the finite range.");
    }

    private static void UnscaleSolution(double[] solution, double aScale, double bScale)
    {
        RequireFinite(solution);
        for (int i = 0; i < solution.Length; i++)
        {
            double unscaled = Math.CopySign(ScaleRatio(Math.Abs(solution[i]), bScale, aScale, 1), solution[i]);
            if (solution[i] != 0 && unscaled == 0) throw new ArithmeticException("Solution underflows in the caller's units.");
            solution[i] = unscaled;
        }
        RequireFinite(solution);
    }

    private static double ScaleRatio(double a, double b, double c, double d)
    {
        if (a == 0 || b == 0) return 0;
        int exponentA = Math.ILogB(a);
        int exponentB = Math.ILogB(b);
        int exponentC = Math.ILogB(c);
        int exponentD = Math.ILogB(d);
        double fraction = (Math.ScaleB(a, -exponentA) * Math.ScaleB(b, -exponentB)) /
            (Math.ScaleB(c, -exponentC) * Math.ScaleB(d, -exponentD));
        return Math.ScaleB(fraction, exponentA + exponentB - exponentC - exponentD);
    }

    private static LinearSolveStatus DetermineStatus(double? reciprocalCondition, LinearSolveOptions options) =>
        reciprocalCondition < options.MinimumReciprocalCondition ? LinearSolveStatus.IllConditioned : LinearSolveStatus.Success;
}
