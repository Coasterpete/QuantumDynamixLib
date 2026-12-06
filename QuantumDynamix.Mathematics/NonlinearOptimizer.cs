namespace QuantumDynamix.Mathematics;

/// <summary>Scaled Levenberg–Marquardt and trust-region sequential quadratic programming.</summary>
public static partial class NonlinearOptimizer
{
    /// <summary>Runs one local solve per supplied start and independently evaluates the best available candidate.</summary>
    /// <param name="problem">Original model, variable dimensions and bounds.</param>
    /// <param name="startingPoints">Ordered, finite starting vectors within their inclusive bounds. At least one is required.</param>
    /// <param name="options">Optional numerical settings and shared work budget.</param>
    /// <param name="cancellationToken">Cooperative cancellation between model calls and linear solves.</param>
    /// <remarks>Starts run in order. Convergence is local. The caller supplies objective and constraint scales.
    /// A local run that cannot reach feasibility does not establish global infeasibility.</remarks>
    public static NonlinearOptimizationResult Minimize(NonlinearOptimizationProblem problem, IEnumerable<double[]> startingPoints,
        NonlinearOptimizationOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(problem);
        ArgumentNullException.ThrowIfNull(startingPoints);
        options ??= new();
        options.Validate();
        var work = new Work(problem, options, cancellationToken);
        NonlinearOptimizationStatus? wholeRun = null;
        try
        {
            bool any = false;
            foreach (double[] start in startingPoints)
            {
                any = true;
                work.CheckStart(start);
                Point? first = work.Evaluate((double[])start.Clone());
                if (first == null) continue;
                work.Consider(first, NonlinearOptimizationStatus.IterationLimit);
                NonlinearOptimizationStatus status = SolveLocal(work, first, out Point last);
                work.Consider(last, status);
            }

            if (!any) throw new ArgumentException("At least one starting point is required.", nameof(startingPoints));
        }
        catch (EvaluationBudgetException)
        {
            wholeRun = NonlinearOptimizationStatus.EvaluationLimit;
        }
        catch (ArithmeticException)
        {
            wholeRun = NonlinearOptimizationStatus.NumericalFailure;
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return work.Report(NonlinearOptimizationStatus.Cancelled, null);
        }
        if (work.Best == null) return work.Report(wholeRun ?? NonlinearOptimizationStatus.InvalidModelDomain, null);
        try
        {
            Point? verified = work.Evaluate(work.Best.Variables, verify: true);
            if (verified == null) return work.Report(NonlinearOptimizationStatus.NumericalFailure, null);
            NonlinearOptimizationStatus status = wholeRun ?? work.BestStatus;
            if (status == NonlinearOptimizationStatus.Converged && !work.IsFeasible(verified))
                status = NonlinearOptimizationStatus.Stalled;
            return work.Report(status, verified);
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
            return work.Report(NonlinearOptimizationStatus.Cancelled, null);
        }
        catch (ArithmeticException)
        {
            return work.Report(NonlinearOptimizationStatus.NumericalFailure, null);
        }
    }

    private static NonlinearOptimizationStatus SolveLocal(Work work, Point first, out Point current)
    {
        double radius = work.Options.InitialTrustRadius;
        double damping = 1e-6;
        current = first;
        for (int iteration = 0; iteration < work.Options.MaximumIterations; iteration++)
        {
            work.Iterations++;
            Jacobians? jacobian = work.Jacobian(current);
            if (jacobian == null) return NonlinearOptimizationStatus.NumericalFailure;
            bool feasible = work.IsFeasible(current);
            if (feasible && IsStationary(work, current, jacobian)) return NonlinearOptimizationStatus.Converged;

            List<LinearRow> bounds = ParameterBounds(work.Problem, current.Variables, radius, false);
            double[]? step = feasible
                ? SqpStep(work, current, jacobian, bounds, damping)
                : RestorationStep(work, current, jacobian, bounds, damping);

            Point? trial = step == null ? null : work.Evaluate(StepPoint(work.Problem, current.Variables, step));
            if (step != null && trial != null && feasible && trial.Violation > RepairTolerance(work))
                trial = CorrectTrial(work, trial, jacobian, MaxAbs(step) / 2, damping);
            double ratio = trial == null || step == null ? -1 : ImprovementRatio(work, current, trial, jacobian, step, feasible);
            if (trial != null && ratio > 1e-4)
            {
                current = trial;
                work.Consider(current, NonlinearOptimizationStatus.IterationLimit);
                if (ratio >= 0.75 && MaxAbs(step!) >= radius / 2)
                    radius = Math.Min(radius * 2, 1e12 * work.Options.InitialTrustRadius);
                if (ratio >= 0.75) damping = Math.Max(damping / 4, 1e-12);
            }
            else
            {
                radius /= 4;
                damping = Math.Min(damping * 4, 1e6);
            }

            if (radius < work.Options.StepTolerance) return NonlinearOptimizationStatus.Stalled;
        }

        return NonlinearOptimizationStatus.IterationLimit;
    }

    private static Point CorrectTrial(Work work, Point trial, Jacobians jacobian, double radius, double damping)
    {
        // A tangential SQP step can violate a curved constraint by a second-order term.
        // Make a bounded normal correction against the original residual at the trial point.
        for (int repair = 0; repair < 3 && trial.Violation > RepairTolerance(work) && radius >= work.Options.StepTolerance; repair++)
        {
            List<LinearRow> bounds = ParameterBounds(work.Problem, trial.Variables, radius, false);
            double[]? correction = RestorationStep(work, trial, jacobian, bounds, damping);
            if (correction == null) break;
            Point? corrected = work.Evaluate(StepPoint(work.Problem, trial.Variables, correction));
            if (corrected == null || corrected.Violation >= trial.Violation) break;
            trial = corrected;
            radius -= MaxAbs(correction);
        }
        return trial;
    }

    private static double[]? SqpStep(Work work, Point point, Jacobians jacobian, List<LinearRow> bounds, double damping)
    {
        // A normal step supplies a feasible initial point for the linearized subproblem. The
        // model's right-hand sides can move only enough to accommodate that normal step.
        double[]? normal = RestorationStep(work, point, jacobian, bounds, damping);
        if (normal == null) return null;
        LinearRow[] equalities = Rows(jacobian.Equalities, point.Equalities.Length,
            row => RowDot(jacobian.Equalities, row, normal));
        for (int row = 0; row < point.Inequalities.Length; row++)
        {
            double[] coefficients = GetRow(jacobian.Inequalities, row);
            bounds.Add(new(coefficients, Math.Max(-point.Inequalities[row], Dot(coefficients, normal))));
        }
        (double[,] coefficientsMatrix, double[] targets) = DampedObjective(jacobian.Objective, point.Residuals, damping);
        return SolveQuadratic(work, coefficientsMatrix, targets, equalities, bounds, normal) ?? normal;
    }

    private static double[]? RestorationStep(Work work, Point point, Jacobians jacobian, List<LinearRow> bounds, double damping)
    {
        var equalities = Rows(jacobian.Equalities, point.Equalities.Length, row => point.Equalities[row]);
        var active = new List<LinearRow>(equalities);
        for (int row = 0; row < point.Inequalities.Length; row++)
            if (point.Inequalities[row] > 0) active.Add(new(GetRow(jacobian.Inequalities, row), point.Inequalities[row]));

        int n = work.Problem.Variables.Count;
        if (active.Count == 0) return new double[n];
        var coefficients = new double[active.Count, n];
        var residuals = new double[active.Count];
        for (int row = 0; row < active.Count; row++)
        {
            residuals[row] = active[row].Target;
            for (int column = 0; column < n; column++) coefficients[row, column] = active[row].Coefficients[column];
        }
        (double[,] scaled, double[] targets) = DampedObjective(coefficients, residuals, damping);
        return SolveQuadratic(work, scaled, targets, [], bounds, new double[n]);
    }

    private static bool IsStationary(Work work, Point point, Jacobians jacobian)
    {
        int n = point.Variables.Length;
        // Project the negative objective gradient onto the active tangent cone. Its
        // infinity norm is an independent first-order test, unaffected by damping or trust radius.
        double[] gradient = new double[n];
        var identity = new double[n, n];
        for (int column = 0; column < n; column++)
        {
            identity[column, column] = 1;
            for (int row = 0; row < point.Residuals.Length; row++)
                gradient[column] -= jacobian.Objective[row, column] * point.Residuals[row];
        }
        LinearRow[] equalities = Rows(jacobian.Equalities, point.Equalities.Length, _ => 0);
        List<LinearRow> active = ParameterBounds(work.Problem, point.Variables, work.Options.StepTolerance, true);
        for (int row = 0; row < point.Inequalities.Length; row++)
            if (point.Inequalities[row] >= -work.Options.ConstraintTolerance) active.Add(new(GetRow(jacobian.Inequalities, row), 0));

        double[]? projection = SolveQuadratic(work, identity, gradient, equalities, active, new double[n]);
        return projection != null && MaxAbs(projection) <= work.Options.GradientTolerance;
    }

    private static double[]? SolveQuadratic(Work work, double[,] objective, double[] targets,
        IReadOnlyList<LinearRow> equalities, IReadOnlyList<LinearRow> inequalities, double[] feasible)
    {
        var active = new List<int>();
        int n = objective.GetLength(1);
        for (int iteration = 0; iteration < work.Options.MaximumSubproblemIterations; iteration++)
        {
            work.CancellationToken.ThrowIfCancellationRequested();
            var equations = new List<LinearEquation>(equalities.Count + active.Count);
            foreach (LinearRow equality in equalities) equations.Add(new(equality.Coefficients, equality.Target));
            foreach (int index in active)
                equations.Add(new(inequalities[index].Coefficients, inequalities[index].Target));

            double[]? optimum = ConstrainedLeastSquares.Solve(objective, targets, equations, null, 1e-11,
                1e-12, false, work.CancellationToken).Values;
            if (optimum == null) return null;
            int blocking = -1;
            double fraction = 1;
            for (int row = 0; row < inequalities.Count; row++)
            {
                if (active.Contains(row)) continue;
                LinearRow constraint = inequalities[row];
                double target = constraint.Target;
                double end = Dot(constraint.Coefficients, optimum);
                if (end <= target + 1e-12 * Math.Max(1, Math.Abs(target))) continue;
                double start = Dot(constraint.Coefficients, feasible);
                double candidate = Math.Clamp((target - start) / (end - start), 0, 1);
                if (candidate < fraction)
                {
                    fraction = candidate;
                    blocking = row;
                }
            }

            if (blocking >= 0)
            {
                var reached = new double[n];
                for (int column = 0; column < n; column++)
                    reached[column] = feasible[column] + fraction * (optimum[column] - feasible[column]);
                feasible = reached;
                active.Add(blocking);
                continue;
            }
            if (active.Count == 0) return optimum;
            int release = FindNegativeMultiplier(objective, targets, equations, equalities.Count, optimum);
            if (release == -2) return null;
            if (release < 0) return optimum;
            feasible = optimum;
            active.RemoveAt(release - equalities.Count);
        }

        return null;
    }

    private static int FindNegativeMultiplier(double[,] objective, double[] targets, List<LinearEquation> equations,
        int equalityCount, double[] optimum)
    {
        int n = optimum.Length;
        var transpose = new double[n, equations.Count];
        var negativeGradient = new double[n];
        for (int column = 0; column < n; column++)
        {
            for (int index = 0; index < equations.Count; index++) transpose[column, index] = equations[index].Row[column];
        }
        for (int row = 0; row < targets.Length; row++)
        {
            double residual = RowDot(objective, row, optimum) - targets[row];
            for (int column = 0; column < n; column++) negativeGradient[column] -= objective[row, column] * residual;
        }
        double[][]? fit = ConstrainedLeastSquares.SolveUnconstrained(transpose, [negativeGradient]);
        if (fit == null) return -2;
        double mostNegative = -1e-11;
        int release = -1;
        for (int i = equalityCount; i < equations.Count; i++)
        {
            if (fit[0][i] < mostNegative)
            {
                mostNegative = fit[0][i];
                release = i;
            }
        }
        return release;
    }

    private static (double[,] Matrix, double[] Targets) DampedObjective(double[,] jacobian, double[] residual, double damping)
    {
        int n = jacobian.GetLength(1);
        var matrix = new double[residual.Length + n, n];
        var targets = new double[residual.Length + n];
        for (int row = 0; row < residual.Length; row++)
        {
            targets[row] = -residual[row];
            for (int column = 0; column < n; column++) matrix[row, column] = jacobian[row, column];
        }
        for (int column = 0; column < n; column++) matrix[residual.Length + column, column] = Math.Sqrt(damping);
        return (matrix, targets);
    }

    private static List<LinearRow> ParameterBounds(NonlinearOptimizationProblem problem, double[] parameters, double radius,
        bool tangentCone)
    {
        var bounds = new List<LinearRow>();
        for (int i = 0; i < parameters.Length; i++)
        {
            OptimizationVariable variable = problem.Variables[i];
            double positive = (variable.UpperBound - parameters[i]) / variable.Scale;
            double negative = (parameters[i] - variable.LowerBound) / variable.Scale;
            if (!tangentCone || positive <= radius)
            {
                var row = new double[parameters.Length];
                row[i] = 1;
                bounds.Add(new(row, tangentCone ? 0 : Math.Min(radius, positive)));
            }
            if (!tangentCone || negative <= radius)
            {
                var row = new double[parameters.Length];
                row[i] = -1;
                bounds.Add(new(row, tangentCone ? 0 : Math.Min(radius, negative)));
            }
        }
        return bounds;
    }

    private static double[] StepPoint(NonlinearOptimizationProblem problem, double[] current, double[] step)
    {
        var result = new double[current.Length];
        for (int i = 0; i < current.Length; i++)
        {
            OptimizationVariable variable = problem.Variables[i];
            result[i] = Math.Clamp(Math.FusedMultiplyAdd(step[i], variable.Scale, current[i]), variable.LowerBound, variable.UpperBound);
        }
        return result;
    }

    private static double ImprovementRatio(Work work, Point current, Point trial, Jacobians jacobian, double[] step, bool feasible)
    {
        double modeledViolation = 0;
        for (int row = 0; row < current.Equalities.Length; row++)
            modeledViolation = Math.Max(modeledViolation, Math.Abs(current.Equalities[row] + RowDot(jacobian.Equalities, row, step)));
        for (int row = 0; row < current.Inequalities.Length; row++)
            modeledViolation = Math.Max(modeledViolation, current.Inequalities[row] + RowDot(jacobian.Inequalities, row, step));
        double predicted;
        double actual;
        if (feasible)
        {
            double model = 0;
            for (int row = 0; row < current.Residuals.Length; row++)
            {
                double residual = current.Residuals[row] + RowDot(jacobian.Objective, row, step);
                model += 0.5 * residual * residual;
            }
            double penalty = Math.Max(10, current.Objective);
            predicted = (current.Objective - model) + penalty * (current.Violation - modeledViolation);
            actual = (current.Objective - trial.Objective) + penalty * (current.Violation - trial.Violation);
        }
        else
        {
            predicted = current.Violation - modeledViolation;
            actual = current.Violation - trial.Violation;
        }
        return predicted > 0 && actual > 0 ? actual / predicted : -1;
    }

    private static double RepairTolerance(Work work) => 0.001 * work.Options.ConstraintTolerance;

    private static LinearRow[] Rows(double[,] matrix, int count, Func<int, double> target)
    {
        var rows = new LinearRow[count];
        for (int row = 0; row < count; row++) rows[row] = new(GetRow(matrix, row), target(row));
        return rows;
    }

    private static double[] GetRow(double[,] matrix, int row)
    {
        var result = new double[matrix.GetLength(1)];
        for (int column = 0; column < result.Length; column++) result[column] = matrix[row, column];
        return result;
    }

    private static double RowDot(double[,] matrix, int row, double[] values)
    {
        double result = 0;
        for (int column = 0; column < values.Length; column++) result += matrix[row, column] * values[column];
        return result;
    }

    private static double Dot(double[] row, double[] values)
    {
        double result = 0;
        for (int column = 0; column < values.Length; column++) result += row[column] * values[column];
        return result;
    }

    private static double MaxAbs(double[] values)
    {
        double max = 0;
        foreach (double value in values) max = Math.Max(max, Math.Abs(value));
        return max;
    }

    private sealed class EvaluationBudgetException : Exception;
    private sealed record Point(double[] Variables, double[] Residuals, double[] Equalities, double[] Inequalities,
        double Objective, double Violation);
    private sealed record Jacobians(double[,] Objective, double[,] Equalities, double[,] Inequalities);
    private readonly record struct LinearRow(double[] Coefficients, double Target);
}
