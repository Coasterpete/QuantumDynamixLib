namespace QuantumDynamix.Mathematics;

public static partial class NonlinearOptimizer
{
    private sealed class Work(NonlinearOptimizationProblem problem, NonlinearOptimizationOptions options,
        CancellationToken cancellationToken)
    {
        internal NonlinearOptimizationProblem Problem { get; } = problem;
        internal NonlinearOptimizationOptions Options { get; } = options;
        internal CancellationToken CancellationToken { get; } = cancellationToken;
        internal Point? Best { get; private set; }
        internal NonlinearOptimizationStatus BestStatus { get; private set; }
        internal int Iterations { get; set; }
        private int evaluations;
        private double[]? objectiveBuffer, equalityBuffer, inequalityBuffer;
        // SolveLocal consumes a Jacobian before requesting its successor.
        // Each solve owns this scratch, including across multiple starting points.
        private Jacobians? workspace;

        internal NonlinearOptimizationResult Report(NonlinearOptimizationStatus status, Point? point) =>
            new(status, point?.Variables, point != null && IsFeasible(point), point?.Objective ?? double.PositiveInfinity,
                point?.Violation ?? double.PositiveInfinity, point?.Equalities, point?.Inequalities, evaluations, Iterations);

        internal bool IsFeasible(Point point) => point.Violation <= Options.ConstraintTolerance;

        internal void Consider(Point point, NonlinearOptimizationStatus status)
        {
            if (Best == null || ReferenceEquals(Best, point) || Better(point, status))
            {
                Best = point;
                BestStatus = status;
            }
        }

        private bool Better(Point point, NonlinearOptimizationStatus status)
        {
            bool feasible = IsFeasible(point);
            bool incumbentFeasible = IsFeasible(Best!);
            if (feasible != incumbentFeasible) return feasible;
            if (!feasible && point.Violation != Best!.Violation) return point.Violation < Best.Violation;
            double merit = point.Objective + Math.Max(10, point.Objective) * point.Violation;
            double incumbentMerit = Best!.Objective + Math.Max(10, Best.Objective) * Best.Violation;
            if (merit != incumbentMerit) return merit < incumbentMerit;
            return status == NonlinearOptimizationStatus.Converged && BestStatus != status;
        }

        internal void CheckStart(double[] parameters)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            if (parameters.Length != Problem.Variables.Count)
                throw new ArgumentException("Starting points must match the number of variables.", nameof(parameters));
            for (int i = 0; i < parameters.Length; i++)
            {
                OptimizationVariable variable = Problem.Variables[i];
                if (!double.IsFinite(parameters[i]) || parameters[i] < variable.LowerBound || parameters[i] > variable.UpperBound)
                    throw new ArgumentException("Starting points must be finite and satisfy their bounds.", nameof(parameters));
            }
        }

        internal Point? Evaluate(double[] variables, bool verify = false)
        {
            Charge(verify);
            foreach (double parameter in variables)
                if (!double.IsFinite(parameter)) throw new ArithmeticException("Trial parameter is not representable.");
            var residuals = Uninitialized(Problem.ResidualCount);
            var equalities = Uninitialized(Problem.EqualityCount);
            var inequalities = Uninitialized(Problem.InequalityCount);
            if (!Problem.Evaluate(variables, residuals, equalities, inequalities)) return null;
            CheckFinite(residuals);
            CheckFinite(equalities);
            CheckFinite(inequalities);
            double norm = ConstrainedLeastSquares.Norm(residuals);
            double objective = (0.5 * norm) * norm;
            if (!double.IsFinite(objective)) throw new ArithmeticException("The squared norm of objective residuals is not representable.");
            double violation = MaxAbs(equalities);
            foreach (double inequality in inequalities) violation = Math.Max(violation, inequality);
            for (int i = 0; i < variables.Length; i++)
            {
                OptimizationVariable variable = Problem.Variables[i];
                violation = Math.Max(violation, Math.Max(variable.LowerBound - variables[i], variables[i] - variable.UpperBound));
            }
            return new(variables, residuals, equalities, inequalities, objective, violation);
        }

        internal Jacobians? Jacobian(Point point)
        {
            int n = point.Variables.Length;
            workspace ??= new(new double[Problem.ResidualCount, n], new double[Problem.EqualityCount, n],
                new double[Problem.InequalityCount, n]);
            var (objective, equalities, inequalities) = workspace;
            if (Problem.Differentiate != null)
            {
                Charge(false);
                const int stackLimit = 64;
                int objectiveLength = checked(Problem.ResidualCount * n);
                int equalityLength = checked(Problem.EqualityCount * n);
                int inequalityLength = checked(Problem.InequalityCount * n);
                Span<double> objectiveFlat = objectiveLength <= stackLimit ? stackalloc double[objectiveLength]
                    : (objectiveBuffer ??= new double[objectiveLength]);
                Span<double> equalityFlat = equalityLength <= stackLimit ? stackalloc double[equalityLength]
                    : (equalityBuffer ??= new double[equalityLength]);
                Span<double> inequalityFlat = inequalityLength <= stackLimit ? stackalloc double[inequalityLength]
                    : (inequalityBuffer ??= new double[inequalityLength]);
                // A callback must supply every entry on every successful evaluation.
                objectiveFlat.Fill(double.NaN);
                equalityFlat.Fill(double.NaN);
                inequalityFlat.Fill(double.NaN);
                if (Problem.Differentiate(point.Variables, objectiveFlat, equalityFlat, inequalityFlat))
                {
                    CopyScaledJacobian(objectiveFlat, objective);
                    CopyScaledJacobian(equalityFlat, equalities);
                    CopyScaledJacobian(inequalityFlat, inequalities);
                    return workspace;
                }
            }

            // A previous analytical callback may have populated fixed columns.
            Array.Clear(objective);
            Array.Clear(equalities);
            Array.Clear(inequalities);
            for (int column = 0; column < n; column++)
            {
                OptimizationVariable variable = Problem.Variables[column];
                if (variable.UpperBound == variable.LowerBound) continue;
                double value = point.Variables[column];
                double increment = Options.RelativeDifferenceStep * Math.Max(Math.Abs(value), variable.Scale);
                double above = Math.Min(variable.UpperBound, value + increment);
                double below = Math.Max(variable.LowerBound, value - increment);
                if (above == value && variable.UpperBound > value) above = Math.BitIncrement(value);
                if (below == value && variable.LowerBound < value) below = Math.BitDecrement(value);
                Point? lower = double.IsFinite(below) && below < value ? At(point.Variables, column, below) : null;
                Point? upper = double.IsFinite(above) && above > value ? At(point.Variables, column, above) : null;
                if (lower == null && upper == null) return null;
                double lowerStep = lower != null ? (value - below) / variable.Scale : 0;
                double upperStep = upper != null ? (above - value) / variable.Scale : 0;
                if ((lower != null && !(lowerStep > 0 && double.IsFinite(lowerStep))) ||
                    (upper != null && !(upperStep > 0 && double.IsFinite(upperStep)))) return null;

                FillDifference(objective, column, point.Residuals, lower?.Residuals, upper?.Residuals, lowerStep, upperStep);
                FillDifference(equalities, column, point.Equalities, lower?.Equalities, upper?.Equalities, lowerStep, upperStep);
                FillDifference(inequalities, column, point.Inequalities, lower?.Inequalities, upper?.Inequalities, lowerStep, upperStep);
            }
            return workspace;
        }

        private void Charge(bool verify)
        {
            CancellationToken.ThrowIfCancellationRequested();
            int allowance = verify ? Options.MaximumEvaluations : Options.MaximumEvaluations - 1;
            if (evaluations >= allowance) throw new EvaluationBudgetException();
            evaluations++;
        }

        private Point? At(double[] variables, int column, double value)
        {
            var perturbed = (double[])variables.Clone();
            perturbed[column] = value;
            return Evaluate(perturbed);
        }

        private void CopyScaledJacobian(ReadOnlySpan<double> source, double[,] result)
        {
            int n = Problem.Variables.Count;
            for (int row = 0; row < result.GetLength(0); row++)
            {
                for (int column = 0; column < n; column++)
                {
                    double value = source[row * n + column] * Problem.Variables[column].Scale;
                    if (!double.IsFinite(value)) throw new ArithmeticException("An analytical scaled derivative is not representable.");
                    result[row, column] = value;
                }
            }
        }

        private static void FillDifference(double[,] result, int column, double[] current, double[]? lower, double[]? upper,
            double lowerStep, double upperStep)
        {
            for (int row = 0; row < current.Length; row++)
            {
                double d1 = lower == null ? 0 : (current[row] - lower[row]) / lowerStep;
                double d2 = upper == null ? 0 : (upper[row] - current[row]) / upperStep;
                double derivative = lower == null ? d2 : upper == null ? d1 :
                    (upperStep / (upperStep + lowerStep)) * d1 + (lowerStep / (upperStep + lowerStep)) * d2;
                if (!double.IsFinite(derivative)) throw new ArithmeticException("Numerical derivatives exceed the finite range.");
                result[row, column] = derivative;
            }
        }

        private static void CheckFinite(double[] values)
        {
            foreach (double value in values)
                if (!double.IsFinite(value)) throw new ArithmeticException("The model returned incomplete or nonfinite values.");
        }

        private static double[] Uninitialized(int count)
        {
            if (count == 0) { return Array.Empty<double>(); }
            var values = new double[count];
            Array.Fill(values, double.NaN);
            return values;
        }
    }
}
