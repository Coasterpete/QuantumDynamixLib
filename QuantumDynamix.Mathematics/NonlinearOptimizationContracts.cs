namespace QuantumDynamix.Mathematics;

/// <summary>Evaluates the original model at one parameter vector.</summary>
/// <param name="variables">Parameter values in the caller's units.</param>
/// <param name="residuals">Objective residuals. Apply any desired scale and weighting here.</param>
/// <param name="equalities">Hard equality residuals with a target of zero.</param>
/// <param name="inequalities">Hard inequality residuals. Allowed values are at most zero.</param>
/// <returns>True when the point is in the model domain and all outputs were supplied.</returns>
/// <remarks>Provide stable outputs for the same parameter values. The passed spans live only for the call.</remarks>
public delegate bool OptimizationFunction(ReadOnlySpan<double> variables, Span<double> residuals,
    Span<double> equalities, Span<double> inequalities);

/// <summary>Optional analytical derivatives of the original model.</summary>
/// <param name="variables">Parameter values in the caller's units.</param>
/// <param name="residualJacobian">Row-major objective derivatives with respect to the unscaled parameters.</param>
/// <param name="equalityJacobian">Row-major derivatives of the hard equality residuals.</param>
/// <param name="inequalityJacobian">Row-major derivatives of the hard inequality residuals.</param>
/// <returns>True when derivatives were supplied. False requests numerical differentiation.</returns>
public delegate bool OptimizationJacobian(ReadOnlySpan<double> variables, Span<double> residualJacobian,
    Span<double> equalityJacobian, Span<double> inequalityJacobian);

/// <summary>Scale and inclusive box bounds for one parameter.</summary>
/// <param name="Scale">Finite positive physical parameter increment corresponding to unit solver displacement.</param>
/// <param name="LowerBound">Lower bound or negative infinity.</param>
/// <param name="UpperBound">Upper bound or positive infinity. Equal endpoints fix the parameter.</param>
public readonly record struct OptimizationVariable(double Scale, double LowerBound, double UpperBound);

/// <summary>Immutable dimensions, bounds and callbacks for a nonlinear least-squares problem.</summary>
public sealed class NonlinearOptimizationProblem
{
    /// <summary>Parameters in the evaluation order.</summary>
    public IReadOnlyList<OptimizationVariable> Variables { get; }
    /// <summary>Number of weighted objective residuals.</summary>
    public int ResidualCount { get; }
    /// <summary>Number of hard equality residuals.</summary>
    public int EqualityCount { get; }
    /// <summary>Number of hard inequality residuals.</summary>
    public int InequalityCount { get; }
    /// <summary>Original model evaluation.</summary>
    public OptimizationFunction Evaluate { get; }
    /// <summary>Optional original model Jacobian.</summary>
    public OptimizationJacobian? Differentiate { get; }

    /// <summary>Creates a problem with caller-chosen residual scales and parameter bounds.</summary>
    /// <param name="variables">At least one variable. The sequence is copied.</param>
    /// <param name="residualCount">Positive objective residual count.</param>
    /// <param name="equalityCount">Nonnegative equality count.</param>
    /// <param name="inequalityCount">Nonnegative inequality count.</param>
    /// <param name="evaluate">Original model callback.</param>
    /// <param name="differentiate">Optional analytical Jacobian callback.</param>
    public NonlinearOptimizationProblem(IEnumerable<OptimizationVariable> variables, int residualCount, int equalityCount,
        int inequalityCount, OptimizationFunction evaluate, OptimizationJacobian? differentiate = null)
    {
        ArgumentNullException.ThrowIfNull(variables);
        ArgumentNullException.ThrowIfNull(evaluate);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(residualCount);
        ArgumentOutOfRangeException.ThrowIfNegative(equalityCount);
        ArgumentOutOfRangeException.ThrowIfNegative(inequalityCount);
        var parameters = variables.ToArray();
        if (parameters.Length == 0) throw new ArgumentException("At least one variable is required.", nameof(variables));
        foreach (OptimizationVariable parameter in parameters)
        {
            if (!double.IsFinite(parameter.Scale) || parameter.Scale <= 0 || double.IsNaN(parameter.LowerBound) ||
                double.IsNaN(parameter.UpperBound) || double.IsPositiveInfinity(parameter.LowerBound) ||
                double.IsNegativeInfinity(parameter.UpperBound) || parameter.LowerBound > parameter.UpperBound)
                throw new ArgumentException("Variable scales must be finite and positive, with ordered valid bounds.", nameof(variables));
        }
        Variables = Array.AsReadOnly(parameters);
        ResidualCount = residualCount;
        EqualityCount = equalityCount;
        InequalityCount = inequalityCount;
        Evaluate = evaluate;
        Differentiate = differentiate;
    }
}

/// <summary>Numerical controls with a shared evaluation budget across starting points.</summary>
public sealed class NonlinearOptimizationOptions
{
    /// <summary>Absolute tolerance for the supplied hard residuals, in their caller-defined scale.</summary>
    public double ConstraintTolerance { get; init; } = 1e-8;
    /// <summary>Absolute first-order stationarity tolerance in the scaled variable space.</summary>
    public double GradientTolerance { get; init; } = 1e-8;
    /// <summary>Smallest allowed trust radius in scaled variable units.</summary>
    public double StepTolerance { get; init; } = 1e-10;
    /// <summary>Relative numerical difference increment, with one-sided fallback near bounds and invalid sites.</summary>
    public double RelativeDifferenceStep { get; init; } = 6e-6;
    /// <summary>Initial box trust radius in scaled variable units.</summary>
    public double InitialTrustRadius { get; init; } = 1;
    /// <summary>Iteration limit per starting point.</summary>
    public int MaximumIterations { get; init; } = 100;
    /// <summary>Total model and Jacobian evaluation limit across starts, including verification.</summary>
    public int MaximumEvaluations { get; init; } = 10_000;
    /// <summary>Iteration limit for each linearized quadratic subproblem.</summary>
    public int MaximumSubproblemIterations { get; init; } = 100;

    internal void Validate()
    {
        RequirePositive(ConstraintTolerance, nameof(ConstraintTolerance));
        RequirePositive(GradientTolerance, nameof(GradientTolerance));
        RequirePositive(StepTolerance, nameof(StepTolerance));
        RequirePositive(RelativeDifferenceStep, nameof(RelativeDifferenceStep));
        RequirePositive(InitialTrustRadius, nameof(InitialTrustRadius));
        if (RelativeDifferenceStep >= 1 || InitialTrustRadius < StepTolerance)
            throw new ArgumentException("The difference step must be below one and the initial trust radius must cover the minimum step.");
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(MaximumIterations);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(MaximumEvaluations);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(MaximumSubproblemIterations);
    }

    private static void RequirePositive(double value, string name)
    {
        if (!double.IsFinite(value) || value <= 0) throw new ArgumentOutOfRangeException(name);
    }
}

/// <summary>Termination of a local nonlinear optimization or deterministic sequence of local starts.</summary>
public enum NonlinearOptimizationStatus
{
    /// <summary>A feasible point meets the local stationarity test.</summary>
    Converged,
    /// <summary>The trust radius reached its minimum without a certified local stationary point.</summary>
    Stalled,
    /// <summary>The local iteration limit was reached.</summary>
    IterationLimit,
    /// <summary>The shared evaluation budget was exhausted.</summary>
    EvaluationLimit,
    /// <summary>No starting point yielded finite model values.</summary>
    InvalidModelDomain,
    /// <summary>A finite arithmetic or derivative model could not be established.</summary>
    NumericalFailure,
    /// <summary>Cancellation was observed.</summary>
    Cancelled
}

/// <summary>Immutable optimization report with an independently re-evaluated candidate when available.</summary>
/// <remarks>Feasibility applies to the supplied residual callbacks and tolerances at the reported point.</remarks>
public sealed class NonlinearOptimizationResult
{
    /// <summary>Termination reason.</summary>
    public NonlinearOptimizationStatus Status { get; }
    /// <summary>Candidate parameters in their original units.</summary>
    public IReadOnlyList<double>? Variables { get; }
    /// <summary>True when a fresh evaluation passes all original hard residuals and bounds.</summary>
    public bool IsFeasible { get; }
    /// <summary>One half the sum of squared objective residuals, or infinity when unavailable.</summary>
    public double Objective { get; }
    /// <summary>Maximum supplied hard constraint violation, or infinity when unavailable.</summary>
    public double MaximumConstraintViolation { get; }
    /// <summary>Fresh equality residuals in callback order when a candidate is available.</summary>
    public IReadOnlyList<double>? EqualityResiduals { get; }
    /// <summary>Fresh inequality residuals in callback order when a candidate is available.</summary>
    public IReadOnlyList<double>? InequalityResiduals { get; }
    /// <summary>Number of model and analytical Jacobian calls across starts.</summary>
    public int Evaluations { get; }
    /// <summary>Number of attempted local iterations across starts.</summary>
    public int Iterations { get; }

    internal NonlinearOptimizationResult(NonlinearOptimizationStatus status, double[]? variables, bool feasible, double objective,
        double violation, double[]? equalityResiduals, double[]? inequalityResiduals, int evaluations, int iterations)
    {
        Status = status;
        Variables = variables == null ? null : Array.AsReadOnly(variables);
        IsFeasible = feasible;
        Objective = objective;
        MaximumConstraintViolation = violation;
        EqualityResiduals = equalityResiduals == null ? null : Array.AsReadOnly(equalityResiduals);
        InequalityResiduals = inequalityResiduals == null ? null : Array.AsReadOnly(inequalityResiduals);
        Evaluations = evaluations;
        Iterations = iterations;
    }
}
