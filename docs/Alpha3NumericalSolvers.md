# Alpha 3 numerical solvers

Reference `QuantumDynamix.Mathematics.dll` to use the managed FP64 linear and nonlinear solvers from a .NET 10 application. The solver inputs carry the caller's units. For mixed-unit equations, choose explicit scales before solving and report physical residuals against separate engineering tolerances afterward.

## Linear systems

`LinearSolvers.SolveSquare` performs row scaling and partial-pivoted LU. `SolvePositiveDefinite` requires mirrored symmetric entries and uses diagonally scaled Cholesky. Both report the infinity-norm backward error

\[
\eta = \frac{\|A x-b\|_\infty}{\|A\|_\infty\|x\|_\infty+\|b\|_\infty}.
\]

An exact zero residual with zero denominator has error zero. A small error means a small perturbation can explain the result. The reciprocal condition estimate indicates how that perturbation may amplify in the answer. The default dense estimate solves once per inverse column with the already computed factors. Set `EstimateCondition = false` to skip these solves when the workload already establishes conditioning. Dense storage is quadratic and factorization takes cubic work.

`SolveLeastSquares` minimizes the Euclidean equation residual by pivoted Householder QR. Optional equality rows are factored separately. A particular solution satisfies those rows, then QR solves for a correction in their null space. The result reports objective residual, numerical rank, and agreement with the original equality rows. Its reciprocal condition estimate describes the reduced triangular factor. Numerical rank uses a relative pivot threshold, so poorly scaled equations and parameters can give ambiguous rank decisions. The result requires a resolved unique solution on the feasible null space.

`SparseMatrix.Create` copies zero-based contributions into compressed-row storage. It sums duplicates in a fixed order, and requires callers to supply both halves of symmetric entries. To ensure symmetry in assembled stiffness matrices, compute each off-diagonal contribution once and mirror its value. `Multiply` takes a caller-owned output buffer. `SolveConjugateGradient` assumes a positive-definite matrix, uses diagonal preconditioning, and evaluates the true residual of the returned candidate. An observed nonpositive search curvature yields a failure. Success establishes the reported residual for the supplied right-hand side. Rank and global positive definiteness require separate evidence. Each PCG iteration has work proportional to the stored entries plus the row count. The independent iteration budget and cancellation cover long solves.

The example solves the same system by dense Cholesky and sparse PCG. The equations are `4x - y = 9` and `-x + 3y = -5`, giving `x = 2` and `y = -1`.

```csharp
using System;
using QuantumDynamix.Mathematics;

double[,] coefficients = { { 4, -1 }, { -1, 3 } };
double[] targets = [9, -5];
LinearSolveResult dense = LinearSolvers.SolvePositiveDefinite(coefficients, targets);
var sparse = SparseMatrix.Create(2, 2, new SparseMatrixEntry[]
{
    new(0, 0, 4), new(0, 1, -1), new(1, 0, -1), new(1, 1, 3)
});
LinearSolveResult iterative = LinearSolvers.SolveConjugateGradient(sparse, targets);
foreach (LinearSolveResult result in new[] { dense, iterative })
{
    if (result.Status == LinearSolveStatus.Success && result.Solution is { } x)
        Console.WriteLine($"({x[0]:F3}, {x[1]:F3}), backward error {result.BackwardError:E3}");
    else
        Console.WriteLine(result.Status);
}
```

## Bounded and constrained optimization

`NonlinearOptimizer.Minimize` accepts a model with objective residuals `r`, hard equality residuals `c = 0`, and hard inequality residuals `h <= 0`. Use `OptimizationVariable.Scale` to express the physical change corresponding to one unit of solver step. Bounds apply to the original variables. Supply an analytical Jacobian when the model has one. Otherwise the solver estimates derivatives from representable points, using both sides when available and one side at a bound or when the opposite point is outside the model domain.

For bound-only least squares, each damped Levenberg–Marquardt subproblem minimizes the linearized objective within a box trust region. For nonlinear hard constraints, trust-region SQP adds linearized hard rows, uses bounded feasibility restoration, and adjusts a trial for curvature of active constraints. The active-set subsolver uses the same QR machinery as dense least squares. Convergence requires feasibility and a small projected objective gradient, checked independently of the damping and trust radius. The ordered multi-start process uses a common evaluation budget and repeats the original model evaluation at the selected candidate. Feasibility applies to the resulting original residuals and the caller's scale. A track adapter can additionally require independent continuous geometry bounds before accepting a candidate.

```csharp
using System;
using QuantumDynamix.Mathematics;

var problem = new NonlinearOptimizationProblem([new(1, 0, 4)], 1, 0, 1,
    (x, residuals, _, inequalities) =>
    {
        residuals[0] = x[0] - 3;
        inequalities[0] = x[0] - 2;
        return true;
    });
NonlinearOptimizationResult result = NonlinearOptimizer.Minimize(problem, [[0.5], [3.5]]);
if (result.IsFeasible && result.Variables is { } parameters)
    Console.WriteLine($"{result.Status}, value {parameters[0]:F3}, violation {result.MaximumConstraintViolation:E3}");
```

The optimum is `2` because the objective prefers `3` and the hard bound is `x <= 2`. The output exposes feasibility separately from termination. A stalled local solve can return a candidate for inspection or a residual showing that feasibility remains unresolved. The caller owns acceptance and application of the candidate.
