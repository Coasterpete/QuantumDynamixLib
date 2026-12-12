using System;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class NumericalOptimizerTests
{
    [TestMethod]
    public void RepeatedAnalyticalJacobianRejectsAnUnwrittenEntry()
    {
        const int residualCount = 65;
        int jacobians = 0;
        var problem = new NonlinearOptimizationProblem([new(1, -4, 4)], residualCount, 0, 0,
            (variables, residuals, _, _) =>
            {
                residuals.Fill(variables[0] - 2);
                return true;
            },
            (_, objective, _, _) =>
            {
                jacobians++;
                (jacobians == 1 ? objective : objective[..^1]).Fill(1);
                return true;
            });
        var result = NonlinearOptimizer.Minimize(problem, [[0]]);
        Assert.AreEqual(2, jacobians);
        Assert.AreEqual(NonlinearOptimizationStatus.NumericalFailure, result.Status);
    }

    [TestMethod]
    public void LevenbergMarquardtFindsAnActiveBoundAtDifferentParameterScales()
    {
        var problem = new NonlinearOptimizationProblem([new(1, -2, 2), new(0.01, 0, 10)], 2, 0, 0,
            (x, r, _, _) =>
            {
                r[0] = x[0] - 3;
                r[1] = x[1] * x[1] - 4;
                return true;
            });
        NonlinearOptimizationResult result = NonlinearOptimizer.Minimize(problem, [[-1, 1]]);
        Assert.AreEqual(NonlinearOptimizationStatus.Converged, result.Status);
        Assert.IsTrue(result.IsFeasible);
        Assert.IsNotNull(result.Variables);
        Assert.AreEqual(2, result.Variables[0], 1e-9);
        Assert.AreEqual(2, result.Variables[1], 1e-7);
        Assert.AreEqual(0.5, result.Objective, 1e-12);
    }

    [TestMethod]
    public void SqpRestoresAndVerifiesAnEqualityAndActiveInequality()
    {
        var problem = new NonlinearOptimizationProblem([new(1, -4, 4), new(1, -4, 4)], 2, 1, 1,
            (x, r, equalities, inequalities) =>
            {
                r[0] = x[0] - 3;
                r[1] = x[1] - 2;
                equalities[0] = x[0] + x[1] - 1;
                inequalities[0] = x[0] - 0.25;
                return true;
            },
            (_, objective, equality, inequality) =>
            {
                objective[0] = objective[3] = 1;
                objective[1] = objective[2] = 0;
                equality[0] = equality[1] = 1;
                inequality[0] = 1;
                inequality[1] = 0;
                return true;
            });
        NonlinearOptimizationResult result = NonlinearOptimizer.Minimize(problem, [[2, 2]]);
        Assert.AreEqual(NonlinearOptimizationStatus.Converged, result.Status);
        Assert.IsTrue(result.IsFeasible);
        Assert.IsNotNull(result.Variables);
        Assert.IsNotNull(result.InequalityResiduals);
        Assert.IsNotNull(result.EqualityResiduals);
        Assert.AreEqual(0.25, result.Variables[0], 1e-8);
        Assert.AreEqual(0.75, result.Variables[1], 1e-8);
        Assert.IsTrue(result.MaximumConstraintViolation <= 1e-8);
        Assert.AreEqual(result.Variables[0] + result.Variables[1] - 1, result.EqualityResiduals[0]);
        Assert.AreEqual(result.Variables[0] - 0.25, result.InequalityResiduals[0]);
    }

    [TestMethod]
    public void SqpConvergesOnANonlinearCircleConstraint()
    {
        var problem = new NonlinearOptimizationProblem([new(1, -4, 4), new(1, -4, 4)], 2, 1, 0,
            (x, r, equalities, _) =>
            {
                r[0] = x[0] - 2;
                r[1] = x[1] - 0.5;
                equalities[0] = x[0] * x[0] + x[1] * x[1] - 1;
                return true;
            });
        NonlinearOptimizationResult result = NonlinearOptimizer.Minimize(problem, [[0.6, 0.8]]);
        Assert.IsNotNull(result.Variables);
        Assert.IsTrue(result.IsFeasible);
        Assert.AreEqual(NonlinearOptimizationStatus.Converged, result.Status,
            $"Candidate ({result.Variables[0]:G17}, {result.Variables[1]:G17}), violation {result.MaximumConstraintViolation:G17}");
        Assert.AreEqual(2 / System.Math.Sqrt(4.25), result.Variables[0], 1e-7);
        Assert.AreEqual(0.5 / System.Math.Sqrt(4.25), result.Variables[1], 1e-7);
    }

    [TestMethod]
    public void LocalRestorationFailureAndExhaustedWorkDoNotEstablishFeasibility()
    {
        var problem = new NonlinearOptimizationProblem([new(1, -3, 3)], 1, 1, 0,
            (x, r, equalities, _) =>
            {
                r[0] = x[0] - 1;
                equalities[0] = x[0] * x[0] + 1;
                return true;
            });
        NonlinearOptimizationResult stalled = NonlinearOptimizer.Minimize(problem, [[0]]);
        Assert.AreEqual(NonlinearOptimizationStatus.Stalled, stalled.Status);
        Assert.IsFalse(stalled.IsFeasible);
        Assert.AreEqual(1, stalled.MaximumConstraintViolation);
        NonlinearOptimizationResult budget = NonlinearOptimizer.Minimize(problem, [[0]], new() { MaximumEvaluations = 2 });
        Assert.AreEqual(NonlinearOptimizationStatus.EvaluationLimit, budget.Status);
        Assert.AreEqual(2, budget.Evaluations);
        Assert.IsFalse(budget.IsFeasible);
        Assert.AreEqual(NonlinearOptimizationStatus.Cancelled,
            NonlinearOptimizer.Minimize(problem, [[0]], cancellationToken: new CancellationToken(true)).Status);
    }

    [TestMethod]
    public void MultistartSelectsTheBetterLocalSolutionInAStableOrder()
    {
        var problem = new NonlinearOptimizationProblem([new(1, -3, 3)], 2, 0, 0,
            (x, r, _, _) =>
            {
                r[0] = x[0] * x[0] - 1;
                r[1] = 0.1 * (x[0] - 1);
                return true;
            });
        NonlinearOptimizationResult left = NonlinearOptimizer.Minimize(problem, [[-2]]);
        Assert.IsTrue(left.Objective > 1e-3);
        NonlinearOptimizationResult result = NonlinearOptimizer.Minimize(problem, [[-2], [2]]);
        Assert.AreEqual(NonlinearOptimizationStatus.Converged, result.Status);
        Assert.IsTrue(result.IsFeasible);
        Assert.IsNotNull(result.Variables);
        Assert.AreEqual(1, result.Variables[0], 1e-8);
        NonlinearOptimizationResult replay = NonlinearOptimizer.Minimize(problem, [[-2], [2]]);
        Assert.AreEqual(result.Variables[0], replay.Variables![0]);
        Assert.AreEqual(result.Evaluations, replay.Evaluations);
    }
}
