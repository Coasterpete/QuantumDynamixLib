using System;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class NumericalLinearSolverTests
{
    [TestMethod]
    public void ScaledPivotingRetainsTheSolutionAcrossLargeEquationScales()
    {
        foreach (double scale in new[] { 1e-260, 1.0, 1e260 })
        {
            double[,] matrix = { { 0, 2 * scale }, { scale, 3 * scale } };
            LinearSolveResult result = LinearSolvers.SolveSquare(matrix, new[] { -4 * scale, -3 * scale });
            Assert.AreEqual(LinearSolveStatus.Success, result.Status);
            Assert.IsNotNull(result.Solution);
            Assert.AreEqual(3, result.Solution[0], 1e-14);
            Assert.AreEqual(-2, result.Solution[1], 1e-14);
            Assert.IsTrue(result.BackwardError <= 1e-12);
            // A has infinity norm 4, and inverse [ -1.5, 1; 0.5, 0 ] has norm 2.5.
            Assert.AreEqual(0.1, result.ReciprocalConditionEstimate!.Value, 1e-15);
        }
    }

    [TestMethod]
    public void RankConditionAndUnrepresentableOutcomesDiffer()
    {
        LinearSolveResult singular = LinearSolvers.SolveSquare(new double[,] { { 1, 2 }, { 2, 4 } }, new double[] { 3, 6 });
        Assert.AreEqual(LinearSolveStatus.RankDeficient, singular.Status);
        Assert.AreEqual(1, singular.Rank);
        Assert.IsNull(singular.Solution);

        LinearSolveResult ill = LinearSolvers.SolveSquare(new double[,] { { 1, 0 }, { 0, 2e-12 } }, new double[] { 1, 2e-12 });
        Assert.AreEqual(LinearSolveStatus.IllConditioned, ill.Status);
        Assert.IsTrue(ill.BackwardError <= 1e-12);
        Assert.AreEqual(2e-12, ill.ReciprocalConditionEstimate!.Value, 1e-25);

        LinearSolveResult overflow = LinearSolvers.SolveSquare(new double[,] { { 1e-310 } }, new[] { 1.0 });
        Assert.AreEqual(LinearSolveStatus.NonRepresentable, overflow.Status);
    }

    [TestMethod]
    public void LuAppliesLaterRowSwapsAfterEarlierRightHandSideElimination()
    {
        double[,] matrix = { { 0, 0, 1 }, { 2, 2, 1 }, { 1, 3, 1 } };
        LinearSolveResult result = LinearSolvers.SolveSquare(matrix, new double[] { 3, 5, 2 });
        Assert.AreEqual(LinearSolveStatus.Success, result.Status);
        Assert.IsNotNull(result.Solution);
        Assert.AreEqual(2, result.Solution[0], 1e-14);
        Assert.AreEqual(-1, result.Solution[1], 1e-14);
        Assert.AreEqual(3, result.Solution[2], 1e-14);
        Assert.IsTrue(result.BackwardError <= 1e-12);
    }

    [TestMethod]
    public void PositiveDefiniteSolveMatchesAnAnalyticalSystemAndRejectsNegativeCurvature()
    {
        var result = LinearSolvers.SolvePositiveDefinite(new double[,] { { 4, 2 }, { 2, 3 } }, new double[] { -2, -5 });
        Assert.AreEqual(LinearSolveStatus.Success, result.Status);
        Assert.IsNotNull(result.Solution);
        Assert.AreEqual(0.5, result.Solution[0], 1e-14);
        Assert.AreEqual(-2, result.Solution[1], 1e-14);
        Assert.IsTrue(result.BackwardError <= 1e-12);

        var indefinite = LinearSolvers.SolvePositiveDefinite(new double[,] { { 1, 2 }, { 2, 1 } }, new double[] { 1, 1 });
        Assert.AreEqual(LinearSolveStatus.NotPositiveDefinite, indefinite.Status);
    }

    [TestMethod]
    public void EqualityConstrainedLeastSquaresUsesOriginalConstraintAndDetectsConflict()
    {
        // Project (1, 2) orthogonally onto x + y = 1 to obtain (0, 1).
        double[,] identity = { { 1, 0 }, { 0, 1 } };
        var result = LinearSolvers.SolveLeastSquares(identity, new double[] { 1, 2 }, new double[,] { { 1, 1 } }, new double[] { 1 });
        Assert.AreEqual(LinearSolveStatus.Success, result.Status);
        Assert.IsNotNull(result.Solution);
        Assert.AreEqual(0, result.Solution[0], 1e-14);
        Assert.AreEqual(1, result.Solution[1], 1e-14);
        Assert.AreEqual(System.Math.Sqrt(2), result.LeastSquaresResidualNorm!.Value, 1e-14);
        Assert.IsTrue(result.EqualityResidual <= 1e-12);
        var impossible = LinearSolvers.SolveLeastSquares(identity, new double[] { 1, 2 },
            new double[,] { { 1, 1 }, { 2, 2 } }, new double[] { 1, 3 });
        Assert.AreEqual(LinearSolveStatus.Infeasible, impossible.Status);
        var unresolved = LinearSolvers.SolveLeastSquares(identity, new double[] { 1, 2 },
            new double[,] { { 1, 0 }, { 1, 1e-13 } }, new double[] { 1, 1.5 });
        Assert.AreEqual(LinearSolveStatus.IllConditioned, unresolved.Status,
            "A very small nonzero equality pivot permits an exact solution at high parameter magnitude.");
    }

    [TestMethod]
    public void SparseCanonicalAssemblyIsDeterministicAndPcgMatchesDenseReference()
    {
        SparseMatrixEntry[] entries =
        [
            new(0, 0, 1e16), new(0, 0, -1e16), new(0, 0, 4),
            new(0, 1, -1), new(1, 0, -1), new(1, 1, 4), new(1, 2, -1), new(2, 1, -1), new(2, 2, 3)
        ];
        SparseMatrix matrix = SparseMatrix.Create(3, 3, entries);
        SparseMatrix reversed = SparseMatrix.Create(3, 3, entries.Reverse());
        double[] expected = [2, -1, 3];
        double[] rhs = [9, -9, 10];
        double[] product = new double[3];
        matrix.Multiply(expected, product);
        CollectionAssert.AreEqual(rhs, product);
        reversed.Multiply(expected, product);
        CollectionAssert.AreEqual(rhs, product);

        LinearSolveResult sparse = LinearSolvers.SolveConjugateGradient(matrix, rhs);
        LinearSolveResult dense = LinearSolvers.SolvePositiveDefinite(
            new double[,] { { 4, -1, 0 }, { -1, 4, -1 }, { 0, -1, 3 } }, rhs);
        Assert.AreEqual(LinearSolveStatus.Success, sparse.Status);
        Assert.AreEqual(LinearSolveStatus.Success, dense.Status);
        Assert.IsNotNull(sparse.Solution);
        Assert.IsNotNull(dense.Solution);
        for (int i = 0; i < 3; i++) Assert.AreEqual(dense.Solution[i], sparse.Solution[i], 1e-13);
        Assert.IsTrue(sparse.BackwardError <= 1e-12);
    }

    [TestMethod]
    public void PcgHonorsIterationAndCancellationAndChecksCurvature()
    {
        SparseMatrix positive = SparseMatrix.Create(2, 2, new SparseMatrixEntry[] { new(0, 0, 2), new(1, 1, 5), new(0, 1, 1), new(1, 0, 1) });
        LinearSolveResult limited = LinearSolvers.SolveConjugateGradient(positive, new[] { 2.0, 1 }, new() { MaximumIterations = 1 });
        Assert.AreEqual(LinearSolveStatus.IterationLimit, limited.Status);
        Assert.AreEqual(1, limited.Iterations);
        Assert.AreEqual(LinearSolveStatus.Cancelled, LinearSolvers.SolveConjugateGradient(positive, new[] { 2.0, 1 },
            cancellationToken: new CancellationToken(true)).Status);

        SparseMatrix indefinite = SparseMatrix.Create(2, 2, new SparseMatrixEntry[] { new(0, 0, 1), new(1, 1, 1), new(1, 0, 2), new(0, 1, 2) });
        Assert.AreEqual(LinearSolveStatus.NotPositiveDefinite, LinearSolvers.SolveConjugateGradient(indefinite, new[] { 1.0, -1 }).Status);
    }
}
