using System;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Physics;

// Deliberately internal: joint row assembly does not expose a general-purpose public matrix API.
internal static class ConstrainedLinearAlgebra
{
    internal static double MaxAbs(ReadOnlySpan<double> values)
    {
        double norm = 0;
        foreach (double value in values)
        {
            if (!double.IsFinite(value))
            {
                throw new ArithmeticException("A constrained calculation exceeded the finite double range.");
            }

            norm = System.Math.Max(norm, System.Math.Abs(value));
        }

        return norm;
    }

    internal static double[] Multiply(double[,] matrix, double[] vector)
    {
        double[] result = new double[matrix.GetLength(0)];
        Multiply(matrix, vector, result);
        return result;
    }

    internal static void Multiply(double[,] matrix, double[] vector, double[] result)
    {
        for (int row = 0; row < result.Length; row++)
        {
            double sum = 0;
            for (int column = 0; column < vector.Length; column++)
            {
                sum += matrix[row, column] * vector[column];
            }
            result[row] = sum;
        }
        MaxAbs(result);
    }

    internal static double BackwardError(double[,] matrix, ReadOnlySpan<double> solution, ReadOnlySpan<double> rhs)
    {
        double xNorm = MaxAbs(solution);
        double bNorm = MaxAbs(rhs);
        double scale = System.Math.Max(xNorm, bNorm);
        if (scale == 0)
        {
            return 0;
        }

        double matrixNorm = 0;
        double residualNorm = 0;
        for (int i = 0; i < rhs.Length; i++)
        {
            double sum = 0;
            double residual = -rhs[i] / scale;
            for (int j = 0; j < solution.Length; j++)
            {
                sum += System.Math.Abs(matrix[i, j]);
                residual += matrix[i, j] * (solution[j] / scale);
            }

            matrixNorm = System.Math.Max(matrixNorm, sum);
            residualNorm = System.Math.Max(residualNorm, System.Math.Abs(residual));
        }

        double error = residualNorm / (matrixNorm * (xNorm / scale) + bNorm / scale);
        if (!double.IsFinite(error))
        {
            throw new ArithmeticException("Linear residual is not representable.");
        }

        return error;
    }

    // Preserve the physics diagnostics around the shared scaled-pivot factorization.
    internal static double[] SolveNewton(double[,] matrix, double[] rhs, ConstrainedSolverSettings settings, int iteration)
    {
        double[] solution;
        try
        {
            solution = new RowScaledLu(matrix, settings.MinimumScaledPivot).Solve(rhs);
        }
        catch (DenseFactorException error)
        {
            throw new ConstrainedSolveException(ConstrainedSolveFailure.LinearSolve, "Midpoint Newton matrix",
                iteration, error.Pivot, error.Message);
        }

        double residual = BackwardError(matrix, solution, rhs);
        if (residual > settings.LinearSolveTolerance)
        {
            throw new ConstrainedSolveException(ConstrainedSolveFailure.LinearSolve, "Midpoint Newton matrix",
                iteration, residual, "Scaled normwise backward error exceeds tolerance.");
        }

        return solution;
    }
}

internal sealed class ConstraintCholesky
{
    private readonly SymmetricScaledCholesky factor;
    private readonly ConstrainedSolverSettings settings;
    private readonly string stage;

    internal double MinimumPivot => factor.MinimumPivot;

    internal ConstraintCholesky(double[,] matrix, ConstrainedSolverSettings settings, string stage)
    {
        this.settings = settings;
        this.stage = stage;
        try
        {
            factor = new SymmetricScaledCholesky(matrix, settings.MinimumScaledPivot);
        }
        catch (DenseFactorException error)
        {
            throw new ConstrainedSolveException(ConstrainedSolveFailure.SingularConstraints, stage, 0, error.Pivot,
                "Constraint rows are redundant, singular, or numerically ill-conditioned; no compliance was added.");
        }
    }

    internal double[] Solve(double[] rhs, out double error)
    {
        double[] solution = new double[rhs.Length];
        double[] scaledRightHandSide = new double[rhs.Length];
        Solve(rhs, solution, scaledRightHandSide, out error);
        return solution;
    }

    internal void Solve(ReadOnlySpan<double> rhs, Span<double> scaledSolution, Span<double> scaledRightHandSide,
        out double error)
    {
        factor.SolveScaled(rhs, scaledSolution, scaledRightHandSide);
        error = ConstrainedLinearAlgebra.BackwardError(factor.Scaled, scaledSolution, scaledRightHandSide);
        if (error > settings.LinearSolveTolerance)
        {
            throw new ConstrainedSolveException(ConstrainedSolveFailure.LinearSolve, stage, 0, error,
                "Constraint solve scaled backward error exceeds tolerance.");
        }

        factor.Unscale(scaledSolution, scaledSolution);
        ConstrainedLinearAlgebra.MaxAbs(scaledSolution);
    }
}
