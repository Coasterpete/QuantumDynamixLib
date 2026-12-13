using System;
using System.Collections.Generic;
using System.Linq;
using Bcl = System.Math;

namespace QuantumDynamix.Tests.LevelCReference;

// All rows act on mass-scaled generalized velocity q = M^(1/2) u. A row is J M^(-1/2).
internal readonly record struct ReferenceBilateral(double[] Row, double TargetSpeed);
internal readonly record struct ReferenceContact(double[] Normal, double[] Tangent1, double[] Tangent2,
    double MinimumNormalSpeed, double Coefficient);

internal enum ReferenceSolveStatus { CandidateVerified, UnresolvedBilateralConstraints, NumericalFailure }

internal readonly record struct ReferenceCoulombResult(ReferenceSolveStatus Status, double[]? Velocity,
    double[]? Impulses, int BilateralRank, int Iterations, double ProjectionResidual, double PhysicalResidual);

// Qualification-only solver. The returned impulses are one candidate for physical checking.
// Nothing in the iteration classifies motion or reaction uniqueness.
internal static class ReferenceCoulomb
{
    internal static ReferenceCoulombResult Solve(double[] free, ReferenceBilateral[] bilateral,
        ReferenceContact[] contacts, double[]? startingImpulses = null, double tolerance = 1e-10, int maximumIterations = 80)
    {
        int size = 3 * contacts.Length;
        double[][] originalRows = new double[size][];
        double[] normalTargets = new double[size];
        for (int i = 0; i < contacts.Length; i++)
        {
            ReferenceContact c = contacts[i];
            if (!double.IsFinite(c.Coefficient) || c.Coefficient < 0 || !double.IsFinite(c.MinimumNormalSpeed))
            { throw new ArgumentException("Contact coefficient and target must be finite with nonnegative friction.", nameof(contacts)); }
            originalRows[3 * i] = c.Normal;
            originalRows[3 * i + 1] = c.Tangent1;
            originalRows[3 * i + 2] = c.Tangent2;
            normalTargets[3 * i] = c.MinimumNormalSpeed;
        }
        if (!double.IsFinite(tolerance) || tolerance <= 0 || maximumIterations < 1 || free.Any(x => !double.IsFinite(x))
            || bilateral.Any(row => !double.IsFinite(row.TargetSpeed))
            || originalRows.Concat(bilateral.Select(row => row.Row)).Any(row => row.Length != free.Length || row.Any(x => !double.IsFinite(x))))
        { throw new ArgumentException("The reference requires finite, consistently sized inputs and positive work limits."); }

        double[][] bilateralRows = bilateral.Select(row => row.Row).ToArray();
        var basis = new ReferenceOrthogonalBasis(bilateralRows);
        double[] constrainedFree = (double[])free.Clone();
        for (int j = 0; j < basis.Rank; j++)
        {
            int row = basis.Pivots[j];
            double stride = ReferenceOrthogonalBasis.Dot(bilateral[row].Row, basis.Vectors[j]);
            double correction = (bilateral[row].TargetSpeed - ReferenceOrthogonalBasis.Dot(bilateral[row].Row, constrainedFree)) / stride;
            ReferenceOrthogonalBasis.Add(constrainedFree, basis.Vectors[j], correction);
        }
        if (BilateralResidual(constrainedFree) > tolerance)
        { return new(ReferenceSolveStatus.UnresolvedBilateralConstraints, null, null, basis.Rank, 0, double.NaN, BilateralResidual(constrainedFree)); }

        double[][] response = originalRows.Select(basis.Perpendicular).ToArray();
        var effectiveMass = new double[size][];
        double[] freeRates = new double[size];
        for (int i = 0; i < size; i++)
        {
            effectiveMass[i] = new double[size];
            freeRates[i] = ReferenceOrthogonalBasis.Dot(originalRows[i], constrainedFree) - normalTargets[i];
            for (int j = 0; j < size; j++)
            { effectiveMass[i][j] = ReferenceOrthogonalBasis.Dot(response[i], response[j]); }
        }
        double[] impulses = startingImpulses is null ? new double[size] : (double[])startingImpulses.Clone();
        if (impulses.Length != size || impulses.Any(x => !double.IsFinite(x)))
        { throw new ArgumentException("Provide one finite normal and two finite tangential impulses per contact.", nameof(startingImpulses)); }

        double[] residual = new double[size], trialResidual = new double[size], trial = new double[size];
        var jacobian = Enumerable.Range(0, size).Select(_ => new double[size]).ToArray();
        double lastNorm = double.PositiveInfinity;
        int iteration;
        for (iteration = 0; iteration <= maximumIterations; iteration++)
        {
            Evaluate(impulses, residual, jacobian);
            lastNorm = ReferenceOrthogonalBasis.Norm(residual);
            if (lastNorm <= tolerance)
            {
                double[] velocity = (double[])constrainedFree.Clone();
                for (int i = 0; i < size; i++) { ReferenceOrthogonalBasis.Add(velocity, response[i], impulses[i]); }
                double physical = PhysicalResidual(velocity, impulses);
                if (physical <= tolerance)
                { return new(ReferenceSolveStatus.CandidateVerified, velocity, impulses, basis.Rank, iteration, lastNorm, physical); }
                return new(ReferenceSolveStatus.NumericalFailure, null, null, basis.Rank, iteration, lastNorm, physical);
            }
            if (!double.IsFinite(lastNorm) || iteration == maximumIterations) { break; }

            double[] direction = ReferenceOrthogonalBasis.LeastSquares(jacobian, residual.Select(x => -x).ToArray());
            bool accepted = false;
            for (double damping = 1; damping >= 1.0 / 4096; damping *= 0.5)
            {
                for (int i = 0; i < size; i++) { trial[i] = impulses[i] + damping * direction[i]; }
                Evaluate(trial, trialResidual, null);
                if (ReferenceOrthogonalBasis.Norm(trialResidual) < lastNorm * (1 - 1e-4 * damping))
                { (impulses, trial) = (trial, impulses); accepted = true; break; }
            }
            if (!accepted) { break; }
        }
        return new(ReferenceSolveStatus.NumericalFailure, null, null, basis.Rank, iteration, lastNorm, double.NaN);

        void Evaluate(double[] p, double[] values, double[][]? derivative)
        {
            for (int n = 0; n < size; n += 3)
            {
                int t1 = n + 1, t2 = n + 2;
                double normalScale = EffectiveScale(effectiveMass[n][n]);
                double tangentScale = EffectiveScale(Bcl.Max(effectiveMass[t1][t1], effectiveMass[t2][t2]));
                double normalTrial = p[n] - Rate(n) / normalScale;
                double x = p[t1] - Rate(t1) / tangentScale;
                double y = p[t2] - Rate(t2) / tangentScale;
                double length = double.Hypot(x, y);
                double mu = contacts[n / 3].Coefficient;
                double radius = mu * Bcl.Max(0, p[n]);
                bool diskInterior = radius > 0 && length < radius;
                double ratio = diskInterior ? 1 : length > 0 ? radius / length : 0;
                values[n] = p[n] - Bcl.Max(0, normalTrial);
                values[t1] = p[t1] - ratio * x;
                values[t2] = p[t2] - ratio * y;
                if (derivative is null) { continue; }

                double directionX = length > 0 ? x / length : 0;
                double directionY = length > 0 ? y / length : 0;
                for (int j = 0; j < size; j++)
                {
                    derivative[n][j] = normalTrial > 0 ? effectiveMass[n][j] / normalScale : Kronecker(n, j);
                    double dx = Kronecker(t1, j) - effectiveMass[t1][j] / tangentScale;
                    double dy = Kronecker(t2, j) - effectiveMass[t2][j] / tangentScale;
                    double radial = directionX * dx + directionY * dy;
                    double dr = p[n] > 0 && n == j ? mu : 0;
                    derivative[t1][j] = Kronecker(t1, j) - (diskInterior ? dx : dr * directionX + ratio * (dx - directionX * radial));
                    derivative[t2][j] = Kronecker(t2, j) - (diskInterior ? dy : dr * directionY + ratio * (dy - directionY * radial));
                }
            }

            double Rate(int row) => freeRates[row] + ReferenceOrthogonalBasis.Dot(effectiveMass[row], p);
        }

        double BilateralResidual(double[] velocity) => bilateral.Length == 0 ? 0 :
            bilateral.Max(row => Bcl.Abs(ReferenceOrthogonalBasis.Dot(row.Row, velocity) - row.TargetSpeed));

        double PhysicalResidual(double[] velocity, double[] p)
        {
            // Recompute the tests in the original row coordinates, without the effective matrix or projection residual.
            double worst = BilateralResidual(velocity);
            for (int n = 0; n < size; n += 3)
            {
                double normal = ReferenceOrthogonalBasis.Dot(originalRows[n], velocity) - normalTargets[n];
                double x = ReferenceOrthogonalBasis.Dot(originalRows[n + 1], velocity);
                double y = ReferenceOrthogonalBasis.Dot(originalRows[n + 2], velocity);
                double radius = contacts[n / 3].Coefficient * p[n];
                double tangential = double.Hypot(p[n + 1], p[n + 2]);
                double work = x * p[n + 1] + y * p[n + 2];
                double maximumDissipationError = Bcl.Abs(work + radius * double.Hypot(x, y));
                worst = Bcl.Max(worst, Bcl.Max(-normal, -p[n]));
                worst = Bcl.Max(worst, Bcl.Abs(normal * p[n]));
                worst = Bcl.Max(worst, Bcl.Max(tangential - radius, maximumDissipationError));
            }
            // The generalized momentum left after the original contact impulses is bilateral.
            double[] momentum = (double[])velocity.Clone();
            ReferenceOrthogonalBasis.Add(momentum, free, -1);
            for (int i = 0; i < size; i++) { ReferenceOrthogonalBasis.Add(momentum, originalRows[i], -p[i]); }
            return Bcl.Max(worst, ReferenceOrthogonalBasis.Norm(basis.Perpendicular(momentum)));
        }

        static double EffectiveScale(double value) => value > 1e-18 ? value : 1;
        static double Kronecker(int i, int j) => i == j ? 1 : 0;
    }
}

// Pivoted modified Gram–Schmidt with reorthogonalization. The threshold is a reference solver
// conditioning control. It does not assert an exact mechanical rank or select physical reactions.
internal sealed class ReferenceOrthogonalBasis
{
    internal IReadOnlyList<double[]> Vectors { get; }
    internal IReadOnlyList<int> Pivots { get; }
    internal IReadOnlyList<double> PivotLengths { get; }
    internal int Rank => Vectors.Count;

    internal ReferenceOrthogonalBasis(double[][] rows)
    {
        var vectors = new List<double[]>();
        var pivots = new List<int>();
        var lengths = new List<double>();
        double[][] remaining = rows.Select(row => (double[])row.Clone()).ToArray();
        double threshold = (rows.Length == 0 ? 0 : rows.Max(Norm)) * 1e-12;
        for (int k = 0; k < rows.Length; k++)
        {
            int selected = -1;
            double maximum = threshold;
            for (int j = 0; j < remaining.Length; j++)
            {
                double norm = Norm(remaining[j]);
                if (norm > maximum) { maximum = norm; selected = j; }
            }
            if (selected < 0) { break; }
            double[] unit = remaining[selected];
            remaining[selected] = [];
            for (int j = 0; j < unit.Length; j++) { unit[j] /= maximum; }
            pivots.Add(selected);
            lengths.Add(maximum);
            vectors.Add(unit);
            foreach (double[] row in remaining)
            {
                if (row.Length == 0) { continue; }
                Add(row, unit, -Dot(row, unit));
                Add(row, unit, -Dot(row, unit));
            }
        }
        Vectors = vectors;
        Pivots = pivots;
        PivotLengths = lengths;
    }

    internal double[] Perpendicular(double[] row)
    {
        double[] result = (double[])row.Clone();
        foreach (double[] axis in Vectors) { Add(result, axis, -Dot(result, axis)); }
        foreach (double[] axis in Vectors) { Add(result, axis, -Dot(result, axis)); }
        return result;
    }

    internal static double[] LeastSquares(double[][] matrix, double[] rhs)
    {
        double[][] columns = Enumerable.Range(0, rhs.Length).Select(j => matrix.Select(row => row[j]).ToArray()).ToArray();
        var basis = new ReferenceOrthogonalBasis(columns);
        var answer = new double[rhs.Length];
        for (int i = basis.Rank - 1; i >= 0; i--)
        {
            double[] axis = basis.Vectors[i];
            double contribution = Dot(axis, rhs);
            for (int j = i + 1; j < basis.Rank; j++)
            { contribution -= Dot(axis, columns[basis.Pivots[j]]) * answer[basis.Pivots[j]]; }
            int column = basis.Pivots[i];
            answer[column] = contribution / Dot(axis, columns[column]);
        }
        return answer;
    }

    internal static double Norm(double[] values)
    {
        double norm = 0;
        foreach (double value in values) { norm = double.Hypot(norm, value); }
        return norm;
    }

    internal static double Dot(double[] left, double[] right)
    {
        double sum = 0;
        for (int i = 0; i < left.Length; i++) { sum += left[i] * right[i]; }
        return sum;
    }

    internal static void Add(double[] destination, double[] source, double scale)
    {
        for (int i = 0; i < destination.Length; i++) { destination[i] += scale * source[i]; }
    }
}
