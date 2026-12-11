using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

// Dense dual active-set solve for min 1/2 (u-free)^T M (u-free), equality rows first,
// remaining rows lower <= J*u. There is no diagonal regularization or force redistribution.
internal sealed class ContactConstraintSolve
{
    internal double[] Values { get; }
    internal double[] Multipliers { get; }
    internal int Iterations { get; }
    internal double FeasibilityError { get; }
    internal double AngularFeasibilityError { get; }
    internal double ScaledFeasibilityError { get; }
    internal double NegativeImpulse { get; }
    internal double ComplementarityError { get; }
    internal double LinearError { get; }
    internal double MomentumError { get; }
    internal double MinimumPivot { get; }
    internal bool ReactionRankResolved { get; }

    internal ContactConstraintSolve(MultibodySystem system, double[,] rows, int equalities, double[] lower,
        double[] free, ContactSolverSettings settings, double feasibilityTolerance, double dualTolerance,
        string stage, bool checkReactionRank = false, bool[]? angularRows = null,
        double angularFeasibilityTolerance = 0, bool positionCorrection = false, PreparedMatrix? prepared = null,
        bool retainMotionWithUnresolvedReactions = false)
    {
        int count = rows.GetLength(0);
        int dimension = free.Length;
        bool mixed = angularRows is not null && angularRows.Any(value => value);
        if (mixed && !(angularFeasibilityTolerance > 0 && double.IsFinite(angularFeasibilityTolerance)))
        { throw new ArgumentOutOfRangeException(nameof(angularFeasibilityTolerance)); }
        (double[,] response, double[,] w) = prepared is null ? EffectiveMass(system, rows) : prepared.Matrices;
        double[] offset = prepared?.Offset ?? new double[count];
        ConstrainedLinearAlgebra.Multiply(rows, free, offset);
        for (int i = 0; i < count; i++) { offset[i] -= lower[i]; }
        double[] p;
        double linearError = 0;
        double minimumPivot = 1;
        int iteration = 0;
        int[]? warm = prepared?.PreviousActiveRows;
        if (warm is not null)
        {
            // Only accept the previous working set if it resolves this RHS with
            // nonnegative impulses and every inactive normal row feasible.
            try
            {
                double[] trial = Solve(warm, prepared!.WarmImpulses);
                if (CanReuse(warm, trial))
                {
                    iteration = 1;
                }
            }
            catch (ContactSolveException error) when (error.Failure == ContactSolveFailure.LinearSolve) { }
            catch (ArithmeticException) { }
            if (iteration == 0) { linearError = 0; minimumPivot = 1; }
        }
        if (iteration == 0)
        {
            p = new double[count];
            var active = new SortedSet<int>();
            while (true)
            {
                if (++iteration > settings.MaximumActiveSetIterations)
                { throw new ContactSolveException(ContactSolveFailure.ActiveSetLimit, stage, "Active-set budget exhausted.", iterations: iteration - 1); }
                int[] selected = Enumerable.Range(0, equalities).Concat(active).ToArray();
                double[] candidate = Solve(selected);
                int blocker = -1;
                double fraction = 1;
                foreach (int row in active)
                {
                    if (candidate[row] < 0)
                    {
                        double amount = p[row] / (p[row] - candidate[row]);
                        if (amount < fraction || amount == fraction && (blocker < 0 || row < blocker))
                        { fraction = amount; blocker = row; }
                    }
                }
                if (blocker >= 0)
                {
                    for (int i = 0; i < count; i++) { p[i] += fraction * (candidate[i] - p[i]); }
                    p[blocker] = 0;
                    active.Remove(blocker);
                    continue;
                }
                p = candidate;
                double[] slack = ConstrainedLinearAlgebra.Multiply(w, p);
                int entering = -1;
                double violation = feasibilityTolerance;
                for (int i = equalities; i < count; i++)
                {
                    slack[i] += offset[i];
                    if (!active.Contains(i) && -slack[i] > violation)
                    { entering = i; violation = -slack[i]; }
                }
                if (entering >= 0) { active.Add(entering); continue; }
                warm = selected;
                break;
            }
        }
        else { p = prepared!.WarmImpulses; }
        double[] change = prepared?.Change ?? new double[dimension];
        ConstrainedLinearAlgebra.Multiply(response, p, change);
        double[] values = prepared?.Values ?? new double[dimension];
        for (int i = 0; i < dimension; i++) { values[i] = free[i] + change[i]; }
        double[] errors = prepared?.Errors ?? new double[count];
        ConstrainedLinearAlgebra.Multiply(rows, values, errors);
        double feasibility = 0;
        double angularFeasibility = 0;
        double scaledFeasibility = 0;
        double negative = 0;
        double scaledNegative = 0;
        double complementarity = 0;
        int[] tight = checkReactionRank ? prepared?.Tight ?? new int[count] : [];
        int tightCount = equalities;
        if (checkReactionRank)
        {
            for (int i = 0; i < equalities; i++) { tight[i] = i; }
        }
        // Couple multipliers and angular residuals have different units. Never include them
        // in the force-impulse/normal-speed scales used for contact complementarity.
        double pScale = positionCorrection ? 0 : dualTolerance;
        double vScale = feasibilityTolerance;
        for (int i = 0; i < count; i++)
        {
            if (IsAngular(i)) { continue; }
            pScale = System.Math.Max(pScale, System.Math.Abs(p[i]));
            vScale = System.Math.Max(vScale, System.Math.Abs(offset[i]));
            if (i >= equalities) { pScale = System.Math.Max(pScale, DualTolerance(i)); }
        }
        for (int i = 0; i < count; i++)
        {
            errors[i] -= lower[i];
            double violation = i < equalities ? System.Math.Abs(errors[i]) : System.Math.Max(0, -errors[i]);
            scaledFeasibility = System.Math.Max(scaledFeasibility, violation / RowTolerance(i));
            if (IsAngular(i)) { angularFeasibility = System.Math.Max(angularFeasibility, violation); }
            else { feasibility = System.Math.Max(feasibility, violation); }
            if (i >= equalities)
            {
                negative = System.Math.Max(negative, -p[i]);
                scaledNegative = System.Math.Max(scaledNegative, -p[i] / DualTolerance(i));
                complementarity = System.Math.Max(complementarity, System.Math.Abs((p[i] / pScale) * (errors[i] / vScale)));
                if (p[i] > DualTolerance(i) && System.Math.Abs(errors[i]) > feasibilityTolerance)
                { throw new ContactSolveException(ContactSolveFailure.LinearSolve, stage, "Active contact fails complementarity feasibility (stage units).", residual: errors[i]); }
                if (checkReactionRank && System.Math.Abs(errors[i]) <= feasibilityTolerance)
                { tight[tightCount++] = i; }
            }
        }
        if (scaledFeasibility > 1 || scaledNegative > 1)
        {
            throw new ContactSolveException(ContactSolveFailure.LinearSolve, stage,
            mixed ? "Discrete constraint feasibility failed (tolerance-scaled linear/angular rows)." : "Discrete constraint feasibility failed (stage units).",
            residual: mixed ? System.Math.Max(scaledFeasibility, scaledNegative) : feasibility);
        }
        // A conservative rank policy: every tight potential support must be independently resolved.
        // Do not publish an arbitrary basis-dependent distribution among redundant rigid contacts.
        if (checkReactionRank)
        {
            try
            {
                Factor(tight.AsSpan(0, tightCount));
                ReactionRankResolved = true;
            }
            catch (ContactSolveException error) when (retainMotionWithUnresolvedReactions
                && error.Failure == ContactSolveFailure.IndeterminateReactions)
            {
                // The working set already established admissible primal motion. The separate
                // rank check controls publication of multipliers over all tight rows.
            }
        }
        double momentumError = 0;
        for (int body = 0; body < system.Bodies.Count; body++)
        {
            Vector3d linear = (ConstraintAssembly.Get(values, 6 * body) - ConstraintAssembly.Get(free, 6 * body)) * system.Bodies[body].Mass;
            Vector3d angular = system.Bodies[body].BodyInertia
                * (ConstraintAssembly.Get(values, 6 * body + 3) - ConstraintAssembly.Get(free, 6 * body + 3));
            Vector3d expectedLinear = default;
            Vector3d expectedAngular = default;
            double linearScale = system.Bodies[body].Mass * (ConstraintAssembly.Get(values, 6 * body).Length
                + ConstraintAssembly.Get(free, 6 * body).Length);
            double angularScale = (system.Bodies[body].BodyInertia * ConstraintAssembly.Get(values, 6 * body + 3)).Length
                + (system.Bodies[body].BodyInertia * ConstraintAssembly.Get(free, 6 * body + 3)).Length;
            if (prepared is null)
            {
                for (int row = 0; row < count; row++)
                { Accumulate(row, GetRow(rows, row, 6 * body), GetRow(rows, row, 6 * body + 3)); }
            }
            else
            {
                foreach (BodyRow row in prepared.BodyRows[body])
                { Accumulate(row.Index, row.Linear, row.Angular); }
            }
            momentumError = System.Math.Max(momentumError, RelativeError(linear, expectedLinear, linearScale));
            momentumError = System.Math.Max(momentumError, RelativeError(angular, expectedAngular, angularScale));

            void Accumulate(int row, Vector3d linearRow, Vector3d angularRow)
            {
                Vector3d linearImpulse = linearRow * p[row];
                Vector3d angularImpulse = angularRow * p[row];
                expectedLinear += linearImpulse;
                expectedAngular += angularImpulse;
                linearScale += linearImpulse.Length;
                angularScale += angularImpulse.Length;
            }
        }
        if (momentumError > settings.Joints.LinearSolveTolerance)
        { throw new ContactSolveException(ContactSolveFailure.LinearSolve, stage, "Velocity increments fail relative impulse/momentum balance.", residual: momentumError); }
        Values = values;
        Multipliers = p;
        Iterations = iteration;
        FeasibilityError = feasibility;
        AngularFeasibilityError = angularFeasibility;
        ScaledFeasibilityError = scaledFeasibility;
        NegativeImpulse = negative;
        ComplementarityError = complementarity;
        LinearError = linearError;
        MomentumError = momentumError;
        MinimumPivot = minimumPivot;
        if (prepared is not null) { prepared.PreviousActiveRows = warm; }

        bool CanReuse(int[] indices, double[] trial)
        {
            for (int i = equalities; i < indices.Length; i++)
            {
                if (trial[indices[i]] < 0) { return false; }
            }
            double[] trialSlack = prepared!.TrialSlack;
            ConstrainedLinearAlgebra.Multiply(w, trial, trialSlack);
            for (int i = equalities; i < count; i++)
            {
                double residual = trialSlack[i] + offset[i];
                bool selected = Array.BinarySearch(indices, i) >= 0;
                if (selected ? System.Math.Abs(residual) > feasibilityTolerance : residual < -feasibilityTolerance)
                { return false; }
            }
            return true;
        }

        bool IsAngular(int row) => row < equalities && angularRows is not null && angularRows[row];
        double RowTolerance(int row) => IsAngular(row) ? angularFeasibilityTolerance : feasibilityTolerance;
        // A position projection multiplier has units kg*m, rather than N*s. Use the
        // displacement tolerance and single-row inverse effective mass for its numerical floor.
        double DualTolerance(int row)
        {
            double tolerance = positionCorrection ? feasibilityTolerance / w[row, row] : dualTolerance;
            if (!(tolerance > 0 && double.IsFinite(tolerance)))
            { throw new ArithmeticException("The numerical dual tolerance is not representable in the stage's units."); }
            return tolerance;
        }

        ConstraintCholesky Factor(ReadOnlySpan<int> indices)
        {
            try
            {
                ConstraintCholesky factor = prepared?.Factor(indices) ?? FactorSubset(w, indices, settings.Joints, stage);
                minimumPivot = System.Math.Min(minimumPivot, factor.MinimumPivot);
                return factor;
            }
            catch (ConstrainedSolveException error)
            {
                throw new ContactSolveException(ContactSolveFailure.IndeterminateReactions, stage,
                    $"Required/tight rows [{string.Join(",", indices.ToArray())}] are dependent or numerically unresolved; no load distribution or compliance was added.",
                    iterations: iteration, residual: error.Residual, inner: error);
            }
        }

        double[] Solve(int[] indices, double[]? borrowed = null)
        {
            ConstraintCholesky factor = Factor(indices);
            int n = indices.Length;
            Span<double> rhs = (prepared?.RightHandSide ?? new double[n]).AsSpan(0, n);
            Span<double> solution = (prepared?.Solution ?? new double[n]).AsSpan(0, n);
            Span<double> scaledRhs = (prepared?.ScaledRightHandSide ?? new double[n]).AsSpan(0, n);
            for (int i = 0; i < n; i++) { rhs[i] = -offset[indices[i]]; }
            try { factor.Solve(rhs, solution, scaledRhs, out double error); linearError = System.Math.Max(linearError, error); }
            catch (ConstrainedSolveException error)
            { throw new ContactSolveException(ContactSolveFailure.LinearSolve, stage, "Scaled linear solve failed.", iterations: iteration, residual: error.Residual, inner: error); }
            double[] result = borrowed ?? new double[count];
            if (borrowed is not null) { Array.Clear(result); }
            for (int i = 0; i < n; i++) { result[indices[i]] = solution[i]; }
            return result;
        }
    }

    // The Coulomb iteration varies the trial velocity only. Its geometry, inertia, row order
    // and pivot settings are fixed for this physical impulse step.
    internal sealed class PreparedMatrix(MultibodySystem system, double[,] rows, int equalities,
        ConstrainedSolverSettings settings, string stage)
    {
        private const int MaximumCachedSubsets = 32;
        private readonly Dictionary<ulong, ConstraintCholesky>? factors =
            rows.GetLength(0) - equalities <= 64 ? new() : null;

        internal (double[,] Response, double[,] Matrix) Matrices { get; } = EffectiveMass(system, rows);
        internal BodyRow[][] BodyRows { get; } = PrepareBodyRows(rows, system.Bodies.Count);
        internal int[]? PreviousActiveRows { get; set; }
        internal double[] Offset { get; } = new double[rows.GetLength(0)];
        internal double[] Errors { get; } = new double[rows.GetLength(0)];
        internal double[] TrialSlack { get; } = new double[rows.GetLength(0)];
        internal double[] WarmImpulses { get; } = new double[rows.GetLength(0)];
        internal double[] RightHandSide { get; } = new double[rows.GetLength(0)];
        internal double[] ScaledRightHandSide { get; } = new double[rows.GetLength(0)];
        internal double[] Solution { get; } = new double[rows.GetLength(0)];
        internal int[] Tight { get; } = new int[rows.GetLength(0)];
        internal double[] Change { get; } = new double[rows.GetLength(1)];
        internal double[] Values { get; } = new double[rows.GetLength(1)];

        internal ConstraintCholesky Factor(ReadOnlySpan<int> indices)
        {
            if (factors is null) { return FactorSubset(Matrices.Matrix, indices, settings, stage); }
            ulong mask = 0;
            for (int i = equalities; i < indices.Length; i++) { mask |= 1UL << (indices[i] - equalities); }
            if (factors.TryGetValue(mask, out ConstraintCholesky? factor)) { return factor; }
            factor = FactorSubset(Matrices.Matrix, indices, settings, stage);
            if (factors.Count < MaximumCachedSubsets) { factors.Add(mask, factor); }
            return factor;
        }
    }

    internal readonly record struct BodyRow(int Index, Vector3d Linear, Vector3d Angular);

    private static BodyRow[][] PrepareBodyRows(double[,] rows, int bodyCount)
    {
        var byBody = new BodyRow[bodyCount][];
        for (int body = 0; body < bodyCount; body++)
        {
            var active = new List<BodyRow>();
            for (int row = 0; row < rows.GetLength(0); row++)
            {
                Vector3d linear = GetRow(rows, row, 6 * body);
                Vector3d angular = GetRow(rows, row, 6 * body + 3);
                if (linear != Vector3d.Zero || angular != Vector3d.Zero) { active.Add(new(row, linear, angular)); }
            }
            byBody[body] = active.ToArray();
        }
        return byBody;
    }

    private static ConstraintCholesky FactorSubset(double[,] effectiveMass, ReadOnlySpan<int> indices,
        ConstrainedSolverSettings settings, string stage)
    {
        double[,] matrix = new double[indices.Length, indices.Length];
        for (int i = 0; i < indices.Length; i++)
        { for (int j = 0; j < indices.Length; j++) { matrix[i, j] = effectiveMass[indices[i], indices[j]]; } }
        return new(matrix, settings, stage);
    }

    internal static (double[,] Response, double[,] Matrix) EffectiveMass(MultibodySystem system, double[,] rows)
    {
        int count = rows.GetLength(0);
        int dimension = rows.GetLength(1);
        var response = new double[dimension, count];
        for (int body = 0; body < system.Bodies.Count; body++)
        {
            for (int row = 0; row < count; row++)
            {
                Vector3d linear = GetRow(rows, row, 6 * body) / system.Bodies[body].Mass;
                Vector3d angular = system.Bodies[body].SolveBodyInertia(GetRow(rows, row, 6 * body + 3));
                PutColumn(response, 6 * body, row, linear);
                PutColumn(response, 6 * body + 3, row, angular);
            }
        }
        var matrix = new double[count, count];
        for (int i = 0; i < count; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double value = 0;
                for (int k = 0; k < dimension; k++) { value += rows[i, k] * response[k, j]; }
                matrix[i, j] = value;
                matrix[j, i] = value;
            }
        }
        return (response, matrix);
    }

    private static double RelativeError(Vector3d actual, Vector3d expected, double scale)
    {
        if (!double.IsFinite(scale)) { throw new ArithmeticException("Momentum residual scale exceeds finite range."); }
        return scale == 0 ? 0 : ((actual - expected) / scale).Length;
    }

    internal static Vector3d GetRow(double[,] matrix, int row, int offset) => new(matrix[row, offset], matrix[row, offset + 1], matrix[row, offset + 2]);
    internal static void PutRow(double[,] matrix, int row, int offset, Vector3d value)
    { matrix[row, offset] = value.X; matrix[row, offset + 1] = value.Y; matrix[row, offset + 2] = value.Z; }
    private static void PutColumn(double[,] matrix, int offset, int column, Vector3d value)
    { matrix[offset, column] = value.X; matrix[offset + 1, column] = value.Y; matrix[offset + 2, column] = value.Z; }
}
