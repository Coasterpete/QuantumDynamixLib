using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Physics;

// Qualification of one fixed regime. This proves nothing about roots outside the
// enclosure or other regimes. The coefficients enclose the same exact eliminated
// momentum equations that the rational sticking verifier uses.
internal static class FrozenCoulombRoot
{
    internal static Interval[]? VerifyBranch(Interval[] freeRows, Interval[,] response,
        IReadOnlyList<int> active, IReadOnlyList<bool> sliding, double[] normalSeed,
        double friction, Action<long> charge, bool[]? inactiveNormalIsImplied = null)
    {
        if (active.Count == 0) { return null; }
        int size = checked(3 * active.Count);
        Interval mu = Interval.Point(friction);
        var variables = new int[size];
        var center = new double[size];
        for (int i = 0; i < active.Count; i++)
        {
            int k = 3 * i, row = 3 * active[i];
            variables[k] = row;
            variables[k + 1] = row + 1;
            variables[k + 2] = row + 2;
            center[k] = normalSeed[active[i]];
        }
        var centers = Values(center.Select(Interval.Point).ToArray());
        for (int i = 0; i < size; i += 3)
        {
            if (!sliding[i / 3]) { continue; }
            double vx = Middle(centers[variables[i + 1]]), vy = Middle(centers[variables[i + 2]]);
            double speed = double.Hypot(vx, vy);
            if (!(speed > 0)) { return null; }
            center[i + 1] = -friction * center[i] * vx / speed;
            center[i + 2] = -friction * center[i] * vy / speed;
        }

        for (int iteration = 0; iteration < 12; iteration++)
        {
            charge((long)size * size * size + (long)freeRows.Length * size);
            Interval[] point = center.Select(Interval.Point).ToArray();
            if (!Equations(point, out var residual, out var pointJacobian)) { return null; }
            var approximateJacobian = new double[size, size];
            for (int i = 0; i < size; i++)
            {
                for (int j = 0; j < size; j++) { approximateJacobian[i, j] = Middle(pointJacobian[i, j]); }
            }
            RowScaledLu factor;
            try { factor = new(approximateJacobian, 1e-14); }
            catch (DenseFactorException) { return null; }
            double[] correction = factor.Solve(residual.Select(Middle).ToArray());
            if (correction.Any(x => !double.IsFinite(x))) { return null; }
            for (int i = 0; i < size; i++) { center[i] -= correction[i]; }
            if (center.Any(x => !double.IsFinite(x))) { return null; }
            if (iteration < 2 && correction.Max(System.Math.Abs) > 1e-10) { continue; }

            // R is used as a fixed binary64 matrix in the proof, not as a certified inverse.
            var inverse = new double[size][];
            for (int j = 0; j < size; j++)
            {
                var unit = new double[size];
                unit[j] = 1;
                inverse[j] = factor.Solve(unit);
            }
            point = center.Select(Interval.Point).ToArray();
            if (!Equations(point, out residual, out _)) { return null; }
            foreach (int exponent in new[] { -60, -48, -42, -36, -30 })
            {
                charge((long)size * size * size + (long)freeRows.Length * size);
                Interval[] box = center.Select(x =>
                {
                    double room = System.Math.ScaleB(System.Math.Max(1, System.Math.Abs(x)), exponent);
                    return new Interval(System.Math.BitDecrement(x - room), System.Math.BitIncrement(x + room));
                }).ToArray();
                if (!Equations(box, out _, out var jacobian)) { continue; }
                if (Include(box, point, residual, jacobian, inverse) is { } enclosure && PhysicalRegime(enclosure))
                { return enclosure; }
            }
        }
        return null;

        bool Equations(Interval[] x, out Interval[] residual, out Interval[,] jacobian)
        {
            Interval[] value = Values(x);
            residual = new Interval[size];
            jacobian = new Interval[size, size];
            for (int i = 0; i < size; i += 3)
            {
                int normal = variables[i], xRow = normal + 1, yRow = normal + 2;
                residual[i] = value[normal];
                for (int j = 0; j < size; j++) { jacobian[i, j] = response[normal, variables[j]]; }
                if (!sliding[i / 3])
                {
                    residual[i + 1] = value[xRow];
                    residual[i + 2] = value[yRow];
                    for (int j = 0; j < size; j++)
                    {
                        jacobian[i + 1, j] = response[xRow, variables[j]];
                        jacobian[i + 2, j] = response[yRow, variables[j]];
                    }
                    continue;
                }

                Interval square = Square(value[xRow]) + Square(value[yRow]);
                if (!square.IsFinite || !(square.Low > 0)) { return false; }
                Interval rho = square.SquareRoot();
                Interval ux = value[xRow].DividePositive(rho), uy = value[yRow].DividePositive(rho);
                residual[i + 1] = x[i + 1] + mu * x[i] * ux;
                residual[i + 2] = x[i + 2] + mu * x[i] * uy;
                Interval scale = (mu * x[i]).DividePositive(rho);
                for (int j = 0; j < size; j++)
                {
                    Interval dx = response[xRow, variables[j]], dy = response[yRow, variables[j]];
                    Interval radial = ux * dx + uy * dy;
                    jacobian[i + 1, j] = Interval.Point(i + 1 == j ? 1 : 0) + (i == j ? mu * ux : default)
                        + scale * (dx - ux * radial);
                    jacobian[i + 2, j] = Interval.Point(i + 2 == j ? 1 : 0) + (i == j ? mu * uy : default)
                        + scale * (dy - uy * radial);
                }
            }
            return residual.All(x => x.IsFinite);
        }

        Interval[] Values(Interval[] x)
        {
            var result = (Interval[])freeRows.Clone();
            for (int i = 0; i < result.Length; i++)
            {
                for (int j = 0; j < size; j++) { result[i] += response[i, variables[j]] * x[j]; }
            }
            return result;
        }

        bool PhysicalRegime(Interval[] x)
        {
            Interval[] value = Values(x);
            int slot = 0;
            for (int candidate = 0; candidate < freeRows.Length / 3; candidate++)
            {
                int row = 3 * candidate;
                if (slot >= active.Count || active[slot] != candidate)
                {
                    if (!(value[row].Low >= 0) && inactiveNormalIsImplied?[candidate] != true) { return false; }
                    continue; // Inactive impulses are exactly zero by construction.
                }
                int k = 3 * slot;
                if (!(x[k].Low > 0)) { return false; }
                if (sliding[slot])
                {
                    // At the root, p_t = -mu p_n s/|s|. With |s| > 0,
                    // this proves the Coulomb disk equality and maximum dissipation.
                    if (!((Square(value[row + 1]) + Square(value[row + 2])).Low > 0)) { return false; }
                }
                else if (!((Square(mu * x[k]) - Square(x[k + 1]) - Square(x[k + 2])).Low >= 0))
                { return false; }
                slot++;
            }
            return true;
        }
    }

    private static Interval[]? Include(Interval[] box, Interval[] point, Interval[] residual,
        Interval[,] jacobian, double[][] inverse)
    {
        int size = box.Length;
        var enclosure = new Interval[size];
        for (int i = 0; i < size; i++)
        {
            Interval value = point[i], contraction = default;
            for (int j = 0; j < size; j++) { value -= Interval.Point(inverse[j][i]) * residual[j]; }
            for (int j = 0; j < size; j++)
            {
                Interval derivative = Interval.Point(i == j ? 1 : 0);
                for (int k = 0; k < size; k++) { derivative -= Interval.Point(inverse[k][i]) * jacobian[k, j]; }
                contraction += Interval.Point(derivative.AbsoluteMaximum);
                value += derivative * (box[j] - point[j]);
            }
            // G(x)=x-R F(x) is a contraction from the closed box into its interior.
            // ||I-R F'|| < 1 also proves R nonsingular, so its fixed point solves F=0.
            if (!(contraction.High < 1 && value.Low > box[i].Low && value.High < box[i].High))
            { return null; }
            enclosure[i] = value;
        }
        return enclosure;
    }

    // A caller-proved compact impulse window contains every admissible reaction.
    // Retained boxes can still contain impossible solutions, so their motion hull
    // is conservative. A separate witness must establish existence before use.
    internal static Interval[]? BoundAll(Interval[] freeRows, Interval[,] admittance, Interval[] freeVelocity,
        Interval[,] motionResponse, Interval[] witness, double[] tolerance, double normalUpper, double friction,
        Action<long> charge)
    {
        int size = freeRows.Length;
        if (!(normalUpper > 0) || !double.IsFinite(normalUpper)) { return null; }
        double tangentUpper = (Interval.Point(normalUpper) * Interval.Point(friction)).High;
        if (!double.IsFinite(tangentUpper)) { return null; }
        var initial = new Interval[size];
        for (int i = 0; i < size; i += 3)
        {
            initial[i] = new(0, normalUpper);
            initial[i + 1] = initial[i + 2] = new(-tangentUpper, tangentUpper);
        }
        Interval[]? hull = null;
        var pending = new Stack<Interval[]>();
        pending.Push(initial);
        while (pending.TryPop(out var box))
        {
            charge((long)size * (size + freeVelocity.Length));
            if (CouldSatisfy(Fill(freeRows, admittance, box), box) is not bool possible) { return null; }
            if (!possible) { continue; }
            Interval[] velocity = Fill(freeVelocity, motionResponse, box);
            if (velocity.Any(value => !value.IsFinite)) { return null; }
            if (Enumerable.Range(0, velocity.Length).All(i => (velocity[i] - witness[i]).AbsoluteMaximum <= tolerance[i]))
            {
                if (hull is null) { hull = velocity; }
                else
                {
                    for (int i = 0; i < velocity.Length; i++)
                    { hull[i] = new(System.Math.Min(hull[i].Low, velocity[i].Low), System.Math.Max(hull[i].High, velocity[i].High)); }
                }
                continue;
            }
            int split = -1;
            double maxWidth = 0;
            for (int i = 0; i < box.Length; i++)
            {
                double width = (box[i].High - box[i].Low) / (initial[i].High - initial[i].Low);
                if (width > maxWidth && Middle(box[i]) > box[i].Low && Middle(box[i]) < box[i].High)
                { split = i; maxWidth = width; }
            }
            if (split < 0) { return null; }
            double cut = Middle(box[split]);
            var right = (Interval[])box.Clone();
            right[split] = new(cut, box[split].High);
            box[split] = new(box[split].Low, cut);
            pending.Push(right);
            pending.Push(box);
        }
        return hull;

        bool? CouldSatisfy(Interval[] value, Interval[] box)
        {
            for (int i = 0; i < box.Length; i += 3)
            {
                Interval slack = value[i], sx = value[i + 1], sy = value[i + 2];
                Interval tx = box[i + 1], ty = box[i + 2];
                Interval radius = Interval.Point(friction) * box[i];
                Interval disk = Square(radius) - Square(tx) - Square(ty);
                Interval cross = tx * sy - ty * sx, power = tx * sx + ty * sy;
                // Overflow is unresolved, never evidence that a branch can be pruned.
                if (!slack.IsFinite || !sx.IsFinite || !sy.IsFinite || !disk.IsFinite || !cross.IsFinite || !power.IsFinite)
                { return null; }
                if (slack.High < 0 || disk.High < 0) { return false; }
                bool inactive = box[i].Low == 0 && ContainsZero(tx) && ContainsZero(ty);
                bool canBeTight = ContainsZero(slack);
                bool sticking = canBeTight && ContainsZero(sx) && ContainsZero(sy);
                bool sliding = canBeTight && ContainsZero(disk) && ContainsZero(cross) && power.Low <= 0;
                if (!inactive && !sticking && !sliding) { return false; }
            }
            return true;
        }

        static bool ContainsZero(Interval x) => x.Low <= 0 && x.High >= 0;

        static Interval[] Fill(Interval[] free, Interval[,] response, Interval[] box)
        {
            var result = (Interval[])free.Clone();
            for (int i = 0; i < result.Length; i++)
            {
                for (int j = 0; j < box.Length; j++) { result[i] += response[i, j] * box[j]; }
            }
            return result;
        }
    }

    internal static double Middle(Interval x) => x.Low / 2 + x.High / 2;

    private static Interval Square(Interval x)
    {
        if (x.Low >= 0 || x.High <= 0) { return x * x; }
        return new(0, System.Math.BitIncrement(x.AbsoluteMaximum * x.AbsoluteMaximum));
    }
}
