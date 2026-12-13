using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Physics;

internal sealed partial class ExactCoulombCertificate
{
    // B2: replace almost-dependent projected rows by proposed comparison rows.
    // Exact residual norms retain every original row in slack, slip and momentum.
    private (Rational Linear, Rational Angular, Rational Impulse, int Bases, Rational[] Shift, Rational[]? VelocityShift)? RefineComparison(
        FrozenRows problem, Rational[] center, List<int> contacts, double[] trialImpulse, Rational mu,
        Rational cap, Rational preliminaryRadius, Rational preliminaryResidual)
    {
        const int maximumRows = 36, maximumBases = 495;
        if (contacts.Count > maximumRows / 3) { return null; }
        stage = "comparison row reduction";
        int count = contacts.Count;
        int[] rows = contacts.Select(i => problem.Equalities + i)
            .Concat(contacts.SelectMany(i => new[] { problem.NormalCount + 2 * i, problem.NormalCount + 2 * i + 1 })).ToArray();
        int n = rows.Length;
        Rational[][] response = rows.Select(problem.ReducedResponse).ToArray();
        var gram = new Rational[n][];
        for (int i = 0; i < n; i++)
        {
            gram[i] = new Rational[n];
            for (int j = 0; j <= i; j++) { gram[j][i] = gram[i][j] = problem.At(rows[i], response[j]); }
        }
        Measure?.Invoke("Strict comparison and reduced Gram", WorkUsed);
        stage = "comparison basis construction";
        int[] indices = ChooseComparisonBasis(gram);
        int rank = indices.Length;
        if (rank == 0 || rank == n) { return null; }
        Rational[][] factor = indices.Select(i => indices.Select(j => gram[i][j]).ToArray()).ToArray();
        if (!Factor(factor)) { return null; }
        Rational[][] inverse = Enumerable.Range(0, rank).Select(k => Solve(factor, Unit(rank, k))).ToArray();
        var coefficients = new Rational[n][];
        var tails = new Rational[n];
        var intervals = new Interval[n];
        for (int row = 0; row < n; row++)
        {
            Rational[] weights = coefficients[row] = Solve(factor, indices.Select(i => gram[i][row]).ToArray())
                .Select(ComparisonCoefficient).ToArray();
            // ||original - comparison||² in the reduced dual mass metric.
            Charge((long)rank * rank);
            Rational squared = gram[row][row];
            for (int j = 0; j < rank; j++)
            {
                if (weights[j].IsZero) { continue; }
                Rational v = -Two * gram[indices[j]][row];
                for (int k = 0; k < rank; k++) { v += weights[k] * gram[indices[j]][indices[k]]; }
                squared += weights[j] * v;
            }
            if (squared.Sign < 0) { return null; }
            tails[row] = squared.SqrtUpper();
            Rational tailSpeed = tails[row] * preliminaryRadius;
            Rational atCenter = problem.At(rows[row], center);
            if (row < count)
            {
                Rational target = problem.Target[rows[row]] - atCenter;
                intervals[row] = new(-Rational.Max(default, tailSpeed - target).UpperDouble(),
                    Rational.Max(default, target + tailSpeed).UpperDouble());
            }
            else
            {
                double slip = (atCenter.Abs() + tailSpeed).UpperDouble();
                intervals[row] = new(-slip, slip);
            }
        }

        Rational forceTail = default, seedTail = default;
        for (int i = 0; i < count; i++)
        {
            Rational a = tails[count + 2 * i], b = tails[count + 2 * i + 1];
            forceTail = Rational.Max(forceTail, tails[i] + mu * (a * a + b * b).SqrtUpper());
            seedTail += tails[i] * Rational.FromDouble(trialImpulse[rows[i]]);
        }
        // A trial can load a contact proven inactive. Its comparison force is zero.
        for (int row = problem.Equalities; row < problem.NormalCount; row++)
        {
            if (trialImpulse[row] > 0 && Array.IndexOf(rows, row, 0, count) < 0)
            {
                Rational norm = problem.At(row, problem.ReducedResponse(row)).SqrtUpper();
                seedTail += norm * Rational.FromDouble(trialImpulse[row]);
            }
        }
        Rational defect = preliminaryResidual + seedTail + cap * forceTail;

        // The minimum-mass sign-compatible correction has a KKT basis selected
        // from these rows. Repeated rows share the hull of their possible RHS values.
        // An independent coordinate occurring in just one row is in every full basis.
        var groups = new List<(Rational[] Coefficients, Interval Values)>();
        for (int i = 0; i < n; i++)
        {
            Rational[] weights = coefficients[i];
            int sign = weights.FirstOrDefault(value => !value.IsZero).Sign;
            if (sign == 0) { continue; }
            Interval values = intervals[i];
            if (sign < 0)
            {
                weights = weights.Select(value => -value).ToArray();
                values = new(-values.High, -values.Low);
            }
            int match = groups.FindIndex(group => SameRow(group.Coefficients, weights));
            if (match < 0) { groups.Add((weights, values)); }
            else
            {
                var prior = groups[match].Values;
                groups[match] = (weights, new(System.Math.Min(prior.Low, values.Low), System.Math.Max(prior.High, values.High)));
            }
        }
        var mandatory = new List<int>();
        var freeColumns = new List<int>();
        for (int j = 0; j < rank; j++)
        {
            int[] present = Enumerable.Range(0, groups.Count).Where(i => !groups[i].Coefficients[j].IsZero).ToArray();
            if (present.Length == 1) { mandatory.Add(present[0]); }
            else { freeColumns.Add(j); }
        }
        int kFree = freeColumns.Count;
        if (mandatory.Distinct().Count() != mandatory.Count || kFree + mandatory.Count != rank) { return null; }
        // A mandatory pivot row is a signed unit row, because the original basis
        // contains a unit row in that coordinate.
        int[] selectable = Enumerable.Range(0, groups.Count).Except(mandatory).ToArray();
        if (selectable.Length < kFree) { return null; }
        var selection = Enumerable.Range(0, kFree).ToArray();
        var z = new Interval[rank];
        var zHull = new Interval[rank];
        var inverseBounds = inverse.Select(row => row.Select(x => x.Enclose()).ToArray()).ToArray();
        var rhs = new Interval[rank];
        var columns = new (int Index, Interval Value)[rank][];
        var liftBounds = new Interval[kFree, kFree];
        for (int j = 0, fixedIndex = 0; j < rank; j++)
        {
            if (freeColumns.Contains(j)) { continue; }
            var (weight, value) = groups[mandatory[fixedIndex]];
            z[j] = weight[j].Sign < 0 ? new(-value.High, -value.Low) : value;
            columns[kFree + fixedIndex] = [(j, Interval.One)];
            rhs[kFree + fixedIndex++] = z[j];
        }
        double qRadius = 0;
        int tested = 0, independent = 0;
        do
        {
            if (++tested > maximumBases)
            {
                Diagnostic += $" Incomplete comparison enumeration after {maximumBases} bases ({count} contacts, rank {rank}, choose {kFree} of {selectable.Length}).";
                return null;
            }
            Charge((long)kFree * kFree * kFree + (long)rank * rank);
            int[] chosen = selection.Select(i => selectable[i]).ToArray();
            Rational[][] matrix = chosen.Select(i => freeColumns.Select(j => groups[i].Coefficients[j]).ToArray()).ToArray();
            if (InvertComparisonBasis(matrix) is not { } lift) { continue; }
            independent++;
            for (int j = 0; j < kFree; j++)
            {
                Interval value = default;
                for (int l = 0; l < kFree; l++)
                {
                    Interval enclosed = liftBounds[j, l] = lift[j][l].Enclose();
                    value += enclosed * groups[chosen[l]].Values;
                }
                z[freeColumns[j]] = value;
            }
            for (int j = 0; j < kFree; j++)
            {
                columns[j] = Enumerable.Range(0, kFree).Where(i => !lift[i][j].IsZero)
                    .Select(i => (freeColumns[i], liftBounds[i, j])).ToArray();
                rhs[j] = groups[chosen[j]].Values;
            }
            for (int j = 0; j < rank; j++)
            { zHull[j] = new(System.Math.Min(zHull[j].Low, z[j].Low), System.Math.Max(zHull[j].High, z[j].High)); }
            qRadius = System.Math.Max(qRadius, ComparisonBoxRadius(columns, rhs, inverseBounds));
        } while (NextCombination(selection, selectable.Length));
        if (independent == 0) { return null; }

        Measure?.Invoke("Comparison basis bounds", WorkUsed);
        // x is in the mass ball about q0/4 of radius 3*||q0||/4 + defect.
        // Project its center and residual onto each published observable.
        Rational quarter = Rational.FromDouble(0.25);
        Rational ball = Rational.FromDouble(qRadius) * Rational.FromDouble(0.75) + defect;
        stage = "impulse contraction";
        var (box, coordinates) = RefineComparisonImpulse(problem, center, rows, count, indices, gram, coefficients, tails,
            inverse, inverseBounds, zHull, quarter, ball, Minimum(preliminaryRadius, Rational.FromDouble(qRadius) + defect), cap, mu);
        Measure?.Invoke("Impulse contraction", WorkUsed);
        var shift = new Rational[3];
        Rational impulse = VectorNorm(box);
        bool project = count == 12 && rank == 27;
        if (project)
        {
            // Orthogonal to the selected span only the original-row tails
            // and the seed residual remain. Their mass norm is <= defect.
            zHull = coordinates;
            ball = defect;
            quarter = Rational.One;
            for (int j = 0; j < 3; j++)
            {
                double middle = FrozenCoulombRoot.Middle(box[j]);
                shift[j] = Rational.FromDouble(middle);
                box[j] -= Interval.Point(middle);
            }
            impulse = VectorNorm(box);
        }
        stage = "velocity enclosure";
        var displaced = new Interval[center.Length];
        Charge((long)center.Length * rank * (rank + 1));
        var responseColumn = new Interval[rank];
        for (int i = 0; i < displaced.Length; i++)
        {
            for (int j = 0; j < rank; j++) { responseColumn[j] = response[indices[j]][i].Enclose(); }
            for (int j = 0; j < rank; j++)
            {
                Interval observable = default;
                for (int l = 0; l < rank; l++) { observable += responseColumn[l] * inverseBounds[l][j]; }
                displaced[i] += observable * zHull[j];
            }
        }
        Rational[]? velocityShift = null;
        if (project)
        {
            Charge(displaced.Length);
            velocityShift = new Rational[displaced.Length];
            for (int j = 0; j < displaced.Length; j++)
            {
                double mid = FrozenCoulombRoot.Middle(displaced[j]);
                velocityShift[j] = Rational.FromDouble(mid);
                displaced[j] -= Interval.Point(mid);
            }
        }
        // Restricting to the bilateral nullspace cannot increase a dual
        // norm. If the three projected solves per body cannot fit, bound
        // the full angular block by its trace, retaining every component.
        bool projectAngular = 3L * problem.InverseMasses.Length * problem.Equalities * problem.Equalities
            <= workLimit - WorkUsed;
        Rational linear = default, angular = default, totalMass = default;
        for (int i = 0; i < problem.InverseMasses.Length; i++)
        {
            Rational inverseMass = problem.InverseMasses[i], mass = Rational.One / inverseMass;
            totalMass += mass;
            linear = Rational.Max(linear, quarter * VectorNorm(displaced.AsSpan(6 * i, 3)) + ball * inverseMass.SqrtUpper());
            Rational angularNorm;
            if (projectAngular) { angularNorm = problem.AngularDualNorm(i); }
            else
            {
                Charge(3);
                var block = problem.InverseInertias[i];
                angularNorm = (block[0] + block[3] + block[5]).SqrtUpper();
            }
            angular = Rational.Max(angular,
                quarter * VectorNorm(displaced.AsSpan(6 * i + 3, 3)) + ball * angularNorm);
        }
        Measure?.Invoke("Velocity bounds", WorkUsed);
        if (!project) { impulse = Minimum(impulse, (Rational.FromDouble(qRadius) + defect) * totalMass.SqrtUpper()); }
        return (linear, angular, impulse, tested, shift, velocityShift);
    }

    private double ComparisonBoxRadius((int Index, Interval Value)[][] columns, Interval[] rhs, Interval[][] metric)
    {
        int n = columns.Length;
        Charge((long)3 * n * n + (long)n * columns.Sum(col => col.Length) * 2);
        // RefineComparison bounds n by its 36-row admission limit.
        Span<Interval> center = stackalloc Interval[n];
        center.Clear();
        Span<Interval> halfWidth = stackalloc Interval[n];
        for (int i = 0; i < n; i++)
        {
            Interval midpoint = Interval.Point(FrozenCoulombRoot.Middle(rhs[i]));
            halfWidth[i] = Interval.Point((rhs[i] - midpoint).AbsoluteMaximum);
            foreach (var (index, value) in columns[i]) { center[index] += value * midpoint; }
        }
        Interval squared = default;
        Span<Interval> metricCenter = stackalloc Interval[n];
        metricCenter.Clear();
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++) { metricCenter[i] += metric[i][j] * center[j]; }
            squared += center[i] * metricCenter[i];
        }
        Span<Interval> mapped = stackalloc Interval[n];
        for (int i = 0; i < n; i++)
        {
            Interval cross = default;
            foreach (var (index, value) in columns[i]) { cross += value * metricCenter[index]; }
            squared += Interval.Two * halfWidth[i] * Interval.Point(cross.AbsoluteMaximum);
            for (int j = 0; j < n; j++)
            {
                mapped[j] = default;
                foreach (var (index, value) in columns[i]) { mapped[j] += metric[j][index] * value; }
            }
            for (int j = 0; j < n; j++)
            {
                Interval term = default;
                foreach (var (index, value) in columns[j]) { term += mapped[index] * value; }
                squared += halfWidth[i] * halfWidth[j] * Interval.Point(term.AbsoluteMaximum);
            }
        }
        return new Interval(0, System.Math.Max(0, squared.High)).SquareRoot().High;
    }

    // Project the observable onto the comparison span. In its orthogonal
    // remainder, momentum contains only the exact centre defect and row tails.
    // Independent tangent coordinates also admit the B2.1 force/slip contraction.
    private (Interval[] Impulse, Interval[] Coordinates) RefineComparisonImpulse(FrozenRows problem, Rational[] center, int[] rows, int count,
        int[] basis, Rational[][] gram, Rational[][] coefficients, Rational[] tails, Rational[][] inverse,
        Interval[][] inverseBounds, Interval[] q0, Rational quarter, Rational ball, Rational motion, Rational cap, Rational mu)
    {
        int rank = basis.Length, n = rows.Length;
        Charge((long)3 * n * rank * rank + (long)rank * n * rank);
        Rational[][] gramColumns = Enumerable.Range(0, n).Select(i => basis.Select(b => gram[b][i]).ToArray()).ToArray();
        Rational[] reducedOffset = Difference(center, problem.BilateralVelocity);
        var centerCoordinates = basis.Select(i => problem.At(rows[i], reducedOffset)).ToArray();
        Interval[] coordinates = Enumerable.Range(0, rank).Select(j => Expand(
            quarter.Enclose() * q0[j], ball * gram[basis[j]][basis[j]].SqrtUpper())).ToArray();
        var singleTangents = new List<(int Coordinate, Interval ZeroSlip, Interval MomentumOffset)>();
        for (int j = 0; j < rank; j++)
        {
            int[] uses = Enumerable.Range(0, n).Where(i => !coefficients[i][j].IsZero).ToArray();
            if (uses.Length != 1 || uses[0] < count) { continue; }
            int row = uses[0];
            Rational[] direction = inverse[j];
            Rational[] projections = Enumerable.Range(0, n).Select(i =>
                Dot(direction, gramColumns[i]) - coefficients[i][j]).ToArray();
            Rational error = ContactForceRadius(projections);
            singleTangents.Add((j, Expand((-problem.At(rows[row], center)).Enclose(), tails[row] * motion),
                Expand(Dot(direction, centerCoordinates).Enclose(), error)));
        }
        var bands = new List<AxleBand>();
        if ((count, rank) is (8, 16) or (12, 27))
        {
            // Coefficients of actual contact forces in the comparison basis:
            // G^-1 (z + centerCoordinates), less original-row remainder forces.
            Charge((long)rank * rank * (n + 2));
            var momentum = new Interval[rank];
            for (int j = 0; j < rank; j++)
            {
                Rational[] projections = Enumerable.Range(0, n).Select(i =>
                    Dot(inverse[j], gramColumns[i]) - coefficients[i][j]).ToArray();
                momentum[j] = Expand(Dot(inverse[j], centerCoordinates).Enclose(),
                    ContactForceRadius(projections) + motion * inverse[j][j].SqrtUpper());
            }
            var zeros = Enumerable.Range(0, n).Select(i => Expand(
                ((i < count ? problem.Target[rows[i]] : default) - problem.At(rows[i], center)).Enclose(),
                tails[i] * motion)).ToArray();
            var contraction = count == 8 ? ContractPairs(coefficients, momentum, zeros, mu.Enclose())
                : ContractCarriers(coefficients, momentum, zeros, mu.Enclose(), bands);
            if (contraction is null) { bands.Clear(); }
            if (contraction is { } contracted)
            {
                for (int j = 0; j < rank; j++) { coordinates[j] = IntersectBounds(coordinates[j], contracted[j]); }
            }
        }
        for (int sweep = 0; sweep < (count == 12 ? 8 : 2); sweep++)
        {
            Charge((long)rank * singleTangents.Count);
            var tightened = (Interval[])coordinates.Clone();
            foreach (var (coordinate, zeroSlip, momentumOffset) in singleTangents)
            {
                Interval force = momentumOffset;
                for (int j = 0; j < rank; j++)
                {
                    if (j != coordinate) { force += inverseBounds[coordinate][j] * coordinates[j]; }
                }
                Interval zeroForce = (default(Interval) - force).DividePositive(inverseBounds[coordinate][coordinate]);
                Interval prior = coordinates[coordinate];
                Interval result = new(System.Math.Max(prior.Low, System.Math.Min(zeroSlip.Low, zeroForce.Low)),
                    System.Math.Min(prior.High, System.Math.Max(zeroSlip.High, zeroForce.High)));
                if (!result.IsFinite) { throw new ArithmeticException("Comparison momentum and slip do not resolve a common enclosure."); }
                tightened[coordinate] = result;
            }
            coordinates = tightened;
        }

        var impulse = new Interval[3];
        var translation = new Rational[center.Length];
        Rational[] freeOffset = Difference(center, problem.Free);
        for (int axis = 0; axis < 3; axis++)
        {
            Rational centerMomentum = default;
            for (int i = axis; i < translation.Length; i += 6)
            {
                translation[i] = Rational.One;
                centerMomentum += freeOffset[i] / problem.InverseMasses[i / 6];
            }
            Rational[] rawProjection = rows.Select(row => problem.At(row, translation)).ToArray();
            Rational[] basisProjection = basis.Select(i => rawProjection[i]).ToArray();
            Rational[] inSpan = inverse.Select(row => Dot(row, basisProjection)).ToArray();
            var remainderProjection = Enumerable.Range(0, n).Select(i =>
                rawProjection[i] - Dot(inSpan, gramColumns[i])).ToArray();
            Interval observed = Expand((Dot(inSpan, centerCoordinates) - centerMomentum).Enclose(),
                ContactForceRadius(remainderProjection));
            var weight = inSpan.Select(x => x.Enclose()).ToArray();
            foreach (var band in bands)
            {
                Charge(12);
                int l = band.Left, r = band.Right;
                Interval left = weight[l] * band.LeftLoaded + weight[r] * coordinates[r];
                Interval right = weight[l] * coordinates[l] + weight[r] * band.RightLoaded;
                Interval either = new(System.Math.Min(left.Low, right.Low), System.Math.Max(left.High, right.High));
                observed += IntersectBounds(either, weight[l] * coordinates[l] + weight[r] * coordinates[r]);
                // Invertibility of the transform precludes a repeated unit spin row.
                weight[l] = weight[r] = default;
            }
            for (int j = 0; j < rank; j++) { observed += weight[j] * coordinates[j]; }
            impulse[axis] = observed;
            for (int i = axis; i < translation.Length; i += 6) { translation[i] = default; }
        }
        return (impulse, coordinates);

        Rational ContactForceRadius(Rational[] projections)
        {
            Rational bound = default;
            for (int i = 0; i < count; i++)
            {
                Rational a = projections[count + 2 * i], b = projections[count + 2 * i + 1];
                bound = Rational.Max(bound, projections[i].Abs() + mu * (a * a + b * b).SqrtUpper());
            }
            return cap * bound;
        }
    }

    private static Interval Expand(Interval center, Rational radius)
    {
        double upper = radius.UpperDouble();
        return center + new Interval(-upper, upper);
    }

    private static Rational Dot(Rational[] a, Rational[] b)
    {
        Rational sum = default;
        for (int i = 0; i < a.Length; i++) { sum += a[i] * b[i]; }
        return sum;
    }

    private int[] ChooseComparisonBasis(Rational[][] gram)
    {
        int n = gram.Length;
        Charge((long)n * n * n);
        double[] norm = Enumerable.Range(0, n).Select(i => System.Math.Sqrt(gram[i][i].ToDouble())).ToArray();
        var scaled = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            { scaled[i, j] = norm[i] > 0 && norm[j] > 0 ? gram[i][j].ToDouble() / norm[i] / norm[j] : 0; }
        }
        var indices = new List<int>();
        var usedRows = new bool[n];
        while (indices.Count < n)
        {
            int pivot = -1;
            // This rank tolerance only proposes rows. Every discarded coefficient
            // difference is measured by the exact original Gram in RefineComparison.
            double largest = 1e-12;
            for (int i = 0; i < n; i++)
            {
                if (!usedRows[i] && scaled[i, i] > largest) { pivot = i; largest = scaled[i, i]; }
            }
            if (pivot < 0) { break; }
            indices.Add(pivot);
            usedRows[pivot] = true;
            for (int i = 0; i < n; i++)
            {
                if (usedRows[i]) { continue; }
                for (int j = 0; j < n; j++)
                {
                    if (!usedRows[j]) { scaled[i, j] -= scaled[i, pivot] * scaled[pivot, j] / largest; }
                }
            }
        }
        return indices.ToArray();
    }

    private Rational ComparisonCoefficient(Rational exact)
    {
        double value = exact.ToDouble();
        if (!double.IsFinite(value)) { return exact; }
        for (int denominator = 1; denominator <= 256; denominator++)
        {
            Charge(1);
            double numerator = System.Math.Round(value * denominator);
            if (System.Math.Abs(value - numerator / denominator) <= 1e-11 * System.Math.Max(1, System.Math.Abs(value)))
            { return Rational.FromDouble(numerator) / Rational.FromDouble(denominator); }
        }
        return exact;
    }

    private static Rational[] Unit(int n, int i)
    {
        var row = new Rational[n];
        row[i] = Rational.One;
        return row;
    }

    private static bool SameRow(Rational[] a, Rational[] b)
    {
        for (int i = 0; i < a.Length; i++)
        {
            if (!(a[i] - b[i]).IsZero) { return false; }
        }
        return true;
    }

    private static Rational[][]? InvertComparisonBasis(Rational[][] rows)
    {
        int n = rows.Length;
        var result = Enumerable.Range(0, n).Select(i => Unit(n, i)).ToArray();
        for (int i = 0; i < n; i++)
        {
            int pivot = i;
            while (pivot < n && rows[pivot][i].IsZero) { pivot++; }
            if (pivot == n) { return null; }
            (rows[i], rows[pivot]) = (rows[pivot], rows[i]);
            (result[i], result[pivot]) = (result[pivot], result[i]);
            Rational scale = rows[i][i];
            for (int j = 0; j < n; j++) { rows[i][j] /= scale; result[i][j] /= scale; }
            for (int k = 0; k < n; k++)
            {
                Rational multiplier = rows[k][i];
                if (k == i || multiplier.IsZero) { continue; }
                for (int j = 0; j < n; j++)
                { rows[k][j] -= rows[i][j] * multiplier; result[k][j] -= result[i][j] * multiplier; }
            }
        }
        return result;
    }

    private static bool NextCombination(int[] selection, int count)
    {
        for (int i = selection.Length - 1; i >= 0; i--)
        {
            if (selection[i] == count - selection.Length + i) { continue; }
            selection[i]++;
            for (int j = i + 1; j < selection.Length; j++) { selection[j] = selection[j - 1] + 1; }
            return true;
        }
        return false;
    }

    private static Rational VectorNorm(ReadOnlySpan<Interval> vector)
    {
        Rational squared = default;
        foreach (Interval interval in vector)
        {
            Rational value = Rational.FromDouble(interval.AbsoluteMaximum);
            squared += value * value;
        }
        return squared.SqrtUpper();
    }
}
