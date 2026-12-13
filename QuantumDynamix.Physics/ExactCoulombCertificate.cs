using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Physics;

// The binary64 rows and data of one frozen discrete problem are treated as exact inputs.
// An ordinary numerical solve proposes a working set. Exact algebra then certifies an
// admissible frictionless or sticking witness and a sufficient all-solutions bound.
internal sealed partial class ExactCoulombCertificate(int workLimit)
{
    private int used;
    private string? comparisonReason;
    private string stage = "bilateral elimination";
    internal Action<string, int>? Measure { get; init; }

    internal int WorkUsed => used;
    internal string? Diagnostic { get; private set; }
    internal bool MayTrySticking { get; private set; }
    internal bool FoundDistinctMotion { get; private set; }
    private double[]? RecoveredNormalSeed { get; set; }
    private int Violation { get; set; }
    private bool RemoveViolation { get; set; }
    private bool Dependent { get; set; }

    internal CertifiedImpulseData? Verify(MultibodySystem system,
        double[] free, double[,] normals, double[,] tangents, int equalities, double[] lower, double[] approximateImpulses,
        double coefficient, ContactSolverSettings settings, bool trySticking = false,
        Action<ExactNormalWitness[]>? inspect = null)
    {
        var problem = new FrozenRows(this, system, free, normals, tangents, equalities, lower);
        int[] active = PositiveNormals(approximateImpulses, equalities);
        return VerifyWorkingSet(problem, active, coefficient, settings, trySticking, inspect);
    }

    internal CertifiedImpulseData? Recover(MultibodySystem system,
        double[] free, double[,] normals, double[,] tangents, int equalities, double[] lower, double[] approximateImpulses,
        double coefficient, ContactSolverSettings settings, Action<string>? inspectRegime = null,
        double[]? approximateVelocity = null)
    {
        var problem = new FrozenRows(this, system, free, normals, tangents, equalities, lower);
        Measure?.Invoke("Bilateral elimination", used);
        // A full sliding hull needs a reduced solve for every contact row.
        // Comparison also needs three bilateral solves per angular block.
        // If the combined solve charges cannot fit, try exclusion first.
        long allRows = 3L * (problem.NormalCount - equalities);
        bool comparisonFirst = approximateVelocity is not null &&
            (allRows + free.Length / 2) * equalities * equalities > workLimit - used;
        if (comparisonFirst)
        {
            stage = "strict comparison";
            var bounded = VerifyComparison(problem, system, approximateVelocity!, approximateImpulses, coefficient, settings);
            if (bounded.HasValue) { return bounded; }
            comparisonReason = $"Initial comparison through {stage} used {used} units. {Diagnostic}";
            inspectRegime?.Invoke(comparisonReason ?? "Initial comparison inconclusive.");
        }
        stage = "working sets";
        int[] seed = PositiveNormals(approximateImpulses, equalities);
        // These are candidate regimes only. Exact admission still checks every original row.
        // A failed or exhausted search supplies no infeasibility or nonuniqueness proof.
        var pending = new Queue<(int[] Active, bool Sticking, int LastAdded)>();
        var visited = new HashSet<string>(StringComparer.Ordinal);
        var sliding = new List<(int[] Active, double[] Normal)>();
        pending.Enqueue((seed, false, -1));
        while (pending.TryDequeue(out var trial))
        {
            Charge(1);
            if (!visited.Add($"{trial.Sticking}:{string.Join(",", trial.Active)}")) { continue; }
            var proof = VerifyWorkingSet(problem, trial.Active, coefficient, settings, trial.Sticking);
            if (inspectRegime is not null)
            {
                inspectRegime($"{(trial.Sticking ? "sticking" : "normal-only")} [{string.Join(", ", trial.Active.Select(i => i - equalities))}] {Diagnostic ?? "certified"}");
            }
            if (proof.HasValue) { return proof; }
            if (Violation >= 0)
            {
                int[] corrected = RemoveViolation ? trial.Active.Where(i => i != Violation).ToArray()
                    : trial.Active.Append(Violation).Order().ToArray();
                pending.Enqueue((corrected, trial.Sticking, RemoveViolation ? -1 : Violation));
            }
            else if (Dependent && trial.LastAdded >= 0)
            {
                // A dependent row may have a different target. Exchange the newly added
                // normal with each earlier normal rather than discarding its inequality.
                foreach (int remove in trial.Active)
                {
                    if (remove != trial.LastAdded)
                    { pending.Enqueue((trial.Active.Where(i => i != remove).ToArray(), trial.Sticking, -1)); }
                }
            }
            else if (!trial.Sticking && MayTrySticking)
            {
                pending.Enqueue((trial.Active, true, -1));
                if (RecoveredNormalSeed is { } proposed) { sliding.Add((trial.Active, proposed)); }
            }
        }
        stage = "sliding recovery";
        var slidingProof = RecoverSliding(problem, sliding, coefficient, settings);
        if (slidingProof.HasValue || FoundDistinctMotion || approximateVelocity is null) { return slidingProof; }
        if (comparisonFirst)
        {
            Diagnostic = comparisonReason ?? Diagnostic;
            return null;
        }
        Measure?.Invoke("Working sets and sliding", used);
        stage = "strict comparison";
        return VerifyComparison(problem, system, approximateVelocity, approximateImpulses, coefficient, settings);
    }

    private static int[] PositiveNormals(double[] approximateImpulses, int equalities) =>
        Enumerable.Range(equalities, approximateImpulses.Length - equalities).Where(i => approximateImpulses[i] > 0).ToArray();

    private CertifiedImpulseData? VerifyWorkingSet(FrozenRows problem, int[] active, double coefficient,
        ContactSolverSettings settings, bool trySticking, Action<ExactNormalWitness[]>? inspect = null)
    {
        MayTrySticking = false;
        RecoveredNormalSeed = null;
        Diagnostic = null;
        Violation = -1;
        RemoveViolation = Dependent = false;
        int columns = problem.Free.Length;
        int count = problem.NormalCount, equalities = problem.Equalities;
        if (trySticking)
        { active = ExtendWithStickingRows(problem, active); }
        Rational[][] rows = problem.Rows;
        Rational[] rhs = problem.Target;
        Rational[] freeVelocity = problem.Free;
        Rational[] velocity = (Rational[])problem.BilateralVelocity.Clone();
        Rational[][] inverse = problem.InverseInertias;
        Rational[] inverseMass = problem.InverseMasses;
        Rational[][] response = active.Select(problem.ReducedResponse).ToArray();
        var gram = FactoredResponse(problem, active, response);
        if (gram is null)
        {
            Dependent = true;
            return Reject("The proposed working set is not independent in the exact frozen equations.");
        }
        Rational[] activeImpulse = Solve(gram, active.Select(i => rhs[i] - problem.At(i, problem.BilateralVelocity)).ToArray());
        var impulses = new Rational[rows.Length];
        for (int i = 0; i < active.Length; i++)
        {
            impulses[active[i]] = activeImpulse[i];
            Add(velocity, response[i], activeImpulse[i]);
        }
        int negativeImpulse = -1, violatedSlack = -1;
        var slacks = new Rational[count];
        var witnesses = inspect is null ? null : new ExactNormalWitness[count - equalities];
        for (int i = 0; i < count; i++)
        {
            Rational slack = slacks[i] = problem.At(i, velocity) - rhs[i];
            if (i < equalities) { continue; }
            if (impulses[i].Sign < 0 && (negativeImpulse < 0 || (impulses[i] - impulses[negativeImpulse]).Sign < 0))
            { negativeImpulse = i; }
            if (slack.Sign < 0 && (violatedSlack < 0 || (slack - slacks[violatedSlack]).Sign < 0))
            { violatedSlack = i; }
            if (witnesses is not null)
            {
                int t = count + 2 * (i - equalities);
                witnesses[i - equalities] = new(Array.IndexOf(active, i) >= 0, slack.ToDouble(), slack.Sign,
                    slack.Sign < 0 ? slack.ExactText() : null, impulses[i].ToDouble(), impulses[i].Sign,
                    impulses[t].ToDouble(), impulses[t + 1].ToDouble());
            }
        }
        if (witnesses is not null) { inspect!(witnesses); }
        if (negativeImpulse >= 0)
        {
            Violation = negativeImpulse;
            RemoveViolation = true;
            return Reject($"Exact verification found a negative impulse at proposed active normal row {negativeImpulse - equalities}.");
        }
        if (violatedSlack >= 0)
        {
            if (!active.Contains(violatedSlack)) { Violation = violatedSlack; }
            return Reject($"The recovered witness fails exact normal complementarity at row {violatedSlack - equalities}.");
        }

        Rational mu = Rational.FromDouble(coefficient);
        Rational muSquared = mu * mu;
        Rational deltaMassNorm = default;
        bool needsTranslationBound = false;
        var unusedTight = new List<int>();
        for (int i = 0; i < count; i++)
        {
            Rational slack = slacks[i];
            if (i < equalities)
            {
                if (!slack.IsZero) { return Reject($"The recovered witness fails exact bilateral equation {i}."); }
                // Internal bilateral rows must do no virtual work under a common translation.
                for (int axis = 0; axis < 3; axis++)
                {
                    Rational sum = default;
                    for (int body = 0; body < inverseMass.Length; body++) { sum += rows[i][6 * body + axis]; }
                    if (!sum.IsZero) { return Reject($"Bilateral row {i} does not cancel under common translation."); }
                }
                continue;
            }
            if (slack.Sign < 0 || !impulses[i].IsZero && !slack.IsZero)
            { return Reject($"The recovered witness fails exact normal complementarity at row {i - equalities}."); }
            int t = count + 2 * (i - equalities);
            Rational slipX = problem.At(t, velocity), slipY = problem.At(t + 1, velocity);
            Rational t1 = impulses[t], t2 = impulses[t + 1];
            Rational radius = mu * impulses[i];
            if ((radius * radius - t1 * t1 - t2 * t2).Sign < 0)
            { return Reject($"The recovered sticking witness fails the exact Coulomb disk or stick condition at contact row {i - equalities}."); }
            if (!radius.IsZero && (!slipX.IsZero || !slipY.IsZero))
            {
                MayTrySticking = !trySticking;
                if (MayTrySticking) { RecoveredNormalSeed = impulses[equalities..count].Select(x => x.ToDouble()).ToArray(); }
                return Reject($"The recovered witness has nonzero slip on positive-friction support row {i - equalities}.");
            }
            Rational slipSquared = slipX * slipX + slipY * slipY;
            needsTranslationBound |= (slack * slack - muSquared * slipSquared).Sign < 0;
            // The exact sticking witness may need a tangential impulse. Its extra term in
            // the uniqueness proof is bounded by this coefficient times ||u-u0||_M.
            if (!t1.IsZero) { deltaMassNorm += t1.Abs() * problem.At(t, ApplyInverse(rows[t], inverse, inverseMass)).SqrtUpper(); }
            if (!t2.IsZero) { deltaMassNorm += t2.Abs() * problem.At(t + 1, ApplyInverse(rows[t + 1], inverse, inverseMass)).SqrtUpper(); }
            if (slack.IsZero && impulses[i].IsZero) { unusedTight.Add(i); }
        }

        Rational linearRadius = default, angularRadius = default, totalMass = default;
        foreach (Rational inv in inverseMass) { totalMass += Rational.One / inv; }
        if (needsTranslationBound)
        {
            var deficits = new Rational[count - equalities];
            for (int i = equalities; i < count; i++)
            {
                int t = count + 2 * (i - equalities);
                Rational sx = problem.At(t, velocity), sy = problem.At(t + 1, velocity);
                deficits[i - equalities] = mu * (sx * sx + sy * sy).SqrtUpper() - slacks[i];
            }
            if (!TryTranslationBound(problem, velocity, mu, deficits, totalMass, deltaMassNorm, out Rational bounded))
            { return Reject("The verified sticking witness has no certified all-solutions bound for the original cone constraints."); }
            deltaMassNorm = bounded;
        }
        for (int body = 0; body < inverseMass.Length; body++)
        {
            if (deltaMassNorm.IsZero) { continue; }
            linearRadius = Rational.Max(linearRadius, deltaMassNorm * inverseMass[body].SqrtUpper());
            angularRadius = Rational.Max(angularRadius, deltaMassNorm * (inverse[body][0] + inverse[body][3] + inverse[body][5]).SqrtUpper());
        }
        var rounded = new double[columns];
        double linearPublication = 0, angularPublication = 0;
        for (int i = 0; i < columns; i += 6)
        {
            if (!TryPublish(velocity.AsSpan(i, 3), rounded.AsSpan(i, 3), linearRadius,
                    settings.VelocityTolerance, out double linear)
                || !TryPublish(velocity.AsSpan(i + 3, 3), rounded.AsSpan(i + 3, 3), angularRadius,
                    settings.Joints.AngularConstraints.AngularVelocityTolerance, out double angular))
            { return Reject("The rounding-inclusive velocity diameter exceeds the motion tolerance."); }
            linearPublication = System.Math.Max(linearPublication, linear);
            angularPublication = System.Math.Max(angularPublication, angular);
        }
        double[] resultant = new double[3];
        Rational resultantRadius = deltaMassNorm.IsZero ? default : totalMass.SqrtUpper() * deltaMassNorm;
        var total = new Rational[3];
        for (int axis = 0; axis < 3; axis++)
        {
            for (int body = 0; body < inverseMass.Length; body++)
            { total[axis] += (velocity[6 * body + axis] - freeVelocity[6 * body + axis]) / inverseMass[body]; }
        }
        bool measurableResultant = TryPublish(total, resultant, resultantRadius,
            settings.ImpulseTolerance, out double resultantPublication);

        CoulombReactionEvidence reactions = CoulombReactionEvidence.Unresolved;
        // With a zero tangential witness, changing dependent normal multipliers preserves the disk.
        foreach (int unused in deltaMassNorm.IsZero && !trySticking ? unusedTight : [])
        {
            var coefficients = Solve(gram, response.Select(row => problem.At(unused, row)).ToArray());
            // Add eps at the unused tight contact and subtract eps times these coefficients
            // from the selected set. Strict positivity gives a nonzero admissible interval.
            bool admissible = true;
            for (int i = 0; i < active.Length; i++)
            {
                if (active[i] >= equalities && coefficients[i].Sign > 0 && activeImpulse[i].IsZero)
                { admissible = false; break; }
            }
            if (!admissible) { continue; }
            Rational[] difference = (Rational[])problem.ReducedResponse(unused).Clone();
            for (int i = 0; i < active.Length; i++) { Add(difference, response[i], -coefficients[i]); }
            if (difference.All(value => value.IsZero)) { reactions = CoulombReactionEvidence.Indeterminate; break; }
        }
        return new(rounded, measurableResultant ? new(resultant[0], resultant[1], resultant[2]) : null, reactions,
            deltaMassNorm.IsZero, linearPublication, angularPublication,
            measurableResultant ? resultantPublication : null);

        CertifiedImpulseData? Reject(string reason)
        {
            Diagnostic = reason;
            return null;
        }
    }

    private CertifiedImpulseData? RecoverSliding(FrozenRows problem, List<(int[] Active, double[] Normal)> proposals,
        double coefficient, ContactSolverSettings settings)
    {
        int contactCount = problem.NormalCount - problem.Equalities;
        if (proposals.Count == 0 || contactCount == 0) { return null; }
        int[] rowMap = new int[3 * contactCount];
        for (int i = 0; i < contactCount; i++)
        {
            rowMap[3 * i] = problem.Equalities + i;
            rowMap[3 * i + 1] = problem.NormalCount + 2 * i;
            rowMap[3 * i + 2] = problem.NormalCount + 2 * i + 1;
        }
        var free = new Interval[rowMap.Length];
        for (int i = 0; i < rowMap.Length; i++)
        { free[i] = (problem.At(rowMap[i], problem.BilateralVelocity) - problem.Target[rowMap[i]]).Enclose(); }
        var response = new Interval[rowMap.Length, rowMap.Length];
        var columns = new HashSet<int>();
        if (!problem.JointsCloseExactly(verifyTranslation: false)) { return null; }
        var solutions = new List<Interval[]>();
        // Exact duplicate normals can exchange their reaction support. Preserve both
        // tangents and verify each exchanged regime with its own cone equations.
        var alternatives = new List<(int[] Active, double[] Normal)>(proposals);
        foreach (var (rows, normal) in proposals)
        {
            foreach (int removed in rows)
            {
                for (int replacement = problem.Equalities; replacement < problem.NormalCount; replacement++)
                {
                    Charge(1);
                    if (rows.Contains(replacement) || !problem.SameNormal(removed, replacement)) { continue; }
                    double[] shifted = (double[])normal.Clone();
                    shifted[replacement - problem.Equalities] = shifted[removed - problem.Equalities];
                    shifted[removed - problem.Equalities] = 0;
                    alternatives.Add((rows.Where(row => row != removed).Append(replacement).Order().ToArray(), shifted));
                }
            }
        }
        foreach (var (rows, normal) in alternatives)
        {
            int[] active = rows.Select(i => i - problem.Equalities).ToArray();
            bool[] choice = new bool[active.Length];
            for (int i = 0; i < active.Length; i++)
            {
                for (int channel = 0; channel < 3; channel++)
                {
                    int column = 3 * active[i] + channel;
                    if (!columns.Add(column)) { continue; }
                    var reduced = problem.ReducedResponse(rowMap[column]);
                    for (int b = 0; b < problem.Equalities; b++)
                    { if (!problem.At(b, reduced).IsZero) { return null; } }
                    for (int j = 0; j < rowMap.Length; j++)
                    { response[j, column] = problem.At(rowMap[j], reduced).Enclose(); }
                }
            }
            for (int i = 0; i < active.Length; i++)
            {
                int xRow = 3 * active[i] + 1, yRow = xRow + 1;
                double sx = FrozenCoulombRoot.Middle(free[xRow]), sy = FrozenCoulombRoot.Middle(free[yRow]);
                foreach (int j in active)
                {
                    sx += FrozenCoulombRoot.Middle(response[xRow, 3 * j]) * normal[j];
                    sy += FrozenCoulombRoot.Middle(response[yRow, 3 * j]) * normal[j];
                }
                choice[i] = double.Hypot(sx, sy) > settings.VelocityTolerance;
            }
            bool[] implied = Enumerable.Range(problem.Equalities, contactCount)
                .Select(row => rows.Any(candidate => candidate != row && problem.SameNormal(candidate, row))).ToArray();
            foreach (bool[] regime in new[] { choice, Enumerable.Repeat(true, active.Length).ToArray() })
            {
                if (!regime.Any(value => value)) { continue; }
                if (FrozenCoulombRoot.VerifyBranch(free, response, active, regime, normal, coefficient, Charge, implied) is not { } root)
                { continue; }
                Interval[] velocity = problem.BilateralVelocity.Select(v => v.Enclose()).ToArray();
                for (int i = 0; i < active.Length; i++)
                {
                    for (int channel = 0; channel < 3; channel++)
                    {
                        var reduced = problem.ReducedResponse(rowMap[3 * active[i] + channel]);
                        for (int j = 0; j < velocity.Length; j++)
                        { velocity[j] += reduced[j].Enclose() * root[3 * i + channel]; }
                    }
                }
                Diagnostic = "An admissible sliding root is certified. The full admissible motion and resultant bounds remain unresolved.";
                foreach (var previous in solutions)
                {
                    for (int j = 0; j < velocity.Length; j++)
                    {
                        double limit = j % 6 < 3 ? settings.VelocityTolerance : settings.Joints.AngularConstraints.AngularVelocityTolerance;
                        if ((previous[j] - velocity[j]).Low > limit || (velocity[j] - previous[j]).Low > limit)
                        {
                            FoundDistinctMotion = true;
                            Diagnostic = "Two existence-certified regimes have materially different post-impulse motion.";
                            return null;
                        }
                    }
                }
                solutions.Add(velocity);

                // A single uncoupled normal fixes p_n uniquely before the tangents are
                // solved. The resulting fixed Coulomb disk is monotone, so any two
                // admissible velocities have squared mass distance at most zero.
                if (contactCount == 1 && response[0, 0].Low > 0 && response[0, 1] == default && response[0, 2] == default)
                { return PublishSlidingMotion(problem, velocity, settings, unique: true); }
            }
        }
        if (solutions.Count == 0 || !problem.JointsCloseExactly(verifyTranslation: true)
            || !TryFiniteImpulseWindow(problem, rowMap, coefficient, out double normalUpper))
        { return null; }

        var motionResponse = new Interval[problem.Free.Length, rowMap.Length];
        for (int i = 0; i < rowMap.Length; i++)
        {
            Rational[] reduced = problem.ReducedResponse(rowMap[i]);
            for (int j = 0; j < problem.Equalities; j++)
            { if (!problem.At(j, reduced).IsZero) { return null; } }
            for (int j = 0; j < rowMap.Length; j++) { response[j, i] = problem.At(rowMap[j], reduced).Enclose(); }
            for (int j = 0; j < reduced.Length; j++) { motionResponse[j, i] = reduced[j].Enclose(); }
        }
        var tolerance = Enumerable.Range(0, problem.Free.Length).Select(j => (j % 6 < 3
            ? settings.VelocityTolerance : settings.Joints.AngularConstraints.AngularVelocityTolerance) / 4).ToArray();
        var hull = FrozenCoulombRoot.BoundAll(free, response, problem.BilateralVelocity.Select(x => x.Enclose()).ToArray(),
            motionResponse, solutions[0], tolerance, normalUpper, coefficient, Charge);
        return hull is null ? null : PublishSlidingMotion(problem, hull, settings, unique: false, witness: solutions[0]);
    }

    private bool TryFiniteImpulseWindow(FrozenRows problem, int[] rowMap, double friction, out double upper)
    {
        upper = 0;
        Rational mu = Rational.FromDouble(friction), worstDemand = default, mass = default;
        foreach (Rational inverse in problem.InverseMasses) { mass += Rational.One / inverse; }
        for (int i = 0; i < rowMap.Length; i += 3)
        {
            Rational sx = problem.At(rowMap[i + 1], problem.BilateralVelocity);
            Rational sy = problem.At(rowMap[i + 2], problem.BilateralVelocity);
            Rational demand = problem.Target[rowMap[i]] - problem.At(rowMap[i], problem.BilateralVelocity) + mu * (sx * sx + sy * sy).SqrtUpper();
            worstDemand = Rational.Max(worstDemand, demand);
        }
        var direction = new Rational[problem.Free.Length];
        Rational bestSlope = default;
        for (int axis = 0; axis < 3; axis++)
        {
            foreach (Rational sign in new[] { Rational.One, -Rational.One })
            {
                for (int j = axis; j < direction.Length; j += 6) { direction[j] = sign; }
                Rational? minimum = null;
                for (int i = 0; i < rowMap.Length; i += 3)
                {
                    Rational tx = problem.At(rowMap[i + 1], direction), ty = problem.At(rowMap[i + 2], direction);
                    Rational slope = problem.At(rowMap[i], direction) - mu * (tx * tx + ty * ty).SqrtUpper();
                    if (minimum is not { } prior || (slope - prior).Sign < 0) { minimum = slope; }
                }
                if (minimum is { } gamma) { bestSlope = Rational.Max(bestSlope, gamma); }
            }
            for (int j = axis; j < direction.Length; j += 6) { direction[j] = default; }
        }
        if (bestSlope.Sign <= 0 || worstDemand.Sign <= 0) { return false; }
        // For all admissible impulses let P=sum p_n, r=||u-u_b||_M. Complementarity
        // and friction give r^2 <= D P. Testing momentum along the certified
        // translation gives gamma P <= sqrt(mass) r because z is bilateral-null.
        // Eliminating r yields this independent upper bound for every solution.
        upper = (mass * worstDemand / (bestSlope * bestSlope)).UpperDouble();
        return upper > 0 && double.IsFinite(upper);
    }

    private static CertifiedImpulseData? PublishSlidingMotion(FrozenRows problem, Interval[] velocity, ContactSolverSettings settings,
        bool unique, Interval[]? witness = null)
    {
        // Publish the center of the verified root enclosure. A global hull's center
        // need not lie close to that root when several different regimes survive.
        var output = new double[velocity.Length];
        double linearRadius = 0, angularRadius = 0;
        var resultant = new Interval[3];
        for (int i = 0; i < output.Length; i += 6)
        {
            if (!PublishBox(velocity, witness ?? velocity, i, output, settings.VelocityTolerance, out double linear)
                || !PublishBox(velocity, witness ?? velocity, i + 3, output,
                    settings.Joints.AngularConstraints.AngularVelocityTolerance, out double angular)) { return null; }
            for (int axis = 0; axis < 3; axis++)
            {
                resultant[axis] += (velocity[i + axis] - problem.Free[i + axis].Enclose())
                    * (Rational.One / problem.InverseMasses[i / 6]).Enclose();
            }
            linearRadius = System.Math.Max(linearRadius, linear);
            angularRadius = System.Math.Max(angularRadius, angular);
        }
        var total = new double[3];
        bool publishLoad = PublishBox(resultant, resultant, 0, total, settings.ImpulseTolerance, out double error)
            && problem.JointsCloseExactly(verifyTranslation: true);
        return new(output, publishLoad ? new(total[0], total[1], total[2]) : null,
            CoulombReactionEvidence.Unresolved, unique, linearRadius, angularRadius, publishLoad ? error : null);
    }

    private static bool PublishBox(Interval[] hull, Interval[] witness, int offset,
        double[] output, double tolerance, out double radius)
    {
        var midpoint = new Rational[3];
        Rational squared = default;
        for (int j = 0; j < 3; j++)
        {
            Interval box = hull[offset + j], root = witness[offset + j];
            midpoint[j] = (Rational.FromDouble(root.Low) + Rational.FromDouble(root.High)) / Two;
            Rational error = Rational.Max((Rational.FromDouble(box.Low) - midpoint[j]).Abs(),
                (Rational.FromDouble(box.High) - midpoint[j]).Abs());
            squared += error * error;
        }
        return TryPublish(midpoint, output.AsSpan(offset, 3), squared.SqrtUpper(), tolerance, out radius);
    }

    // Eliminate the bilateral rows exactly once. Projected responses are cached only for
    // one frozen problem and are rebuilt when any geometry, state, load or target changes.
    private sealed class FrozenRows
    {
        private readonly ExactCoulombCertificate proof;
        private readonly int[] eliminationOrder;
        private readonly Rational[][] bilateralResponse;
        private readonly Rational[][] bilateralFactor;
        private readonly int[][] rowIndices;
        private readonly int[][] lower, upper, responseIndices;
        private readonly Dictionary<int, Rational[]> responses = new();

        internal FrozenRows(ExactCoulombCertificate proof, MultibodySystem system, double[] free,
            double[,] normals, double[,] tangents, int equalities, double[] targets)
        {
            this.proof = proof;
            Equalities = equalities;
            NormalCount = normals.GetLength(0);
            proof.Charge((long)(NormalCount + tangents.GetLength(0)) * free.Length + (long)equalities * equalities);
            Rows = ExactCoulombCertificate.Rows(normals).Concat(ExactCoulombCertificate.Rows(tangents)).ToArray();
            rowIndices = Rows.Select(row => Enumerable.Range(0, row.Length).Where(i => !row[i].IsZero).ToArray()).ToArray();
            Target = new Rational[Rows.Length];
            for (int i = 0; i < NormalCount; i++) { Target[i] = Rational.FromDouble(targets[i]); }
            Free = free.Select(Rational.FromDouble).ToArray();
            InverseInertias = system.Bodies.Select(InverseInertia).ToArray();
            InverseMasses = system.Bodies.Select(body => Rational.One / Rational.FromDouble(body.Mass)).ToArray();
            // Work from the last attached bodies toward the root. In a train
            // assembled parent-first this avoids propagating coupler fill into
            // every bearing. Only the exact elimination is permuted.
            eliminationOrder = Enumerable.Range(0, Equalities).Reverse().ToArray();
            bilateralResponse = eliminationOrder.Select(i => proof.ApplyInverse(Rows[i], InverseInertias, InverseMasses)).ToArray();
            bilateralFactor = new Rational[Equalities][];
            for (int i = 0; i < Equalities; i++)
            {
                bilateralFactor[i] = new Rational[Equalities];
                for (int j = 0; j <= i; j++)
                { bilateralFactor[i][j] = bilateralFactor[j][i] = At(eliminationOrder[i], bilateralResponse[j]); }
            }
            if (!proof.Factor(bilateralFactor)) { throw new CertificateWorkException("The exact frozen bilateral rows could not be eliminated."); }
            // Store the exact sparsity pattern once. Charge each visited coefficient,
            // including diagonal divisions, rather than traversing the dense zero fill.
            proof.Charge(2L * Equalities * Equalities + (long)Equalities * Free.Length);
            static int[] Nonzero(Rational[] row, int start, int count) =>
                Enumerable.Range(start, count).Where(j => !row[j].IsZero).ToArray();
            lower = bilateralFactor.Select((row, i) => Nonzero(row, 0, i)).ToArray();
            upper = bilateralFactor.Select((row, i) => Nonzero(row, i + 1, Equalities - i - 1)).ToArray();
            responseIndices = bilateralResponse.Select(row => Nonzero(row, 0, row.Length)).ToArray();
            Rational[] impulse = SolveBilateral(eliminationOrder
                .Select(i => Target[i] - At(i, Free)).ToArray());
            BilateralVelocity = (Rational[])Free.Clone();
            for (int i = 0; i < Equalities; i++) { ApplyColumn(BilateralVelocity, i, impulse[i]); }
        }

        internal int Equalities { get; }
        internal int NormalCount { get; }
        internal Rational[][] Rows { get; }
        internal Rational[] Target { get; }
        internal Rational[] Free { get; }
        internal Rational[][] InverseInertias { get; }
        internal Rational[] InverseMasses { get; }
        internal Rational[] BilateralVelocity { get; }

        internal Rational At(int row, Rational[] velocity)
        {
            proof.Charge(rowIndices[row].Length);
            Rational value = default;
            foreach (int i in rowIndices[row]) { value += Rows[row][i] * velocity[i]; }
            return value;
        }

        internal bool JointsCloseExactly(bool verifyTranslation)
        {
            var translation = new Rational[Free.Length];
            for (int b = 0; b < Equalities; b++)
            {
                if (!(At(b, BilateralVelocity) - Target[b]).IsZero) { return false; }
                if (!verifyTranslation) { continue; }
                for (int axis = 0; axis < 3; axis++)
                {
                    for (int k = axis; k < translation.Length; k += 6) { translation[k] = Rational.One; }
                    bool balances = At(b, translation).IsZero;
                    for (int k = axis; k < translation.Length; k += 6) { translation[k] = default; }
                    if (!balances) { return false; }
                }
            }
            return true;
        }

        internal bool SameNormal(int a, int b)
        {
            if (!(Target[a] - Target[b]).IsZero || !rowIndices[a].SequenceEqual(rowIndices[b])) { return false; }
            proof.Charge(rowIndices[a].Length);
            return rowIndices[a].All(j => (Rows[a][j] - Rows[b][j]).IsZero);
        }

        private Rational[] SolveBilateral(Rational[] rhs)
        {
            for (int i = 0; i < Equalities; i++)
            {
                proof.Charge(lower[i].Length);
                foreach (int j in lower[i]) { rhs[i] -= bilateralFactor[i][j] * rhs[j]; }
            }
            for (int i = Equalities - 1; i >= 0; i--)
            {
                proof.Charge(1 + upper[i].Length);
                foreach (int j in upper[i]) { rhs[i] -= bilateralFactor[i][j] * rhs[j]; }
                rhs[i] /= bilateralFactor[i][i];
            }
            return rhs;
        }

        private void ApplyColumn(Rational[] result, int i, Rational scale)
        {
            if (scale.IsZero) { return; }
            proof.Charge(responseIndices[i].Length);
            foreach (int j in responseIndices[i]) { result[j] += bilateralResponse[i][j] * scale; }
        }

        internal Rational[] ReducedResponse(int row)
        {
            if (responses.TryGetValue(row, out var value)) { return value; }
            Rational[] result = proof.ApplyInverse(Rows[row], InverseInertias, InverseMasses);
            Rational[] coefficients = SolveBilateral(bilateralResponse
                .Select(response => At(row, response)).ToArray());
            for (int i = 0; i < coefficients.Length; i++) { ApplyColumn(result, i, -coefficients[i]); }
            responses.Add(row, result);
            return result;
        }

        internal Rational[] CloseBilateralVelocity(double[] seed)
        {
            proof.Charge(seed.Length);
            Rational[] velocity = seed.Select(Rational.FromDouble).ToArray();
            Rational[] correction = SolveBilateral(eliminationOrder
                .Select(i => Target[i] - At(i, velocity)).ToArray());
            for (int i = 0; i < correction.Length; i++) { ApplyColumn(velocity, i, correction[i]); }
            return velocity;
        }

        internal Rational AngularDualNorm(int body)
        {
            // Upper eigenvalue bound for the angular block of the inverse mass
            // projected onto the exact bilateral nullspace.
            int first = 6 * body + 3;
            Rational[] full = InverseInertias[body];
            Rational[][] block = [[full[0], full[1], full[2]], [full[1], full[3], full[4]], [full[2], full[4], full[5]]];
            proof.Charge(9L * Equalities);
            var rhs = Enumerable.Range(0, 3)
                .Select(j => bilateralResponse.Select(response => response[first + j]).ToArray()).ToArray();
            // For A = L D L^T, R^T A^-1 R = (L^-1 R)^T D^-1 (L^-1 R).
            // Form only the symmetric 3x3 block, without three backward solves.
            for (int k = 0; k < Equalities; k++)
            {
                proof.Charge(3L * lower[k].Length + 9);
                for (int i = 0; i < 3; i++)
                {
                    foreach (int j in lower[k]) { rhs[i][k] -= bilateralFactor[k][j] * rhs[i][j]; }
                    if (rhs[i][k].IsZero) { continue; }
                    Rational scaled = rhs[i][k] / bilateralFactor[k][k];
                    for (int j = 0; j <= i; j++)
                    { block[j][i] = block[i][j] -= scaled * rhs[j][k]; }
                }
            }
            Rational largest = default;
            foreach (var row in block)
            { largest = Rational.Max(largest, row[0].Abs() + row[1].Abs() + row[2].Abs()); }
            return largest.SqrtUpper();
        }
    }

    private static bool TryRound(Rational value, double tolerance, out double rounded, out Rational error)
    {
        rounded = value.ToDouble();
        error = default;
        if (!double.IsFinite(rounded)) { return false; }
        error = (value - Rational.FromDouble(rounded)).Abs();
        return (Rational.FromDouble(tolerance) - error).Sign >= 0;
    }

    private int[] ExtendWithStickingRows(FrozenRows problem, int[] active)
    {
        var selected = new List<int>(active);
        if (FactoredResponse(problem, active, active.Select(problem.ReducedResponse).ToArray()) is null) { return active; }
        foreach (int i in active)
        {
            int t = problem.NormalCount + 2 * (i - problem.Equalities);
            Include(t);
            Include(t + 1);
        }
        return selected.ToArray();

        void Include(int row)
        {
            selected.Add(row);
            int[] trial = selected.ToArray();
            if (FactoredResponse(problem, trial, trial.Select(problem.ReducedResponse).ToArray()) is null)
            { selected.RemoveAt(selected.Count - 1); }
        }
    }

    private Rational[][]? FactoredResponse(FrozenRows problem, int[] active, Rational[][] response)
    {
        Charge((long)active.Length * active.Length);
        var gram = new Rational[active.Length][];
        for (int i = 0; i < active.Length; i++)
        {
            gram[i] = new Rational[active.Length];
            for (int j = 0; j <= i; j++)
            { gram[i][j] = gram[j][i] = problem.At(active[i], response[j]); }
        }
        return Factor(gram) ? gram : null;
    }

    private bool TryTranslationBound(FrozenRows problem, Rational[] witness, Rational mu, Rational[] deficit,
        Rational totalMass, Rational tangentRadius, out Rational radius)
    {
        radius = default;
        bool bounded = false;
        var direction = new Rational[witness.Length];
        int bodyCount = problem.InverseMasses.Length;
        int first = problem.Equalities, count = problem.NormalCount;
        Charge((long)6 * (count - first) * bodyCount);
        for (int axis = 0; axis < 3; axis++)
        {
            foreach (int sign in new[] { 1, -1 })
            {
                for (int body = 0; body < bodyCount; body++) { direction[6 * body + axis] = sign == 1 ? Rational.One : -Rational.One; }
                Rational scale = default;
                var slope = new Rational[deficit.Length];
                bool feasible = true;
                for (int i = 0; i < deficit.Length; i++)
                {
                    int t = count + 2 * i;
                    Rational x = problem.At(t, direction), y = problem.At(t + 1, direction);
                    slope[i] = problem.At(first + i, direction) - mu * (x * x + y * y).SqrtUpper();
                    if (deficit[i].Sign <= 0) { continue; }
                    if (slope[i].Sign <= 0) { feasible = false; break; }
                    scale = Rational.Max(scale, deficit[i] / slope[i]);
                }
                if (feasible && Enumerable.Range(0, deficit.Length).All(i => (scale * slope[i] - deficit[i]).Sign >= 0))
                {
                    // The original bilateral rows have already been checked to cancel under
                    // common translation. This exact dual inequality bounds every normal
                    // impulse contribution without assuming an upper bound on individual loads.
                    Rational momentum = default;
                    for (int body = 0; body < bodyCount; body++)
                    {
                        int j = 6 * body + axis;
                        momentum += direction[j] * (witness[j] - problem.Free[j]) / problem.InverseMasses[body];
                    }
                    Rational a = tangentRadius + scale * totalMass.SqrtUpper();
                    Rational b = Rational.Max(default, scale * momentum);
                    Rational proposal = a + b.SqrtUpper(); // Upper bound for the positive quadratic root.
                    if (!bounded || (proposal - radius).Sign < 0) { radius = proposal; bounded = true; }
                }
            }
            for (int body = 0; body < bodyCount; body++) { direction[6 * body + axis] = default; }
        }
        return bounded;
    }

    private Rational[] ApplyInverse(Rational[] row, Rational[][] inverseInertia, Rational[] inverseMass)
    {
        var response = new Rational[row.Length];
        Charge(row.Length);
        for (int i = 0; i < inverseMass.Length; i++)
        {
            int first = i * 6;
            for (int j = 0; j < 3; j++) { response[first + j] = inverseMass[i] * row[first + j]; }
            Rational[] a = inverseInertia[i];
            Rational x = row[first + 3], y = row[first + 4], z = row[first + 5];
            response[first + 3] = a[0] * x + a[1] * y + a[2] * z;
            response[first + 4] = a[1] * x + a[3] * y + a[4] * z;
            response[first + 5] = a[2] * x + a[4] * y + a[5] * z;
        }
        return response;
    }

    private static Rational[] InverseInertia(RigidBodyMassProperties body)
    {
        Matrix3x3d m = body.BodyInertia;
        Rational a = Rational.FromDouble(m.M11), b = Rational.FromDouble(m.M12), c = Rational.FromDouble(m.M13);
        Rational d = Rational.FromDouble(m.M22), e = Rational.FromDouble(m.M23), f = Rational.FromDouble(m.M33);
        Rational aa = d * f - e * e, ab = c * e - b * f, ac = b * e - c * d;
        Rational determinant = a * aa + b * ab + c * ac;
        if (a.Sign <= 0 || (a * d - b * b).Sign <= 0 || determinant.Sign <= 0) { throw new ArithmeticException(); }
        return [aa / determinant, ab / determinant, ac / determinant, (a * f - c * c) / determinant,
            (b * c - a * e) / determinant, (a * d - b * b) / determinant];
    }

    private bool Factor(Rational[][] matrix)
    {
        for (int k = 0; k < matrix.Length; k++)
        {
            if (matrix[k][k].Sign <= 0) { return false; }
            for (int i = k + 1; i < matrix.Length; i++)
            {
                if (matrix[i][k].IsZero) { continue; }
                Rational multiplier = matrix[i][k] / matrix[k][k];
                matrix[i][k] = multiplier;
                Charge(matrix.Length - k);
                for (int j = k + 1; j < matrix.Length; j++)
                { matrix[i][j] -= multiplier * matrix[k][j]; }
            }
        }
        return true;
    }

    private Rational[] Solve(Rational[][] matrix, Rational[] rhs)
    {
        Charge((long)rhs.Length * rhs.Length);
        for (int i = 0; i < rhs.Length; i++)
        {
            for (int j = 0; j < i; j++) { rhs[i] -= matrix[i][j] * rhs[j]; }
        }
        for (int i = rhs.Length - 1; i >= 0; i--)
        {
            for (int j = i + 1; j < rhs.Length; j++) { rhs[i] -= matrix[i][j] * rhs[j]; }
            rhs[i] /= matrix[i][i];
        }
        return rhs;
    }

    private void Add(Rational[] a, Rational[] b, Rational scale)
    {
        if (scale.IsZero) { return; }
        Charge(a.Length);
        for (int i = 0; i < a.Length; i++) { a[i] += b[i] * scale; }
    }

    private void Charge(long count)
    {
        if (count > workLimit - used) { throw new CertificateWorkException($"Exact contact certificate work limit exhausted during {stage} ({count} requested, {workLimit - used} remaining). {comparisonReason}".TrimEnd()); }
        used += (int)count;
    }

    private static Rational[][] Rows(double[,] source)
    {
        var rows = new Rational[source.GetLength(0)][];
        for (int i = 0; i < rows.Length; i++)
        {
            rows[i] = new Rational[source.GetLength(1)];
            for (int j = 0; j < rows[i].Length; j++) { rows[i][j] = Rational.FromDouble(source[i, j]); }
        }
        return rows;
    }

    internal readonly struct Rational
    {
        private readonly BigInteger numerator;
        private readonly BigInteger denominator;
        internal bool IsZero => numerator.IsZero;
        internal int Sign => numerator.Sign;
        internal static Rational One { get; } = Reduced(BigInteger.One, BigInteger.One);

        private Rational(BigInteger numerator, BigInteger denominator)
        {
            this.numerator = numerator;
            this.denominator = denominator;
        }

        // Callers provide coprime terms and a positive denominator. Apply the
        // same precision limit to the reduced result of every operation.
        private static Rational Reduced(BigInteger numerator, BigInteger denominator)
        {
            if (numerator.GetBitLength() > 8192 || denominator.GetBitLength() > 8192)
            { throw new CertificateWorkException("Exact contact certificate precision limit exhausted."); }
            return new(numerator, denominator);
        }

        internal static Rational FromDouble(double value)
        {
            if (!double.IsFinite(value)) { throw new ArithmeticException("Contact certificate data must be finite."); }
            if (value == 0) { return default; }
            long bits = BitConverter.DoubleToInt64Bits(value);
            int exponent = (int)((bits >> 52) & 0x7ff);
            long fraction = bits & 0x000f_ffff_ffff_ffffL;
            long significand = exponent == 0 ? fraction : fraction | 0x0010_0000_0000_0000L;
            int shift = exponent == 0 ? -1074 : exponent - 1075;
            if (shift < 0)
            {
                int remove = System.Math.Min(-shift, BitOperations.TrailingZeroCount((ulong)significand));
                significand >>= remove;
                shift += remove;
            }
            BigInteger signed = bits < 0 ? -significand : significand;
            return shift >= 0 ? Reduced(signed << shift, BigInteger.One) : Reduced(signed, BigInteger.One << -shift);
        }

        internal double ToDouble()
        {
            if (IsZero) { return 0; }
            BigInteger magnitude = BigInteger.Abs(numerator);
            int ns = System.Math.Max(0, (int)magnitude.GetBitLength() - 54);
            int ds = System.Math.Max(0, (int)denominator.GetBitLength() - 54);
            return Sign * System.Math.ScaleB((double)(magnitude >> ns) / (double)(denominator >> ds), ns - ds);
        }

        internal Rational Abs() => Sign < 0 ? -this : this;
        internal string ExactText() => IsZero ? "0" : FormattableString.Invariant($"{numerator}/{denominator}");
        internal static Rational Max(Rational a, Rational b) => (a - b).Sign >= 0 ? a : b;

        internal double UpperDouble()
        {
            double candidate = ToDouble();
            for (int i = 0; i < 8 && double.IsFinite(candidate); i++, candidate = System.Math.BitIncrement(candidate))
            {
                if ((FromDouble(candidate) - this).Sign >= 0) { return candidate; }
            }
            throw new CertificateWorkException("An outward rational bound could not be represented.");
        }

        internal Interval Enclose() => new(-(-this).UpperDouble(), UpperDouble());

        internal Rational SqrtUpper()
        {
            if (IsZero) { return default; }
            double upper = System.Math.Sqrt(UpperDouble());
            for (int i = 0; i < 8 && double.IsFinite(upper); i++, upper = System.Math.BitIncrement(upper))
            {
                Rational candidate = FromDouble(upper);
                if ((candidate * candidate - this).Sign >= 0) { return candidate; }
            }
            throw new CertificateWorkException("An outward square-root bound could not be represented.");
        }

        public static Rational operator +(Rational a, Rational b)
        {
            if (a.IsZero) { return b; }
            if (b.IsZero) { return a; }
            if (a.denominator.IsOne) { return Reduced(a.numerator * b.denominator + b.numerator, b.denominator); }
            if (b.denominator.IsOne) { return Reduced(a.numerator + b.numerator * a.denominator, a.denominator); }

            // Use the least common denominator. Any factor still common to
            // the sum and the denominator must divide the original gcd.
            BigInteger common = BigInteger.GreatestCommonDivisor(a.denominator, b.denominator);
            BigInteger left = a.denominator / common, right = b.denominator / common;
            BigInteger sum = a.numerator * right + b.numerator * left;
            if (sum.IsZero) { return default; }
            BigInteger cancel = BigInteger.GreatestCommonDivisor(sum, common);
            return Reduced(sum / cancel, left * (b.denominator / cancel));
        }

        public static Rational operator -(Rational value) => value.IsZero ? default : Reduced(-value.numerator, value.denominator);
        public static Rational operator -(Rational a, Rational b) => a + -b;

        public static Rational operator *(Rational a, Rational b)
        {
            if (a.IsZero || b.IsZero) { return default; }
            return MultiplyReduced(a.numerator, a.denominator, b.numerator, b.denominator);
        }

        public static Rational operator /(Rational a, Rational b)
        {
            if (b.IsZero) { throw new ArithmeticException("Zero contact certificate divisor."); }
            if (a.IsZero) { return default; }
            BigInteger numerator = b.Sign < 0 ? -a.numerator : a.numerator;
            return MultiplyReduced(numerator, a.denominator, b.denominator, BigInteger.Abs(b.numerator));
        }

        private static Rational MultiplyReduced(BigInteger a, BigInteger b, BigInteger c, BigInteger d)
        {
            // Cross-cancel before forming the two products. Both inputs are
            // already reduced, so the resulting fraction is also reduced.
            Cancel(ref a, ref d);
            Cancel(ref c, ref b);
            return Reduced(a * c, b * d);
        }

        private static void Cancel(ref BigInteger numerator, ref BigInteger denominator)
        {
            if (denominator.IsOne || numerator.IsOne) { return; }
            BigInteger common = BigInteger.GreatestCommonDivisor(numerator, denominator);
            if (!common.IsOne)
            {
                numerator /= common;
                denominator /= common;
            }
        }
    }
}

internal readonly record struct CertifiedImpulseData(double[] Velocity, Vector3d? Resultant, CoulombReactionEvidence Reactions,
    bool Unique, double LinearDeviation, double AngularDeviation, double? ResultantUncertainty);

internal readonly record struct ExactNormalWitness(bool Active, double Slack, int SlackSign, string? ExactNegativeSlack,
    double Impulse, int ImpulseSign, double FirstTangentImpulse, double SecondTangentImpulse);

internal sealed class CertificateWorkException(string message) : Exception(message);
