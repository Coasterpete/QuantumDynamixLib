using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
using MathBcl = System.Math;

namespace QuantumDynamix.Supports;

/// <summary>Preliminary three-dimensional linear static analysis with nodal loads and zero-displacement restraints.</summary>
/// <remarks>Uses infinitesimal translations and rotations, constant member sections, and linear elasticity. The input model and successful result snapshots support concurrent reads.</remarks>
public static class StructuralAnalysis
{
    private const int Restrained = -1;
    private const int InactiveRotation = -2;
    private const int LoadedInactiveRotation = -3;

    /// <summary>Assembles and solves a weighted combination of nodal static loads.</summary>
    /// <param name="model">Structural geometry, materials, sections, releases, and restraints.</param>
    /// <param name="loadTerms">Weighted cases. An empty combination checks the stiffness under zero applied load.</param>
    /// <param name="options">Numerical thresholds and degree-of-freedom scaling.</param>
    /// <param name="cancellationToken">Cancellation checked during assembly, solving, and recovery.</param>
    /// <returns>Displacements, loads, and independent equilibrium residuals for a resolved result or sparse candidate.</returns>
    public static StructuralAnalysisResult Solve(StructuralModel model, IEnumerable<StructuralLoadTerm> loadTerms,
        StructuralAnalysisOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(model);
        ArgumentNullException.ThrowIfNull(loadTerms);
        options ??= new();
        ArgumentNullException.ThrowIfNull(options.LinearOptions);
        ArgumentOutOfRangeException.ThrowIfNegative(options.DenseDegreeLimit);
        double rotationScale = 1 / options.RotationLengthMetres;
        if (!double.IsFinite(rotationScale) || rotationScale <= 0)
        { throw new ArgumentOutOfRangeException(nameof(options)); }

        int free = 0;
        string? memberAtFailure = null;
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            int count = checked(6 * model.Nodes.Count);
            double[] appliedLoads = LoadVector(model, loadTerms, count, cancellationToken);
            int[] reduced = ReducedDegrees(model, appliedLoads, ref free);
            if (reduced.Contains(LoadedInactiveRotation)) { return Failure(StructuralAnalysisStatus.Mechanism, free); }

            var contributions = new List<SparseMatrixEntry>();
            var elements = new List<StructuralElement>(model.Members.Count);
            foreach (StructuralMember member in model.Members)
            {
                cancellationToken.ThrowIfCancellationRequested();
                memberAtFailure = member.Id;
                StructuralElement? element = StructuralElement.Create(model, member, options.LinearOptions, cancellationToken);
                if (element is null) { return Failure(StructuralAnalysisStatus.UnresolvedRelease, free, memberId: member.Id); }
                elements.Add(element);
                element.Assemble(reduced, rotationScale, contributions);
            }
            memberAtFailure = null;

            LinearSolveResult? linear = null;
            StructuralAnalysisStatus status = StructuralAnalysisStatus.Solved;
            var displacements = new double[count];
            if (free > 0)
            {
                SparseMatrix stiffness = SparseMatrix.Create(free, free, contributions);
                var rhs = new double[free];
                for (int i = 0; i < reduced.Length; i++)
                {
                    if (reduced[i] < 0) { continue; }
                    if (stiffness[reduced[i], reduced[i]] == 0) { return Failure(StructuralAnalysisStatus.Mechanism, free); }
                    rhs[reduced[i]] = Finite(appliedLoads[i] * CoordinateScale(i, rotationScale));
                }

                if (free <= options.DenseDegreeLimit)
                {
                    var dense = new double[free, free];
                    for (int i = 0; i < free; i++)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        for (int j = 0; j < free; j++) { dense[i, j] = stiffness[i, j]; }
                    }
                    linear = LinearSolvers.SolvePositiveDefinite(dense, rhs, options.LinearOptions, cancellationToken);
                }
                else
                {
                    linear = LinearSolvers.SolveConjugateGradient(stiffness, rhs, options.LinearOptions, cancellationToken);
                    if (linear.Status == LinearSolveStatus.Success
                        && !HasPositiveDefiniteBound(stiffness, contributions, options.LinearOptions.MinimumReciprocalCondition, cancellationToken))
                    { status = StructuralAnalysisStatus.RankUnverified; }
                }

                if (linear.Status != LinearSolveStatus.Success) { return Failure(TranslateFailure(linear.Status), free, linear); }
                IReadOnlyList<double> solved = linear.Solution!;
                for (int i = 0; i < reduced.Length; i++)
                {
                    if (reduced[i] >= 0)
                    { displacements[i] = Finite(solved[reduced[i]] * CoordinateScale(i, rotationScale)); }
                }
            }

            try { return Recover(model, free, elements, displacements, appliedLoads, reduced, status, linear, cancellationToken); }
            catch (ArgumentOutOfRangeException) { return Failure(StructuralAnalysisStatus.NumericalFailure, free, linear); }
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        { return Failure(StructuralAnalysisStatus.Cancelled, free); }
        catch (Exception error) when (error is ArithmeticException || error is ArgumentOutOfRangeException && memberAtFailure is not null)
        { return Failure(StructuralAnalysisStatus.NumericalFailure, free, memberId: memberAtFailure); }
    }

    private static StructuralAnalysisResult Recover(StructuralModel model, int free, List<StructuralElement> elements,
        double[] displacements, double[] applied, int[] reduced, StructuralAnalysisStatus status, LinearSolveResult? linear,
        CancellationToken cancellationToken)
    {
        var recovered = new double[displacements.Length];
        var members = new StructuralMemberResult[elements.Count];
        for (int i = 0; i < elements.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            members[i] = elements[i].Recover(displacements, recovered);
        }

        var nodes = new StructuralNodeResult[model.Nodes.Count];
        Vector3d forceResidual = Vector3d.Zero, momentResidual = Vector3d.Zero;
        Vector3d origin = model.Nodes[0].PositionMetres;
        double freeForce = 0, freeMoment = 0;
        var reaction = new double[6];
        for (int i = 0; i < nodes.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            int offset = 6 * i;
            for (int direction = 0; direction < 6; direction++)
            {
                int degree = offset + direction;
                double balance = Finite(recovered[degree] - applied[degree]);
                reaction[direction] = reduced[degree] == Restrained ? balance : 0;
                if (reduced[degree] >= 0)
                {
                    if (direction < 3) { freeForce = MathBcl.Max(freeForce, MathBcl.Abs(balance)); }
                    else { freeMoment = MathBcl.Max(freeMoment, MathBcl.Abs(balance)); }
                }
            }

            StructuralNode node = model.Nodes[i];
            Vector3d supportForce = Vector(reaction, 0), supportMoment = Vector(reaction, 3);
            nodes[i] = new(node.Id, Vector(displacements, offset), Vector(displacements, offset + 3), supportForce, supportMoment);
            Vector3d totalNodeForce = supportForce + Vector(applied, offset);
            forceResidual += totalNodeForce;
            momentResidual += supportMoment + Vector(applied, offset + 3)
                + Vector3d.Cross(node.PositionMetres - origin, totalNodeForce);
        }
        return new(status, Array.AsReadOnly(nodes), Array.AsReadOnly(members), free, linear, forceResidual, momentResidual,
            freeForce, freeMoment, null);
    }

    private static int[] ReducedDegrees(StructuralModel model, double[] applied, ref int freeCount)
    {
        var hasFrame = new bool[model.Nodes.Count];
        foreach (StructuralMember member in model.Members)
        {
            if (member.Kind == StructuralMemberKind.EulerBernoulliFrame)
            { hasFrame[model.NodeIndices[member.NodeAId]] = hasFrame[model.NodeIndices[member.NodeBId]] = true; }
        }

        var indices = new int[applied.Length];
        for (int i = 0; i < indices.Length; i++)
        {
            int node = i / 6;
            int component = i % 6;
            if (Includes(model.Nodes[node].Restraints, component)) { indices[i] = Restrained; }
            else if (component >= 3 && !hasFrame[node])
            { indices[i] = applied[i] == 0 ? InactiveRotation : LoadedInactiveRotation; }
            else { indices[i] = freeCount++; }
        }
        return indices;
    }

    private static double[] LoadVector(StructuralModel model, IEnumerable<StructuralLoadTerm> terms, int count,
        CancellationToken cancellationToken)
    {
        var applied = new double[count];
        foreach (StructuralLoadTerm term in terms)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (term.Case is null || !double.IsFinite(term.Factor))
            { throw new ArgumentException("Load terms require a case and finite factor.", nameof(terms)); }
            foreach (StructuralNodeLoad load in term.Case.Loads)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (load.NodeId is null || !model.NodeIndices.TryGetValue(load.NodeId, out int index))
                { throw new ArgumentException("A load refers to an unknown node.", nameof(terms)); }
                Accumulate(applied, 6 * index, load.ForceNewtons, term.Factor);
                Accumulate(applied, 6 * index + 3, load.MomentNewtonMetres, term.Factor);
            }
        }
        return applied;
    }

    private static bool HasPositiveDefiniteBound(SparseMatrix matrix, List<SparseMatrixEntry> contributions,
        double minimumCondition, CancellationToken cancellationToken)
    {
        // Conservative Gershgorin radii. Individual contributions overestimate a row radius
        // when duplicate coefficients cancel, so this test can leave rank unresolved.
        var upperRadii = new double[matrix.RowCount];
        foreach (SparseMatrixEntry entry in contributions)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (entry.Row != entry.Column)
            { upperRadii[entry.Row] = MathBcl.BitIncrement(upperRadii[entry.Row] + MathBcl.Abs(entry.Value)); }
        }
        double lower = double.PositiveInfinity;
        double upper = 0;
        for (int i = 0; i < matrix.RowCount; i++)
        {
            double diagonal = matrix[i, i];
            lower = MathBcl.Min(lower, MathBcl.BitDecrement(diagonal - upperRadii[i]));
            upper = MathBcl.Max(upper, MathBcl.BitIncrement(diagonal + upperRadii[i]));
        }
        return lower > 0 && lower / upper >= minimumCondition;
    }

    private static StructuralAnalysisStatus TranslateFailure(LinearSolveStatus status) => status switch
    {
        LinearSolveStatus.RankDeficient => StructuralAnalysisStatus.RankDeficient,
        LinearSolveStatus.IllConditioned or LinearSolveStatus.NotPositiveDefinite => StructuralAnalysisStatus.IllConditioned,
        LinearSolveStatus.NonRepresentable => StructuralAnalysisStatus.NumericalFailure,
        LinearSolveStatus.Cancelled => StructuralAnalysisStatus.Cancelled,
        _ => StructuralAnalysisStatus.Unresolved
    };

    private static StructuralAnalysisResult Failure(StructuralAnalysisStatus status, int free,
        LinearSolveResult? linear = null, string? memberId = null) =>
        new(status, [], [], free, linear, null, null, null, null, memberId);

    internal static bool Includes(StructuralDofs set, int component) => ((int)set & (1 << component)) != 0;
    internal static double CoordinateScale(int degree, double rotationScale) => degree % 6 < 3 ? 1 : rotationScale;
    internal static Vector3d Vector(double[] data, int offset) => new(data[offset], data[offset + 1], data[offset + 2]);

    internal static void Accumulate(double[] data, int offset, Vector3d vector, double factor = 1)
    {
        data[offset] = Finite(Finite(vector.X * factor) + data[offset]);
        data[offset + 1] = Finite(Finite(vector.Y * factor) + data[offset + 1]);
        data[offset + 2] = Finite(Finite(vector.Z * factor) + data[offset + 2]);
    }

    internal static double Finite(double value) => double.IsFinite(value) ? value
        : throw new ArithmeticException("A structural calculation exceeds the finite double range.");
}
