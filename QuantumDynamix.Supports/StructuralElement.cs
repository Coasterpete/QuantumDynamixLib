using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
using static QuantumDynamix.Supports.StructuralAnalysis;
using MathBcl = System.Math;

namespace QuantumDynamix.Supports;

internal sealed class StructuralElement
{
    private const int EndSize = 6;
    private const int Size = 2 * EndSize;
    private readonly StructuralMember member;
    private readonly int startA;
    private readonly int startB;
    private readonly Vector3d x;
    private readonly Vector3d y;
    private readonly Vector3d z;
    private readonly double[,] localStiffness;

    private StructuralElement(StructuralMember member, int nodeA, int nodeB, Vector3d x, Vector3d y, Vector3d z,
        double[,] localStiffness)
    {
        this.member = member;
        startA = EndSize * nodeA;
        startB = EndSize * nodeB;
        this.x = x;
        this.y = y;
        this.z = z;
        this.localStiffness = localStiffness;
    }

    internal static StructuralElement? Create(StructuralModel model, StructuralMember member,
        LinearSolveOptions options, CancellationToken cancellationToken)
    {
        int a = model.NodeIndices[member.NodeAId], b = model.NodeIndices[member.NodeBId];
        Vector3d span = model.Nodes[b].PositionMetres - model.Nodes[a].PositionMetres;
        double length = span.Length;
        Vector3d x = span.Normalized();
        bool frame = member.Kind == StructuralMemberKind.EulerBernoulliFrame;
        Vector3d reference = frame ? member.ReferenceZ.Normalized() : LeastAlignedAxis(x);
        Vector3d cross = Vector3d.Cross(reference, x);
        if (cross.Length <= options.RankTolerance)
        { throw new ArithmeticException("The local section reference is parallel to the member axis at the working rank tolerance."); }
        Vector3d y = cross.Normalized(), z = Vector3d.Cross(x, y).Normalized();

        var stiffness = new double[Size, Size];
        StructuralSection s = member.Section;
        double e = member.Material.YoungsModulusPascals;
        Couple(stiffness, 0, 6, PositiveFinite(e * (s.AreaSquareMetres / length)));
        if (frame)
        {
            Couple(stiffness, 3, 9, PositiveFinite(member.Material.ShearModulusPascals * (s.TorsionConstantMetresToFourth / length)));
            Bend(stiffness, [1, 5, 7, 11], PositiveFinite(e * (s.SecondMomentZMetresToFourth / length)), length, 1);
            Bend(stiffness, [2, 4, 8, 10], PositiveFinite(e * (s.SecondMomentYMetresToFourth / length)), length, -1);
        }

        if (member.ReleaseA != StructuralDofs.None || member.ReleaseB != StructuralDofs.None)
        {
            double[,]? condensed = Condense(stiffness, member.ReleaseA, member.ReleaseB, options, cancellationToken);
            if (condensed is null) { return null; }
            stiffness = condensed;
        }
        return new(member, a, b, x, y, z, stiffness);
    }

    internal void Assemble(int[] reduced, double rotationScale, List<SparseMatrixEntry> entries)
    {
        // Each global direction contributes to three local directions at the same endpoint.
        for (int i = 0; i < Size; i++)
        {
            int dofI = GlobalIndex(i), a = reduced[dofI];
            if (a < 0) { continue; }
            int localRow = 3 * (i / 3);
            Vector3d left = ToLocal(PrincipalAxis(i % 3));
            double leftScale = CoordinateScale(dofI, rotationScale);
            for (int j = i; j < Size; j++)
            {
                int dofJ = GlobalIndex(j), b = reduced[dofJ];
                if (b < 0) { continue; }
                int localColumn = 3 * (j / 3);
                Vector3d right = ToLocal(PrincipalAxis(j % 3));
                double value = Finite(leftScale * BlockProduct(left, localRow, right, localColumn)
                    * CoordinateScale(dofJ, rotationScale));
                if (value == 0) { continue; }
                entries.Add(new(a, b, value));
                if (a != b) { entries.Add(new(b, a, value)); }
            }
        }
    }

    internal StructuralMemberResult Recover(double[] displacements, double[] internalLoads)
    {
        Span<double> localDisplacement = stackalloc double[Size];
        Write(localDisplacement, 0, ToLocal(Vector(displacements, startA)));
        Write(localDisplacement, 3, ToLocal(Vector(displacements, startA + 3)));
        Write(localDisplacement, 6, ToLocal(Vector(displacements, startB)));
        Write(localDisplacement, 9, ToLocal(Vector(displacements, startB + 3)));
        Span<double> endLoad = stackalloc double[Size];
        for (int i = 0; i < Size; i++)
        {
            double component = 0;
            for (int j = 0; j < Size; j++) { component = Finite(component + localStiffness[i, j] * localDisplacement[j]); }
            endLoad[i] = component;
        }

        var loadA = new StructuralEndLoad(Read(endLoad, 0), Read(endLoad, 3));
        var loadB = new StructuralEndLoad(Read(endLoad, 6), Read(endLoad, 9));
        Accumulate(internalLoads, startA, ToWorld(loadA.ForceNewtons));
        Accumulate(internalLoads, startA + 3, ToWorld(loadA.MomentNewtonMetres));
        Accumulate(internalLoads, startB, ToWorld(loadB.ForceNewtons));
        Accumulate(internalLoads, startB + 3, ToWorld(loadB.MomentNewtonMetres));

        double axialStress = Finite(loadB.ForceNewtons.X / member.Section.AreaSquareMetres);
        double? maximum = MathBcl.Abs(axialStress);
        if (member.Kind == StructuralMemberKind.EulerBernoulliFrame)
        {
            maximum = member.Section.SectionModulusYMetresCubed is double sy && member.Section.SectionModulusZMetresCubed is double sz
                ? Finite(MathBcl.Abs(axialStress) + MathBcl.Max(Bending(loadA.MomentNewtonMetres, sy, sz), Bending(loadB.MomentNewtonMetres, sy, sz)))
                : null;
        }
        return new(member.Id, loadA, loadB, axialStress, maximum);
    }

    private static double[,]? Condense(double[,] stiffness, StructuralDofs releaseA, StructuralDofs releaseB,
        LinearSolveOptions options, CancellationToken cancellationToken)
    {
        int[] released = Enumerable.Range(0, Size).Where(i => Includes(i < EndSize ? releaseA : releaseB, i % EndSize)).ToArray();
        int[] attached = Enumerable.Range(0, Size).Except(released).ToArray();
        var krr = new double[released.Length, released.Length];
        for (int i = 0; i < released.Length; i++)
        { for (int j = 0; j < released.Length; j++) { krr[i, j] = stiffness[released[i], released[j]]; } }

        if (attached.Length == 0) { return null; }
        var result = new double[Size, Size];
        for (int j = 0; j < attached.Length; j++)
        {
            var right = new double[released.Length];
            for (int r = 0; r < released.Length; r++) { right[r] = stiffness[released[r], attached[j]]; }
            LinearSolveResult solve = LinearSolvers.SolvePositiveDefinite(krr, right, options, cancellationToken);
            cancellationToken.ThrowIfCancellationRequested();
            if (solve.Status != LinearSolveStatus.Success) { return null; }
            IReadOnlyList<double> response = solve.Solution!;
            for (int i = 0; i <= j; i++)
            {
                double removed = 0;
                for (int r = 0; r < released.Length; r++)
                { removed = Finite(removed + stiffness[attached[i], released[r]] * response[r]); }
                double condensed = Finite(stiffness[attached[i], attached[j]] - removed);
                result[attached[i], attached[j]] = result[attached[j], attached[i]] = condensed;
            }
        }
        return result;
    }

    private static void Couple(double[,] stiffness, int a, int b, double coefficient)
    {
        stiffness[a, a] = stiffness[b, b] = coefficient;
        stiffness[a, b] = stiffness[b, a] = -coefficient;
    }

    private static void Bend(double[,] stiffness, int[] indices, double eiOverL, double length, int rotationSign)
    {
        double translation = PositiveFinite(12 * eiOverL / length / length);
        double mixed = PositiveFinite(6 * eiOverL / length) * rotationSign;
        double rotation = PositiveFinite(4 * eiOverL);
        double oppositeRotation = PositiveFinite(2 * eiOverL);
        double[,] coefficients =
        {
            {  translation,  mixed, -translation,  mixed },
            {  mixed, rotation, -mixed, oppositeRotation },
            { -translation, -mixed,  translation, -mixed },
            {  mixed, oppositeRotation, -mixed, rotation }
        };
        for (int i = 0; i < indices.Length; i++)
        { for (int j = 0; j < indices.Length; j++) { stiffness[indices[i], indices[j]] = coefficients[i, j]; } }
    }

    private double BlockProduct(Vector3d left, int i, Vector3d right, int j)
    {
        double first = localStiffness[i, j] * right.X + localStiffness[i, j + 1] * right.Y + localStiffness[i, j + 2] * right.Z;
        double second = localStiffness[i + 1, j] * right.X + localStiffness[i + 1, j + 1] * right.Y + localStiffness[i + 1, j + 2] * right.Z;
        double third = localStiffness[i + 2, j] * right.X + localStiffness[i + 2, j + 1] * right.Y + localStiffness[i + 2, j + 2] * right.Z;
        return Finite(left.X * first + left.Y * second + left.Z * third);
    }

    private Vector3d ToLocal(Vector3d direction) => new(Vector3d.Dot(x, direction), Vector3d.Dot(y, direction), Vector3d.Dot(z, direction));
    private Vector3d ToWorld(Vector3d local) => x * local.X + y * local.Y + z * local.Z;
    private int GlobalIndex(int local) => local < EndSize ? startA + local : startB + local - EndSize;
    private static double Bending(Vector3d moments, double sy, double sz) => MathBcl.Abs(moments.Y) / sy + MathBcl.Abs(moments.Z) / sz;

    private static Vector3d LeastAlignedAxis(Vector3d x)
    {
        double ax = MathBcl.Abs(x.X), ay = MathBcl.Abs(x.Y), az = MathBcl.Abs(x.Z);
        return ax <= ay && ax <= az ? Vector3d.UnitX : ay <= az ? Vector3d.UnitY : Vector3d.UnitZ;
    }

    private static Vector3d PrincipalAxis(int index) => index switch { 0 => Vector3d.UnitX, 1 => Vector3d.UnitY, _ => Vector3d.UnitZ };
    private static Vector3d Read(ReadOnlySpan<double> values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);
    private static void Write(Span<double> values, int offset, Vector3d vector)
    { values[offset] = vector.X; values[offset + 1] = vector.Y; values[offset + 2] = vector.Z; }
    private static double PositiveFinite(double value) => double.IsFinite(value) && value > 0 ? value
        : throw new ArithmeticException("A member stiffness is not representable as a positive coefficient.");
}
