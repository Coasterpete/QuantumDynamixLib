using System;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Supports;
using MathBcl = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class StructuralAnalysisTests
{
    private const double E = 200e9, G = 80e9, Area = 0.01, Iy = 4e-6, Iz = 2e-6, J = 3e-6;
    private static readonly StructuralMaterial Material = new(E, G);
    private static readonly StructuralSection Section = new(Area, Iy, Iz, J, 2e-4, 1e-4);

    [TestMethod]
    public void AxialBarMatchesClosedFormAndCombinesSignedLoadCases()
    {
        var model = new StructuralModel([new("base", Vector3d.Zero, StructuralDofs.All),
            new("tip", new(3, 0, 0), StructuralDofs.Y | StructuralDofs.Z)], [Bar("axial", "base", "tip")]);
        var first = new StructuralLoadCase("first", [new("tip", new(900, 0, 0), default)]);
        var second = new StructuralLoadCase("second", [new("tip", new(500, 0, 0), default)]);
        StructuralAnalysisResult result = StructuralAnalysis.Solve(model, [new(first, 2), new(second, -1)]);

        Assert.AreEqual(StructuralAnalysisStatus.Solved, result.Status);
        Assert.AreEqual(1, result.FreeDegrees);
        Relative(1300 * 3 / (E * Area), result.Nodes[1].TranslationMetres.X);
        Relative(-1300, result.Nodes[0].ReactionForceNewtons.X);
        Relative(1300 / Area, result.Members[0].AxialStressPascals);
        Assert.AreEqual(0, result.ForceResidualNewtons!.Value.Length, 1e-10);
        Assert.AreEqual(0, result.MomentResidualNewtonMetres!.Value.Length, 1e-10);
    }

    [TestMethod]
    public void RotatedCantileverMatchesBiaxialBendingTorsionAndMappedMoment()
    {
        const double length = 2, fy = 1000, fz = -700, torque = 250;
        StructuralNode tip = new("tip", new(0, length, 0));
        var model = new StructuralModel([new("base", Vector3d.Zero, StructuralDofs.All), tip],
            [Frame("beam", "base", "tip")]);
        // Local X aligns world Y, local Y aligns negative world X, and local Z aligns world Z.
        Vector3d force = new(-fy, 0, fz);
        Vector3d arm = new(torque / fz, 0, 0);
        StructuralNodeLoad load = StructuralNodeLoad.Map(tip, tip.PositionMetres + arm, force);
        var result = StructuralAnalysis.Solve(model, [new(new("tip load", [load]))]);

        Assert.AreEqual(StructuralAnalysisStatus.Solved, result.Status);
        Assert.AreEqual(6, result.FreeDegrees);
        Relative(-fy * length * length * length / (3 * E * Iz), result.Nodes[1].TranslationMetres.X);
        Relative(fz * length * length * length / (3 * E * Iy), result.Nodes[1].TranslationMetres.Z);
        Relative(-torque * length / (G * J), result.Nodes[1].RotationRadians.Y);
        Relative(fz * length * length / (2 * E * Iy), result.Nodes[1].RotationRadians.X);
        Relative(fy * length * length / (2 * E * Iz), result.Nodes[1].RotationRadians.Z);
        Relative(-force.X, result.Nodes[0].ReactionForceNewtons.X);
        Relative(fy * length, -result.Nodes[0].ReactionMomentNewtonMetres.Z);
        Relative(-fz * length / 2e-4 + fy * length / 1e-4, result.Members[0].MaximumNormalStressBoundPascals!.Value);
        Assert.AreEqual(0, result.ForceResidualNewtons!.Value.Length, 1e-8);
        Assert.AreEqual(0, result.MomentResidualNewtonMetres!.Value.Length, 1e-8);
    }

    [TestMethod]
    public void ReleasedEndsReproduceSimplySupportedMidpointLoad()
    {
        const double length = 4, force = 350;
        var model = new StructuralModel([new("left", Vector3d.Zero, StructuralDofs.All),
            new("mid", new(length / 2, 0, 0), StructuralDofs.All & ~(StructuralDofs.Y | StructuralDofs.RotateZ)),
            new("right", new(length, 0, 0), StructuralDofs.All)],
            [Frame("left beam", "left", "mid") with { ReleaseA = StructuralDofs.RotateZ },
             Frame("right beam", "mid", "right") with { ReleaseB = StructuralDofs.RotateZ }]);
        var result = StructuralAnalysis.Solve(model, [new(new("central load", [new("mid", new(0, force, 0), default)]))]);

        Assert.AreEqual(StructuralAnalysisStatus.Solved, result.Status);
        Relative(force * length * length * length / (48 * E * Iz), result.Nodes[1].TranslationMetres.Y);
        Relative(-force / 2, result.Nodes[0].ReactionForceNewtons.Y);
        Relative(-force / 2, result.Nodes[2].ReactionForceNewtons.Y);
        Assert.AreEqual(0, result.Nodes[0].ReactionMomentNewtonMetres.Z, 1e-10);
        Assert.AreEqual(0, result.Nodes[2].ReactionMomentNewtonMetres.Z, 1e-10);
        Relative(force * length / 4, MathBcl.Abs(result.Members[0].EndB.MomentNewtonMetres.Z));
    }

    [TestMethod]
    public void IdentifiesZeroStiffnessAndNumericalRankDeficiencyAndDoesNotQualifySparseNullspace()
    {
        var model = new StructuralModel([new("base", Vector3d.Zero, StructuralDofs.All),
            new("tip", Vector3d.UnitX)], [Bar("bar", "base", "tip")]);
        Assert.AreEqual(StructuralAnalysisStatus.Mechanism, StructuralAnalysis.Solve(model, []).Status);

        var mechanism = new StructuralModel([new("a", Vector3d.Zero, StructuralDofs.Y | StructuralDofs.Z),
            new("b", Vector3d.UnitX, StructuralDofs.Y | StructuralDofs.Z)], [Bar("bar", "a", "b")]);
        Assert.AreEqual(StructuralAnalysisStatus.RankDeficient, StructuralAnalysis.Solve(mechanism, []).Status);
        var result = StructuralAnalysis.Solve(mechanism, [], new() { DenseDegreeLimit = 0 });
        Assert.AreEqual(StructuralAnalysisStatus.RankUnverified, result.Status);
    }

    [TestMethod]
    public void ReportsUnresolvedReleaseIllConditioningAndCancellation()
    {
        var fixedNodes = new[] { new StructuralNode("a", Vector3d.Zero, StructuralDofs.All),
            new StructuralNode("b", Vector3d.UnitX, StructuralDofs.All) };
        var disconnected = new StructuralModel(fixedNodes,
            [Frame("released", "a", "b") with { ReleaseA = StructuralDofs.X, ReleaseB = StructuralDofs.X }]);
        var failure = StructuralAnalysis.Solve(disconnected, []);
        Assert.AreEqual(StructuralAnalysisStatus.UnresolvedRelease, failure.Status);
        Assert.AreEqual("released", failure.FailedMemberId);

        var unbalanced = new StructuralModel([.. fixedNodes,
            new("c", new(2, 0, 0), StructuralDofs.Y | StructuralDofs.Z),
            new("d", new(3, 0, 0), StructuralDofs.Y | StructuralDofs.Z)],
            [Bar("hard", "b", "c"), Bar("soft", "a", "d") with { Material = new(E * 1e-8, G) }]);
        var options = new StructuralAnalysisOptions { LinearOptions = new() { MinimumReciprocalCondition = 1e-6 } };
        Assert.AreEqual(StructuralAnalysisStatus.IllConditioned, StructuralAnalysis.Solve(unbalanced, [], options).Status);
        Assert.AreEqual(StructuralAnalysisStatus.Cancelled, StructuralAnalysis.Solve(unbalanced, [],
            cancellationToken: new CancellationToken(true)).Status);
    }

    [TestMethod]
    public void SparseCoupledBarsAgreeWithAnalyticDisplacementsAndDenseSolver()
    {
        var model = new StructuralModel([new("a", Vector3d.Zero, StructuralDofs.All),
            new("b", Vector3d.UnitX, StructuralDofs.Y | StructuralDofs.Z),
            new("c", new(2, 0, 0), StructuralDofs.Y | StructuralDofs.Z),
            new("d", new(3, 0, 0), StructuralDofs.All)],
            [Bar("a-b", "a", "b"), Bar("b-c", "b", "c"), Bar("c-d", "c", "d")]);
        StructuralLoadTerm[] terms = [new(new("test", [new("b", new(100, 0, 0), default), new("c", new(-30, 0, 0), default)]))];
        StructuralAnalysisResult dense = StructuralAnalysis.Solve(model, terms);
        StructuralAnalysisResult sparse = StructuralAnalysis.Solve(model, terms, new() { DenseDegreeLimit = 0 });
        Assert.AreEqual(StructuralAnalysisStatus.Solved, sparse.Status);
        Relative(170 / (3 * E * Area), sparse.Nodes[1].TranslationMetres.X);
        Relative(40 / (3 * E * Area), sparse.Nodes[2].TranslationMetres.X);
        Relative(dense.Nodes[1].TranslationMetres.X, sparse.Nodes[1].TranslationMetres.X);
        Assert.AreEqual(LinearSolveStatus.Success, sparse.LinearSolve?.Status);
        Assert.IsTrue(sparse.LinearSolve?.BackwardError <= 1e-12);
    }

    private static StructuralMember Bar(string id, string a, string b) => new(id, a, b, StructuralMemberKind.AxialTruss, Material, Section);
    private static StructuralMember Frame(string id, string a, string b) => new(id, a, b, StructuralMemberKind.EulerBernoulliFrame, Material, Section, Vector3d.UnitZ);
    private static void Relative(double expected, double actual) => Assert.AreEqual(expected, actual, MathBcl.Abs(expected) * 1e-8);
}
