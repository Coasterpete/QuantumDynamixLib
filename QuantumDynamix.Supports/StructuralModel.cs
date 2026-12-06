using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Supports;

/// <summary>Translational and rotational degrees of freedom of a three-dimensional node or member end.</summary>
[Flags]
public enum StructuralDofs
{
    /// <summary>No selected axes.</summary>
    None = 0,
    /// <summary>Translation along X.</summary>
    X = 1,
    /// <summary>Translation along Y.</summary>
    Y = 2,
    /// <summary>Translation along Z.</summary>
    Z = 4,
    /// <summary>Rotation about X.</summary>
    RotateX = 8,
    /// <summary>Rotation about Y.</summary>
    RotateY = 16,
    /// <summary>Rotation about Z.</summary>
    RotateZ = 32,
    /// <summary>All translations.</summary>
    Translations = X | Y | Z,
    /// <summary>All rotations.</summary>
    Rotations = RotateX | RotateY | RotateZ,
    /// <summary>All degrees of freedom.</summary>
    All = Translations | Rotations
}

/// <summary>World position and zero-displacement restraints at one model node.</summary>
/// <param name="Id">Ordinal case-sensitive node identifier.</param>
/// <param name="PositionMetres">Position in world metres.</param>
/// <param name="Restraints">Fixed world degrees of freedom.</param>
public sealed record StructuralNode(string Id, Vector3d PositionMetres, StructuralDofs Restraints = StructuralDofs.None);

/// <summary>Linear-elastic material stiffness in pascals.</summary>
/// <param name="YoungsModulusPascals">Positive Young's modulus.</param>
/// <param name="ShearModulusPascals">Positive shear modulus used for frame torsion.</param>
public readonly record struct StructuralMaterial(double YoungsModulusPascals, double ShearModulusPascals);

/// <summary>Constant section properties about the member's local principal axes.</summary>
/// <param name="AreaSquareMetres">Positive area in m².</param>
/// <param name="SecondMomentYMetresToFourth">Second moment about local Y in m⁴.</param>
/// <param name="SecondMomentZMetresToFourth">Second moment about local Z in m⁴.</param>
/// <param name="TorsionConstantMetresToFourth">Saint-Venant torsion constant in m⁴.</param>
/// <param name="SectionModulusYMetresCubed">Optional minimum elastic section modulus about local Y in m³.</param>
/// <param name="SectionModulusZMetresCubed">Optional minimum elastic section modulus about local Z in m³.</param>
public readonly record struct StructuralSection(double AreaSquareMetres, double SecondMomentYMetresToFourth = 0,
    double SecondMomentZMetresToFourth = 0, double TorsionConstantMetresToFourth = 0,
    double? SectionModulusYMetresCubed = null, double? SectionModulusZMetresCubed = null);

/// <summary>Small-displacement structural member formulation.</summary>
public enum StructuralMemberKind
{
    /// <summary>Pin-ended, axial-only bar.</summary>
    AxialTruss,
    /// <summary>Euler–Bernoulli frame with axial, torsional, and biaxial bending stiffness.</summary>
    EulerBernoulliFrame
}

/// <summary>One straight prismatic member with defined material, section, local axes, and releases.</summary>
/// <param name="Id">Ordinal case-sensitive member identifier.</param>
/// <param name="NodeAId">Endpoint at local X equal to zero.</param>
/// <param name="NodeBId">Endpoint at increasing local X.</param>
/// <param name="Kind">Axial or frame formulation.</param>
/// <param name="Material">Constant linear-elastic properties.</param>
/// <param name="Section">Constant cross-section properties.</param>
/// <param name="ReferenceZ">Nonparallel world reference for local positive Z, required for frames.</param>
/// <param name="ReleaseA">Released local degrees of freedom at endpoint A.</param>
/// <param name="ReleaseB">Released local degrees of freedom at endpoint B.</param>
public sealed record StructuralMember(string Id, string NodeAId, string NodeBId, StructuralMemberKind Kind,
    StructuralMaterial Material, StructuralSection Section, Vector3d ReferenceZ = default,
    StructuralDofs ReleaseA = StructuralDofs.None, StructuralDofs ReleaseB = StructuralDofs.None);

/// <summary>Applied world force and moment at one modeled node.</summary>
/// <param name="NodeId">Destination node identifier.</param>
/// <param name="ForceNewtons">World force in N.</param>
/// <param name="MomentNewtonMetres">World moment about the destination node in N·m.</param>
public readonly record struct StructuralNodeLoad(string NodeId, Vector3d ForceNewtons, Vector3d MomentNewtonMetres)
{
    /// <summary>Maps a world force and moment to the supplied structural node.</summary>
    /// <param name="node">Node where the equivalent force and moment are applied.</param>
    /// <param name="applicationPointMetres">World reference point of the supplied force and moment.</param>
    /// <param name="forceNewtons">Applied world force in N.</param>
    /// <param name="momentAtApplicationPointNewtonMetres">World moment at the application point in N·m.</param>
    /// <returns>The same force and the moment shifted to the node.</returns>
    public static StructuralNodeLoad Map(StructuralNode node, Vector3d applicationPointMetres,
        Vector3d forceNewtons, Vector3d momentAtApplicationPointNewtonMetres = default)
    {
        ArgumentNullException.ThrowIfNull(node);
        return new(node.Id, forceNewtons,
            momentAtApplicationPointNewtonMetres + Vector3d.Cross(applicationPointMetres - node.PositionMetres, forceNewtons));
    }
}

/// <summary>Immutable collection of point loads representing one linear static load case.</summary>
public sealed class StructuralLoadCase
{
    /// <summary>Caller-selected load case identifier.</summary>
    public string Id { get; }
    /// <summary>Assigned nodal loads.</summary>
    public IReadOnlyList<StructuralNodeLoad> Loads { get; }

    /// <summary>Copies a named sequence of nodal loads.</summary>
    /// <param name="id">Descriptive case identifier.</param>
    /// <param name="loads">Nodal world forces and moments.</param>
    public StructuralLoadCase(string id, IEnumerable<StructuralNodeLoad> loads)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        ArgumentNullException.ThrowIfNull(loads);
        Id = id;
        Loads = Array.AsReadOnly(loads.ToArray());
    }
}

/// <summary>A linear combination term weighting one static load case.</summary>
/// <param name="Case">Load case to include.</param>
/// <param name="Factor">Finite dimensionless multiplier, including negative factors.</param>
public readonly record struct StructuralLoadTerm(StructuralLoadCase Case, double Factor = 1);

/// <summary>Immutable nodes and members for preliminary linear static analysis.</summary>
public sealed class StructuralModel
{
    internal Dictionary<string, int> NodeIndices { get; } = new(StringComparer.Ordinal);
    /// <summary>Nodes in the original definition order.</summary>
    public IReadOnlyList<StructuralNode> Nodes { get; }
    /// <summary>Members in the original definition order.</summary>
    public IReadOnlyList<StructuralMember> Members { get; }

    /// <summary>Copies definitions and validates material, section, ID, and endpoint contracts.</summary>
    /// <param name="nodes">Nodes in a common right-handed world system.</param>
    /// <param name="members">Straight members between distinct nodes.</param>
    public StructuralModel(IEnumerable<StructuralNode> nodes, IEnumerable<StructuralMember> members)
    {
        ArgumentNullException.ThrowIfNull(nodes);
        ArgumentNullException.ThrowIfNull(members);
        StructuralNode[] nodeArray = nodes.ToArray();
        StructuralMember[] memberArray = members.ToArray();
        if (nodeArray.Length == 0 || memberArray.Length == 0)
        { throw new ArgumentException("Supply at least one structural node and member."); }
        for (int i = 0; i < nodeArray.Length; i++)
        {
            StructuralNode node = nodeArray[i];
            if (node is null || string.IsNullOrWhiteSpace(node.Id) || !NodeIndices.TryAdd(node.Id, i)
                || (node.Restraints & ~StructuralDofs.All) != 0)
            { throw new ArgumentException("Nodes must have unique IDs and valid restraints.", nameof(nodes)); }
        }
        var ids = new HashSet<string>(StringComparer.Ordinal);
        foreach (StructuralMember member in memberArray)
        {
            if (member is null || string.IsNullOrWhiteSpace(member.Id) || !ids.Add(member.Id)
                || member.NodeAId is null || member.NodeBId is null || !NodeIndices.TryGetValue(member.NodeAId, out int a)
                || !NodeIndices.TryGetValue(member.NodeBId, out int b) || a == b
                || nodeArray[a].PositionMetres == nodeArray[b].PositionMetres
                || !Enum.IsDefined(member.Kind) || !Positive(member.Material.YoungsModulusPascals)
                || !Positive(member.Section.AreaSquareMetres) || (member.ReleaseA & ~StructuralDofs.All) != 0
                || (member.ReleaseB & ~StructuralDofs.All) != 0)
            { throw new ArgumentException("Invalid member identifier, endpoints, stiffness, or releases.", nameof(members)); }

            StructuralSection s = member.Section;
            if (s.SectionModulusYMetresCubed is double sy && !Positive(sy) || s.SectionModulusZMetresCubed is double sz && !Positive(sz))
            { throw new ArgumentException($"Member '{member.Id}' specifies an invalid elastic section modulus.", nameof(members)); }
            if (member.Kind == StructuralMemberKind.EulerBernoulliFrame
                && (!Positive(member.Material.ShearModulusPascals) || !Positive(s.SecondMomentYMetresToFourth)
                    || !Positive(s.SecondMomentZMetresToFourth) || !Positive(s.TorsionConstantMetresToFourth) || member.ReferenceZ == default)
                || member.Kind == StructuralMemberKind.AxialTruss && (member.ReleaseA != StructuralDofs.None || member.ReleaseB != StructuralDofs.None))
            { throw new ArgumentException($"Member '{member.Id}' has incompatible section, frame axes, or releases.", nameof(members)); }
        }
        Nodes = Array.AsReadOnly(nodeArray);
        Members = Array.AsReadOnly(memberArray);
    }

    private static bool Positive(double value) => double.IsFinite(value) && value > 0;
}

/// <summary>Iteration and numerical scale choices for the preliminary static analysis.</summary>
public sealed class StructuralAnalysisOptions
{
    /// <summary>Rotation coordinate scale in metres per radian, used to balance translated and rotated coordinates.</summary>
    public double RotationLengthMetres { get; init; } = 1;
    /// <summary>Largest number of reduced degrees of freedom using dense rank-aware factorization.</summary>
    public int DenseDegreeLimit { get; init; } = 256;
    /// <summary>Controls backward error, rank and condition thresholds, and iterative work.</summary>
    public LinearSolveOptions LinearOptions { get; init; } = new();
}

/// <summary>Numerical outcome of the preliminary structural calculation.</summary>
public enum StructuralAnalysisStatus
{
    /// <summary>Solution and supported numerical checks passed.</summary>
    Solved,
    /// <summary>A structural degree of freedom has exactly zero stiffness.</summary>
    Mechanism,
    /// <summary>Numerical rank was insufficient for a unique static solution.</summary>
    RankDeficient,
    /// <summary>The system is sensitive or failed a positive-definite factorization.</summary>
    IllConditioned,
    /// <summary>A released member end could not be condensed to a unique elastic response.</summary>
    UnresolvedRelease,
    /// <summary>Large sparse solution satisfies the residual target while rank remains unverified.</summary>
    RankUnverified,
    /// <summary>Input geometry or calculated quantities cannot be represented accurately.</summary>
    NumericalFailure,
    /// <summary>Iterative work was exhausted or the candidate failed its residual check.</summary>
    Unresolved,
    /// <summary>Cancellation was observed.</summary>
    Cancelled
}

/// <summary>World displacement and support reaction at one node.</summary>
/// <param name="NodeId">Modeled node ID.</param>
/// <param name="TranslationMetres">Small translational displacement in m.</param>
/// <param name="RotationRadians">Small world-axis rotation vector in rad.</param>
/// <param name="ReactionForceNewtons">World support force on the model in N.</param>
/// <param name="ReactionMomentNewtonMetres">World support moment on the model in N·m.</param>
public readonly record struct StructuralNodeResult(string NodeId, Vector3d TranslationMetres, Vector3d RotationRadians,
    Vector3d ReactionForceNewtons, Vector3d ReactionMomentNewtonMetres);

/// <summary>Generalized end loads in member-local axes acting on the member.</summary>
/// <param name="ForceNewtons">Local axial and shear forces in N.</param>
/// <param name="MomentNewtonMetres">Local torsional and bending moments in N·m.</param>
public readonly record struct StructuralEndLoad(Vector3d ForceNewtons, Vector3d MomentNewtonMetres);

/// <summary>Member end loads and preliminary normal-stress diagnostics.</summary>
/// <param name="MemberId">Modeled member ID.</param>
/// <param name="EndA">End loading at the local origin.</param>
/// <param name="EndB">End loading at increasing local X.</param>
/// <param name="AxialStressPascals">Uniform axial stress in Pa, positive in tension.</param>
/// <param name="MaximumNormalStressBoundPascals">Absolute axial-plus-bending stress bound in Pa when section moduli are supplied.</param>
public readonly record struct StructuralMemberResult(string MemberId, StructuralEndLoad EndA, StructuralEndLoad EndB,
    double AxialStressPascals, double? MaximumNormalStressBoundPascals);

/// <summary>Immutable static analysis result and numerical diagnostics.</summary>
/// <param name="Status">Outcome of the analysis.</param>
/// <param name="Nodes">Available nodal displacements and support reactions.</param>
/// <param name="Members">Available member end loads and stresses.</param>
/// <param name="FreeDegrees">Reduced degrees of freedom after restraints.</param>
/// <param name="LinearSolve">Shared solver diagnostics, when a linear system was solved.</param>
/// <param name="ForceResidualNewtons">Net world force from prescribed loads and recovered support reactions.</param>
/// <param name="MomentResidualNewtonMetres">Net world moment about the first model node.</param>
/// <param name="MaximumFreeForceResidualNewtons">Largest absolute free translational balance residual.</param>
/// <param name="MaximumFreeMomentResidualNewtonMetres">Largest absolute free rotational balance residual.</param>
/// <param name="FailedMemberId">Member that failed geometry or release evaluation, if known.</param>
public sealed record StructuralAnalysisResult(StructuralAnalysisStatus Status, IReadOnlyList<StructuralNodeResult> Nodes,
    IReadOnlyList<StructuralMemberResult> Members, int FreeDegrees, LinearSolveResult? LinearSolve,
    Vector3d? ForceResidualNewtons, Vector3d? MomentResidualNewtonMetres, double? MaximumFreeForceResidualNewtons,
    double? MaximumFreeMomentResidualNewtonMetres, string? FailedMemberId);
