# Preliminary structural analysis

`StructuralModel` holds immutable world-space nodes and straight, prismatic members. `AxialTruss` models a pin-ended member with stiffness \(EA/L\). `EulerBernoulliFrame` includes the same axial term, Saint-Venant torsion \(GJ/L\), and Euler–Bernoulli bending in both local principal planes. The frame assumes small displacement and rotation, linear elasticity, and constant section properties. The caller defines material in pascals, dimensions in metres, applied force in newtons, and moment in newton-metres.

The local X axis points from node A to node B. The frame projects the supplied world reference Z into the section plane and forms right-handed axes. Node restraints operate on world axes. Member releases operate on local axes. The release calculation eliminates released coordinates with a local Schur complement and enforces zero transmitted load for each released coordinate. An unresolved release block returns an explicit status. With axial trusses, unloaded unrestrained nodal rotations are omitted. A load on an unrestrained inactive rotation reports a mechanism.

The assembled reduced stiffness uses deterministic sparse contributions. Small systems use rank-aware diagonally scaled Cholesky. Larger systems use diagonally preconditioned conjugate gradients. The sparse result is qualified as solved when conservative diagonal-dominance bounds establish positive definiteness and sufficient conditioning. Otherwise a converged sparse candidate is returned as `RankUnverified`. Exact free zero stiffness reports `Mechanism`. The dense path distinguishes unresolved rank and conditioning. The rotation length expresses nodal rotations as trial length coordinates during assembly, and physical rotational output is reported in radians.

The recovery step evaluates member end forces in local axes and support reactions in world axes. Free-degree residuals compare recovered internal loads with the applied loads. Global force and moment residuals combine reactions and applied loads about the first defined node. Optional section moduli provide an absolute axial-plus-bending normal stress bound for the supported nodal-load model. `StructuralNodeLoad.Map` shifts a supplied force and moment to a chosen node through the moment arm. Static point load cases and their weighted combinations are supported.

```csharp
using System;
using QuantumDynamix.Math;
using QuantumDynamix.Supports;

var nodes = new StructuralNode[]
{
    new("foundation", Vector3d.Zero, StructuralDofs.All),
    new("track", new Vector3d(2, 0, 0), StructuralDofs.Y | StructuralDofs.Z)
};
var bar = new StructuralMember("brace", "foundation", "track",
    StructuralMemberKind.AxialTruss, new StructuralMaterial(200e9, 80e9),
    new StructuralSection(0.01));
var loads = new StructuralLoadCase("track reaction",
    [new("track", new Vector3d(1500, 0, 0), Vector3d.Zero)]);
var result = StructuralAnalysis.Solve(new StructuralModel(nodes, [bar]), [new(loads)]);
Console.WriteLine(result.Status);
Console.WriteLine(result.Nodes[1].TranslationMetres.X);
Console.WriteLine(result.Nodes[0].ReactionForceNewtons.X);
```

The expected displacement from \(FL/(EA)\) is 1.5 µm and the support reaction acts toward negative X with magnitude 1,500 N. This static model supports preliminary force and deformation comparisons. Further qualification for fabrication, fatigue, local buckling, contact, connection stresses, or construction requires models and evidence for those quantities.

## Structural benchmark

`alpha3-structural-paired-bars-v1` contains 500 independent paired-node cells. Each cell has three equal axial bars of 1 m length, two fully restrained outer nodes, and two interior nodes free along X. There are 2,000 nodes, 1,500 members, and 1,000 free degrees. Each reduced cell is \(k\begin{bmatrix}2 & -1\\-1 & 2\end{bmatrix}\), with \(k=2\times10^9\) N/m. With point loads \(F_b,F_c\), the interior displacements are \((2F_b+F_c)/(3k)\) and \((F_b+2F_c)/(3k)\). Initial loads vary by cell. Every run checks displacements and reactions at the 1e-8 relative criterion, the 1e-12 backward error criterion, and explicit absolute zero-equilibrium limits.

On Windows x64 .NET 10.0.15 and an Intel Core i7-14700KF, cold assembly and solution took 27.16 ms. Thirty warm assembly/solve/recovery runs took 1.326 ms median and 3.057 ms p95. All runs used two PCG iterations. Maximum current-thread allocation was 3,060,312 bytes, maximum process working set was 52,781,056 bytes, and maximum backward error was 8.79e-16. Maximum displacement error was 6.62e-23 m and maximum reaction error was 1.35e-13 N. This sparse axial fixture meets the 1 s p95 objective, with verification time recorded separately. Coupled frame and ill-conditioned structural scaling need workload-specific measurements.

Build the existing benchmark against the Alpha 3 Release DLL pair. Its default Alpha 2-compatible mode stays available by selecting the Alpha 2 pair and omitting the Alpha 3 option.

```powershell
$sdk = (Resolve-Path './bin/Release/net10.0').Path
dotnet build tools/M2GeometryBenchmark/M2GeometryBenchmark.csproj -c Release --artifacts-path artifacts/alpha3/structural-benchmark '-p:Alpha3Api=true' "-p:SdkBinaries=$sdk"
dotnet ./artifacts/alpha3/structural-benchmark/bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll structure 30
```
