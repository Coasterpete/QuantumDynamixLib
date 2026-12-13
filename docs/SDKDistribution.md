# QuantumDynamixLib SDK distribution

QuantumDynamixLib is a standalone C#/.NET 10 engineering SDK. Applications use the public types in the engineering DLL and deploy its matching mathematics DLL. The SDK uses the [MIT license](../LICENSE).

## Download Alpha 3

The Windows x64-qualified pre-release includes the matching DLLs, XML documentation, dependency manifests, MIT license, developer handbook, engineering guides, 12 independent C# examples, and qualification records. Download the SDK ZIP and its SHA-256 sidecar from the release page. [Official Alpha 3 pre-release](https://github.com/Coasterpete/QuantumDynamixLib/releases/tag/v1.0.0-alpha.3)

Run these commands in the download directory. The checksum must match the sidecar before extraction. The example uses the DLLs alongside the extracted usage guide.

```powershell
$zip = 'QuantumDynamixLib-SDK-v1.0.0-alpha.3.zip'
$expected = (Get-Content -LiteralPath "$zip.sha256") -split '\s+' | Select-Object -First 1
if ((Get-FileHash -Algorithm SHA256 -LiteralPath $zip).Hash -ine $expected) {
    throw 'SDK ZIP SHA-256 mismatch.'
}
Expand-Archive -LiteralPath $zip -DestinationPath './QuantumDynamixLib-SDK'
dotnet run --project ./QuantumDynamixLib-SDK/examples/Example01 -c Release
```

The release tag identifies the source of the preserved, prequalified ZIP. Its `SOURCE-REVISION.txt` identifies the Alpha 2 commit used as the candidate's build base. `production-source.sha256` records the 150 build and source files checked against the release commit. `qualification/dlls.sha256` identifies the two distributed binaries. [Qualification and performance limits](Alpha3Qualification.md) · [Developer handbook](Alpha3DeveloperHandbook.md)

## Build the SDK

From the repository root, use the .NET 10 SDK selected in `global.json`.

```powershell
dotnet build QuantumDynamixLib.csproj -c Release -p:GenerateDocumentationFile=true
```

A DLL distribution includes:

| File | Purpose |
| --- | --- |
| `QuantumDynamixLib.dll` | Public engineering API |
| `QuantumDynamix.Mathematics.dll` | Shared numerical kernels used by the engineering assembly |
| `QuantumDynamixLib.xml`, `QuantumDynamix.Mathematics.xml` | XML API documentation for tooling |
| `QuantumDynamixLib.deps.json`, `QuantumDynamix.Mathematics.deps.json` | Build manifests for the corresponding libraries |
| `LICENSE` | MIT license |
| `SDK-Usage.md` | These integration instructions when supplied with the DLL bundle |

The default engineering build output is `bin/Release/net10.0`. The companion build output is `QuantumDynamix.Mathematics/bin/Release/net10.0`. Take both sets from the same build. Alpha 3 adds zero XML documentation warnings to the existing published inventory. [Alpha 3 qualification](Alpha3Qualification.md)

## Earlier pre-releases

The historical SDK assets remain available for consumers pinned to their compatible DLL pair. [Alpha 1 pre-release](https://github.com/Coasterpete/QuantumDynamixLib/releases/tag/v1.0.0-alpha.1) · [Alpha 2 pre-release](https://github.com/Coasterpete/QuantumDynamixLib/releases/tag/v1.0.0-alpha.2) · [Alpha 2 qualification](Alpha2Qualification.md)

## Use the DLL bundle in a separate application

Create or open a .NET 10 application. Copy the DLLs, XML files and manifests into a local `sdk` folder, then add the two references to the application's project file.

```xml
<ItemGroup>
  <Reference Include="QuantumDynamixLib">
    <HintPath>sdk/QuantumDynamixLib.dll</HintPath>
    <Private>true</Private>
  </Reference>
  <Reference Include="QuantumDynamix.Mathematics">
    <HintPath>sdk/QuantumDynamix.Mathematics.dll</HintPath>
    <Private>true</Private>
  </Reference>
</ItemGroup>
```

`HintPath` is relative to the application project. The application build copies the DLLs and writes its own runtime manifests. Keep the application output together when deploying it.

Start with this public API example in `Program.cs`. It computes the length of a 10 m-radius rational quadratic quarter circle and resolves its midpoint by station.

```csharp
using System;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;

Vector3d[] controls = [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)];
var curve = SplineCurve3d.Clamped(controls, 2, [1, Math.Sqrt(0.5), 1]);
var arc = new ArcLengthMap(curve);
double parameter = arc.Invert(arc.Length / 2).Parameter;
Console.WriteLine($"Length {arc.Length:F6} m, midpoint {curve.Evaluate(parameter).Position}");
```

Run it with `dotnet run -c Release`. The expected length is about `15.707963` m and the midpoint has X and Y coordinates near `7.071068` m.

### Verify the local Beta checkpoint APIs

Build a local matched DLL and XML pair in the SDK checkout. The standalone qualification project uses assembly references to that pair and has no SDK project reference. Run `smoke` with the absolute path to the staged pair. Use `preview 100` for 100 warm edits per window and domain, or `fit 7` for seven full reconstruction and verified-fit repetitions after a cold measurement.

```powershell
dotnet run --project tools/BetaQualification/BetaQualification.csproj -c Release `
    -p:SdkDirectory=C:/DEV1/QuantumDynamixLib/artifacts/beta-gates/staged-verified -- smoke
```

The smoke run covers public preview, directed rail geometry, route footprints, parameterized loads, the independent clock, engineering interchange, frictionless support, and a reduced frozen Coulomb certificate with a round-tripped contact resultant. Use the published Alpha bundle for the currently published release. [Programming handbook](SDKProgrammingHandbook.md) · [Qualification consumer](../tools/BetaQualification/BetaQualification.csproj)

The local December 2026 candidate retained **2,642 Alpha 1**, **4,003 Alpha 2**, and **6,256 Alpha 3** reflected API entries. The original precompiled Alpha 2 and Alpha 3 assemblies passed all **624** and **724** cases with the same staged library pair used by the standalone smoke. All **17** archived consumer outputs matched. Historical Alpha qualification records remain the evidence for those published bundles. [Beta continuation gates](EngineeringGapAnalysis.md#current-integration-and-qualification-gaps)

The retained development suite passed **813** tests in Debug and Release, including replay with the verified staged pair. A comparison by case name retained all **802** prior development cases. The reduced sliding regression checks analytical post-impulse motion and still tests unresolved publication under exhausted work. Both representative 24-wheel entrances return `UnresolvedMotion` in the recorded production checks. The SDK and Mathematics XML documentation accompany the staged DLLs. [Checkpoint provenance and focused verification](BetaCheckpoint.md) · [Level C verification evidence](BetaLevelCVerification.md)

## Evaluate NuGet in a local feed

The mathematics expansion uses `QuantumDynamix.Mathematics 0.1.1-functions.1` and retains assembly version `0.1.0.0`. See the [local handoff](ProjectPDMathematicsHandoff.md) for package provenance, standalone use, and qualification guidance.

### Historical local package evaluation

The commands in this subsection describe the historical Phase B evaluation. Run them from the corresponding historical source to reproduce those package version references. The original pinned package is preserved separately.

```powershell
dotnet pack QuantumDynamix.Mathematics/QuantumDynamix.Mathematics.csproj -c Release -p:GenerateDocumentationFile=true -o artifacts/local-feed
dotnet pack QuantumDynamixLib.csproj -c Release -p:GenerateDocumentationFile=true --version-suffix m1.local -o artifacts/local-feed
```

For the evaluated package pair, reference `QuantumDynamixLib` version `1.0.0-m1.local` in a .NET 10 project. Restore from the local directory into an isolated package cache. The engineering package resolves `QuantumDynamix.Mathematics` version `0.1.0-phaseb.1` through its project-derived dependency.

```xml
<ItemGroup>
  <PackageReference Include="QuantumDynamixLib" Version="1.0.0-m1.local" />
</ItemGroup>
```

```powershell
dotnet restore --source PATH_TO_LOCAL_FEED --packages PATH_TO_ISOLATED_CACHE
dotnet run -c Release --no-restore
```

Use an isolated cache for this evaluation because the mathematics package retains its pinned version. The repository's verified DLL distribution remains available for direct references.
