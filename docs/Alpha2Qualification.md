# Alpha 2 release qualification

Release source for `v1.0.0-alpha.2` builds from the ordinary solution and production project using .NET SDK 10.0.404. Qualification covers Windows x64. The tagged tree excludes the pending `QuantumDynamix.Vehicles` sources and `VehicleAssemblyTests`. The approved geometry uses the existing engineering and mathematics assemblies without new production dependencies.

## Regression and documentation

| Check | Scope | Result |
| --- | --- | --- |
| Debug and Release regressions | Release source | 624 passed per configuration, 0 failed, 0 skipped |
| Release regression against the documented SDK DLLs | Exact distributed pair | 624 passed, 0 failed, 0 skipped |
| Debug and Release regressions | Working checkout with pending vehicle work | 637 passed per configuration, 0 failed, 0 skipped |
| XML API generation | Release source | 763 existing CS1591 and 9 existing CS1573 warnings, 0 new public API warnings, 0 errors |
| Independent .NET 10 examples | Exact distributed pair | All three compiled and ran |

The release-scope suite consists of all 583 published Alpha 1 cases, 19 M2.1/M2.2 geometry cases, and 22 M2.3/M2.4 cases. The working checkout adds 13 pending vehicle cases. Tests cover analytical rational geometry, continuum chord and triangle bounds, sided knots and seams, degenerate normals, mesh winding, FP32 conversion, BVH comparisons against exhaustive search, integration, distance and intersection witnesses, track sweeps and transitions, revision handling, clearance, cancellation, and work limits.

## Compatibility and distribution

The compatibility baseline is the published Alpha 1 DLL pair. Reflection retained all 2,642 Alpha 1 public API entries. An unchanged Alpha 1-compiled consumer ran with the Alpha 2 DLLs and reproduced all ten numerical fingerprints. The release pair retains `QuantumDynamixLib, Version=1.0.0.0` and `QuantumDynamix.Mathematics, Version=0.1.0.0`, both neutral-culture unsigned assemblies. The engineering manifest depends on the companion project version `0.1.0-phaseb.1`. Both target `net10.0`.

The release ZIP contains the matching verified DLLs, XML documentation and dependency manifests, a public signature listing, the MIT license, engineering guides, three independent C# examples, the printable developer reference, benchmark documentation, and release notes. The accompanying SHA-256 file covers the ZIP. The same printable reference is available as a separate release asset.

## Reproduce from the release tag

~~~powershell
dotnet test QuantumDynamixLib.sln -c Debug
dotnet test QuantumDynamixLib.sln -c Release
dotnet build QuantumDynamixLib.csproj -c Release -p:GenerateDocumentationFile=true
~~~

The tag needs no vehicle-source filters. For the exact-pair regression, run the release-scope test binary with the two documented Release DLLs in its output directory. Compile the [independent examples](Alpha2DeveloperReference.md) against DLL references in separate .NET 10 consumer projects. For numerical coverage, qualification scope and performance limits, see the [geometry guide](Alpha2Geometry.md), [benchmark record](Alpha2Benchmarks.md), and [release notes](Alpha2ReleaseNotes.md#known-limitations).
