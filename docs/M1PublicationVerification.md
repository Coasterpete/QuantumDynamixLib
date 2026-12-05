# M1 publication verification

Verified on December 5, 2026, with .NET SDK 10.0.404 on Windows x64. The publication base was `169a717`. Work took place in the existing SDK checkout.

## Release scope

M1 includes CPU station and trajectory optimization, caller-owned internal batches, internal revisioned FVD preview and checkpoints, the opt-in adaptive arc-length seed experiment, and standalone DirectX 12 and Vulkan benchmark tooling. The public reconstruction and fit continue to use the reference FP64 path and independent forward verification. Both production assembly identities and the mandatory dependency graph are preserved.

The pending vehicle implementation, vehicle tests and guide, their project and README edits, and the unrelated solution and local instructions changes are outside the publication commit. The verification build used an MSBuild item exclusion for the pending vehicle sources and tests in the original working checkout. The pending solution change was a byte-order-mark change. Generated outputs and instrumented sources live under the ignored `artifacts/m1/publication` directory or the ignored benchmark directories.

## Build and regression checks

| Check | Result |
| --- | --- |
| Debug solution build | Succeeded, 0 warnings and 0 errors |
| Release solution build | Succeeded, 0 warnings and 0 errors |
| Debug published-scope regression suite | **583 passed**, 0 failed, 0 skipped |
| Release published-scope regression suite | **583 passed**, 0 failed, 0 skipped |
| Release SDK build with XML documentation | Succeeded, 772 documentation warnings and 0 errors |
| Existing compiled DLL consumer | Built against the published base and ran with the M1 DLLs without recompilation |
| Fresh .NET 10 DLL consumer | Compiled and ran the documented 10 m-radius rational quarter-circle example using only SDK binaries |
| Optional local NuGet consumer | Restored both packages from a local feed into an isolated cache and ran the same analytical check |

The earlier reported Debug and Release runs each had **596 passing** tests. Those runs included 13 pending vehicle tests. Both current suites exclude those tests.

The XML build reported 763 CS1591 warnings for missing public XML comments and nine CS1573 warnings for missing parameter tags. The warning codes and messages match the preceding M1 XML build. For example, CS1573 includes the state and time parameters of `ConstrainedMultibodyIntegrator.Step`. The documented DLLs were generated with the warnings visible.

## ABI and distribution

The baseline and publication builds had matching exported type and member listings across both assemblies, including assembly identities. The comparison contained 2,789 lines. The baseline-compiled console app reproduced the analytic quarter-circle length and midpoint against the publication DLLs. The same pre-M1-compiled benchmark consumer produced matching full-fixture fingerprints when swapping the two SDK DLLs.

The local ZIP contains both DLLs, both XML API files, both dependency manifests, the MIT license, and the SDK usage guide. A SHA-256 sidecar accompanies it. The optional packages are `QuantumDynamixLib.1.0.0-m1.local.nupkg` and `QuantumDynamix.Mathematics.0.1.0-phaseb.1.nupkg`. They include their managed DLLs, XML docs, and MIT licensing metadata. The consumer resolved the mathematics package transitively. The pack command reported that the existing package configuration omits NuGet readme metadata. The packages serve the local evaluation. [SDK distribution instructions](SDKDistribution.md)

## Performance and numerical checks

The milestone benchmark reports contain the longer measurement series. The publication recheck used the same FP64 configurations and compared the freshly built publication DLLs against the published base with the same consumer. The two 600 m baseline process measurements ranged from 2.925 to 5.824 s. The two publication measurements were 0.611 to 0.613 s. This short replay confirmed the direction of the improvement. The longer M1 CPU series provides the published 5.2× reconstruction and 89.6% allocation figures. The publication replay allocated 247.2 MB for the 600 m reconstruction compared with 2.326 GB on the base.

Both the 600 m distance-authored fixture and 262.5 m time-authored fixture reproduced the prior SHA-256 fingerprints, including the sampled reconstruction and curve data. The 600 m independent forward fit again completed with 207 controls, six passes, and 12,924 verification samples. The instrumented replay counted 7,112,100 reconstruction quadrature evaluations on the 600 m fixture. The time-authored fixture used 139 controls, six passes, and 5,828 verification samples.

The eight-edit replay reported low-curvature p95 values of **5.7, 7.1, and 7.2 ms** for early, middle, and late prepared edits. The varied fixture reported **79, 152, and 143 ms**, respectively. The 4,032 successful comparisons matched the fresh FP64 reconstruction and the four adjacent-station failures matched its diagnostic. Peak working set across the two fixtures and the seed probe was 197 MiB.

The adaptive seed replay again reduced inverse iterations from 19,182 to 15,075 for 4,096 queries. Wall-clock times in the initial mixed benchmark varied enough to obscure the median improvement. A separate eight-pair replay fixed the test process to one logical processor and alternated query order. The median fell from **1.035 to 0.803 s**, about **22%**, with all queries meeting the original 1e-9 m combined residual and error limit.

The fresh DirectX 12 and Vulkan sweep reproduced both earlier position error maxima of **8.40 µm in FP32** and **1.78e-14 m in FP64**. The first tested verified round-trip crossover remained **1,024 samples** at the median for all four variants. Vulkan FP64 had one higher p95 in its ascending series. The combined ascending and descending p95 at 1,024 was 0.152 ms versus 0.199 ms on the CPU, confirming the crossover for this measurement. At 262,144 samples the fresh CPU median was 50.3 ms. Verified GPU medians were 1.14–1.28 ms in FP32 and 1.86–1.96 ms in FP64.

M1's known limits include above-target preview latency under varied curvature and banking, nested squared-speed quadrature for general nonzero longitudinal acceleration, and GPU results qualified for positions on the measured NURBS fixture. The GPU probes remain standalone. [CPU performance and conditions](M1CpuStationEvaluation.md) · [Incremental reconstruction and tolerances](M1IncrementalReconstruction.md) · [GPU experiment and limits](M1GpuComputeBenchmark.md)
