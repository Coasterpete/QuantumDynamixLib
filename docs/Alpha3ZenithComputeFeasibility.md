# Alpha 3 C# compute feasibility

The tools-only Zenith.NET probe verified rational NURBS positions against the exact distributed Alpha 2 FP64 SDK DLLs on DirectX 12 and Vulkan. FP32, FP64, and mixed-precision dispatches all passed the ordinary position fixture. The mixed path stores FP32 inputs and outputs and evaluates the recurrence in FP64. It improves the tested position error and retains the rounding already present in its FP32 inputs.

The probe pins Zenith.NET DirectX 12, Vulkan, and compiler packages to 1.1.0. That compiler uses Slangc.NET 2026.18.0. The production projects are independent of these packages. The test machine used Windows x64, .NET SDK 10.0.404, a Core i7-14700KF with 28 logical CPUs, and an RTX 4070 with driver 617.42 and 12,282 MiB reported VRAM. The earlier native M1 probes used the same ordinary position fixture and compared GPU execution with one CPU worker. [Native M1 timing and numerical record](M1GpuComputeBenchmark.md) · [Zenith.NET release source](https://github.com/qian-o/Zenith.NET/tree/v1.1.0)

## Position results

The fixture is a clamped degree-five curve with 256 weighted controls, an approximately 25.5 m span along X, and weighted control coefficients in `[0.75, 1.25]`. It uses seven shuffled batches from 64 to 262,144 parameters. Each series has four warm-ups and 15 measured runs. The probe compares SDK scalar, optimized SDK batch, FP64 SIMD homogeneous de Boor, and SDK batch on up to eight CPU workers. It checks each GPU position against the SDK FP64 rational-basis result by Euclidean distance. It separately reads back and verifies the first resident dispatch per size. Tables report median and nearest-rank p95 in milliseconds.

| Backend and precision | 16,384 verified / CPU8 | 262,144 verified / CPU8 | 262,144 resident | Maximum position error |
| --- | ---: | ---: | ---: | ---: |
| DirectX 12 FP32 | 0.612 / 0.687 vs 0.671 / 0.807 | 12.645 / 14.567 vs 9.480 / 13.148 | 1.297 / 2.403 | 7.774 × 10⁻⁶ m |
| DirectX 12 FP64 | 0.654 / 0.746 vs 0.813 / 0.920 | 15.944 / 17.987 vs 9.683 / 13.784 | 4.234 / 6.461 | 1.777 × 10⁻¹⁴ m |
| DirectX 12 mixed | 0.654 / 0.768 vs 0.547 / 0.806 | 14.816 / 17.678 vs 9.865 / 13.117 | 4.337 / 7.210 | 1.596 × 10⁻⁶ m |
| Vulkan FP32 | 0.614 / 0.707 vs 0.673 / 0.828 | 11.284 / 13.518 vs 10.232 / 14.372 | 0.929 / 1.718 | 8.396 × 10⁻⁶ m |
| Vulkan FP64 | 0.631 / 0.667 vs 0.800 / 0.820 | 17.109 / 18.304 vs 10.580 / 13.310 | 4.839 / 6.290 | 1.778 × 10⁻¹⁴ m |
| Vulkan mixed | 0.609 / 0.691 vs 0.577 / 0.806 | 15.668 / 18.104 vs 10.147 / 11.461 | 4.782 / 7.042 | 1.596 × 10⁻⁶ m |

The final replay first beat both fastest-CPU percentiles at 16,384 samples for FP32 and FP64, and 65,536 for mixed. At 262,144 samples the CPU retained the fastest median in all six variants. The first warm resident crossover was 1,024 samples for DirectX 12 and Vulkan FP32, and 4,096 for Vulkan FP64 and mixed. An earlier sweep at the same numerical settings gave a slightly different crossover, which illustrates the effect of run-to-run timing variability. For the largest Vulkan FP32 workload, GPU kernel time was 0.334 ms median while complete host verification took 8.157 ms median. A resident consumer can avoid readback and host verification on each dispatch once the workload and its numerical contract are qualified.

Across the six position sweeps, managed allocations were zero on the calling thread during each measured warmed verified round trip. The highest sampled process working set was 462.4 MiB. At 262,144 samples the logically requested buffer footprint was about 8.0 MiB for FP32 and mixed, and 16.0 MiB for FP64. These footprints include staging and readback, and exclude driver heaps and allocation alignment. In a separate Vulkan FP64 replay, the adapter-wide VRAM samples ranged from 2,888 to 2,959 MiB, including other processes. Device setup ranged from 366 to 440 ms and shader compilation plus pipeline creation took 193 to 216 ms in the final position replay.

## Accuracy and backend checks

The separate optional first-derivative dispatch differentiates the homogeneous de Boor recursion and applies the quotient rule after projection. At 16,384 sites, the max FP64 derivative errors were 1.373 × 10⁻¹¹ m per unit of parameter on DirectX 12 and 2.070 × 10⁻¹¹ on Vulkan. Mixed gave 0.0018582 m per unit of parameter on both backends, within its predefined 0.002 limit. FP32 gave 0.003869 on DirectX 12 and 0.006166 on Vulkan, exceeding that limit. This confirms that the position qualification and first-derivative qualification have different precision requirements.

Separate validation-layer runs exercised repeated knots with weights from 10⁻⁵ to 10⁵, a periodic seam, and constant degenerate position data on both APIs in all three precisions. These position checks passed. At a world origin of 10¹⁶ m, CPU and GPU positions diverged by 4 m in FP64 and about 2.73 × 10⁸ m in FP32 and mixed. The probe flags these cases for authoritative CPU evaluation. Local coordinate fitting and caller-supplied tolerances are needed when absolute coordinates dominate the geometry. A matching CPU result alone cannot recover geometry that was lost when authoring large absolute coordinates.

The DirectX 12 validation layer identified a device-removal trigger during the initial resident test. Zenith 1.1.0 mapped a generic `All` global barrier stage to a common access mask combined with a shader-specific succeeding access. The probe now uses explicit copy and compute stages for the resident dependency. Both backend validation runs completed after that change. Cancellation is observed between submissions, and the probe waits for each in-flight submission before buffer disposal. Deliberate device-loss recovery, asynchronous revision supersession, broader device coverage, and application integration remain open for qualification. A production backend requires separate approval and workload qualification.

## Surface first partials

The surface probe evaluates a positive-weight rational 33-by-21 control grid with independent degrees 3 and 4 at 16,384 sites. It blends U rows in homogeneous coordinates, carries their U derivatives through the V blend, and uses the quotient rule on both partials. The verification compares position, ∂position/∂u, and ∂position/∂v with the SDK FP64 surface evaluator. Across all six modes, the worst first-partial errors were 1.638 × 10⁻⁴ m per unit parameter in FP32, 2.339 × 10⁻⁵ in mixed, and 2.408 × 10⁻¹³ in FP64. All modes met their predefined position and partial tolerances. With 15 measured repeats, verified GPU median times ranged from 1.472 to 1.653 ms, and resident medians ranged from 0.115 to 0.304 ms. This probe measured the GPU first-partial workload. The CPU oracle computed derivatives through second order for accuracy comparison.

## Conservative AABB pairs

The broad-phase probe evaluates 65,536 supplied pairs of axis-aligned boxes. It rounds minima down and maxima up to enclose the FP64 input boxes in FP32. The fixture includes ordinary overlaps, touching boxes, gaps of one FP64 rounding step, definite separation, and translations near 10¹⁶ m. Both APIs returned 49,297 candidates, including 16,529 additional candidates introduced by outward rounding, with zero sampled misses against the SDK FP64 overlap predicate. Candidate acceptance requires the appropriate narrow-phase check.

| Backend | SDK FP64 scalar p50 / p95 | Verified GPU p50 / p95 | Resident GPU p50 / p95 |
| --- | ---: | ---: | ---: |
| DirectX 12 | 0.244 / 0.616 ms | 30.155 / 30.471 ms | 0.103 / 0.289 ms |
| Vulkan | 0.205 / 0.246 ms | 29.462 / 29.691 ms | 0.154 / 0.292 ms |

The full GPU path includes converting every box bound, staging, dispatch, readback, and checking all candidates. The resident path starts with prepacked boxes. The probe tests supplied pairs. Spatial-index traversal and candidate generation remain separate workloads.

## Reproduce

The commands use the pinned packages from a local NuGet cache and the exact published Alpha 2 DLL pair under `artifacts/alpha2/publication/verified-extract`. Specify `-p:SdkBinaries=<path>` at build time to change the reference pair. Run from the permanent checkout.

```powershell
$project = 'tools/ZenithComputeProbe/ZenithComputeProbe.csproj'
$output = 'artifacts/alpha3/zenith'
dotnet restore $project --artifacts-path $output --source "$env:USERPROFILE/.nuget/packages" -p:NuGetAudit=false
dotnet build $project -c Release --artifacts-path $output --no-restore
$probe = "$output/bin/ZenithComputeProbe/release/ZenithComputeProbe.dll"
dotnet $probe vulkan 64 262144 15
dotnet $probe dx12 mixed 262144 15

$env:QUANTUM_ZENITH_VALIDATION = '1'
$env:QUANTUM_ZENITH_EDGE_CASES = '1'
$env:QUANTUM_ZENITH_DERIVATIVES = '1'
$env:QUANTUM_ZENITH_SURFACES = '1'
dotnet $probe vulkan 64 16384 1
```

Set `QUANTUM_ZENITH_SPATIAL=1` for the FP32 pair probe and use `65536` samples with `15` repeats. The full performance CSVs, validation runs, and board-memory samples are under `artifacts/alpha3/zenith` in the measurement checkout. The CPU reference pair can be verified against the [published Alpha 2 release](https://github.com/Coasterpete/QuantumDynamixLib/releases/tag/v1.0.0-alpha.2).
