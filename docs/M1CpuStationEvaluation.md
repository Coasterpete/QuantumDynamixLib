# M1 CPU station evaluation and performance

## Scope

The SDK retains FP64, the adaptive 7/15 Gauss–Kronrod reference, existing parameter and station anchors, safeguarded inversion, and independent forward FVD verification. This report covers the initial CPU optimizations and internal batch evaluation. Subsequent M1 work covers the approved checkpoint contract, preview implementation, timing, and isolated GPU measurements. [Incremental reconstruction](M1IncrementalReconstruction.md) · [GPU compute benchmark](M1GpuComputeBenchmark.md)

## Implementation

- `QuantumDynamix.Mathematics/GaussKronrod.cs` skips the adaptive interval-list allocation when the first panel meets the existing tolerance. Adaptive subdivision, limits, error arithmetic and the fallback remain the same.
- `QuantumDynamix.Track/LongitudinalTrajectory.Distance.cs`, `LongitudinalTrajectory.cs`, `LongitudinalAccelerationBinding.cs`, and `TrajectoryWork.cs` reduce trajectory work and callback allocation. For distance-authored motion, the squared speed changes with station according to `d(v²)/ds = 2a(s)` in SI units. When a built-in constant segment has exactly zero acceleration and uses inward boundary evaluation, the inner integral returns exact zero. The logical work charge preserves the existing failure behavior. Elapsed-time integration still uses the reference rule for `dt/ds = 1/v`. Other distance profiles, including callbacks that claim a zero enclosure, still use quadrature and enclosure checks. Time-authored motion retains its two quadratures and resolves the panel directly at quadrature nodes.
- `QuantumDynamix.Splines/SplineDefinition.cs`, `Curves/SplineCurves.cs`, and `QuantumDynamix.Math/Vector3d.cs` allow spatial evaluation into contiguous stack scratch or a heap buffer for higher degrees. Values retain the original recurrence, local support, derivative summation order, and sided evaluation. Internal callers can request position, first derivative, or the full jet. Public scalar evaluation retains its available derivative orders at exact knots. Arc length and frame transport use position and first derivative where unused higher rows stay within a conservative finite range. Extreme definitions use the full jet so numerical failures remain observable.
- `QuantumDynamix.Geometry/ArcLengthMap.cs` retains the exact cached knot-prefix results and reuses its speed delegate. Internal station batches use caller-owned output, reuse nearby knot brackets, and use a binary search for sparse and unordered input. Resolved parameters can feed several geometry evaluations. The batch path shares the scalar inverse and its residual/error checks. `RotationMinimizingFrames.cs` returns the transported frame directly on independent queries and still keeps nodes during map construction.
- `QuantumDynamix.Tests/StationEvaluationTests.cs` covers rational repeated knots, adjacent doubles, periodic seams, scalar/batch agreement, extreme-definition fallback, low positive speed, custom enclosures, and preserved work exhaustion. Existing tests exercise analytic straight, circular, and helical results, time/station correspondence, both acceleration domains, and spline fitting.

## Measurement procedures

All timings use .NET 10 Release x64, SDK 10.0.404 and runtime 10.0.15 on Windows with an i7-14700KF. The baseline SDK was built from `169a717` with the owner's pending vehicle-mechanics files present in both builds. Each fixture runs in its own process with tiered compilation disabled and workstation GC. These are grouped before/after series of five measured iterations after one discarded warm-up. Allocations are cumulative managed bytes on the calling thread. GC columns report median per-operation process collection deltas, which also depend on the heap state at stage entry. The capacity to sample a small interval during editing cannot be inferred from these full-traversal timings.

The 600 m fixture was reconstructed from the formulas and settings in [M3.3 Phase 2 benchmark](M3.3Phase2Benchmark.md). It uses six 100 m regions and constant longitudinal speed of 20 m/s. The current baseline matches the published quadrature counts and fit dimensions. The historical implementation did not supply a benchmark executable, and small last-bit differences in documented residuals and work charges are observable between the historical report and this recreation. The 262.5 m fixture reproduces the existing time-authored regression inputs, with speed initially 16 m/s, 0.2 m/s² acceleration and a 15 s traversal. The additional distance microbenchmark sets constant +0.2 m/s² acceleration over 600 m. The raw outputs initially label it `varying`.

`trajectory-queries`, `arc-queries`, and `arc-inversions` each use 4,096 interior samples. Trajectory construction runs before reconstruction. Arc construction and queries use the final fitted curve. Independent forward verification is a subtotal within the quintic fit. Counts come from a separate Release run. Each count is a physical invocation in the measured kernels. The squared-speed and elapsed-time columns describe nested distance-trajectory quadrature and are already included in total quadrature. Time-authored velocity and displacement quadrature are included in the total. Basis calls count all derivative orders as one call each, so the first-derivative path can reduce work without changing basis call counts.

### 600 m distance-authored fixture

| Operation | Before → after (ms) | Time saved (ms and %) | Managed bytes before → after (% reduction) | Gen 0/1/2 collections |
| --- | ---: | ---: | ---: | ---: |
| trajectory-build | 0.034 → 0.017 | 0.017 (50.0%) | 11,216 → 3,584 (68.0%) | 0/0/0 → 0/0/0 |
| trajectory-queries | 67.894 → 3.131 | 64.763 (95.4%) | 33,948,144 → 2,260,992 (93.3%) | 2/0/0 → 0/0/0 |
| reconstruction | 5392.098 → 1036.753 | 4355.346 (80.8%) | 2,325,987,880 → 242,802,328 (89.6%) | 135/4/3 → 13/3/2 |
| quintic-fit | 2093.072 → 1435.736 | 657.336 (31.4%) | 445,696,232 → 69,280,424 (84.5%) | 26/2/1 → 3/0/0 |
| forward-verification | 1064.886 → 504.939 | 559.947 (52.6%) | 375,395,176 → 21,586,072 (94.2%) | 22/1/0 → 1/0/0 |
| arc-map | 2.114 → 1.066 | 1.047 (49.6%) | 823,976 → 16,200 (98.0%) | 0/0/0 → 0/0/0 |
| arc-queries | 44.928 → 21.977 | 22.951 (51.1%) | 17,039,608 → 163,840 (99.0%) | 1/0/0 → 0/0/0 |
| arc-inversions | 91.429 → 41.711 | 49.718 (54.4%) | 32,459,760 → 723,264 (97.8%) | 2/0/0 → 0/0/0 |

| Operation | All quadrature evaluations | Spline basis calls | Squared-speed evaluations | Elapsed-time evaluations |
| --- | ---: | ---: | ---: | ---: |
| trajectory-build | 255 → 15 | 0 → 0 | 240 → 0 | 15 → 15 |
| trajectory-queries | 1,044,480 → 61,440 | 0 → 0 | 983,040 → 0 | 61,440 → 61,440 |
| reconstruction | 70,327,140 → 7,112,100 | 0 → 0 | 63,215,040 → 0 | 3,950,940 → 3,950,940 |
| quintic-fit | 5,143,890 → 1,679,730 | 936,506 → 936,506 | 3,464,160 → 0 | 216,510 → 216,510 |
| forward-verification | 4,693,770 → 1,594,890 | 894,768 → 894,768 | 3,098,880 → 0 | 193,680 → 193,680 |
| arc-map | 2,880 → 2,880 | 2,880 → 2,880 | 0 → 0 | 0 → 0 |
| arc-queries | 61,440 → 61,440 | 61,440 → 61,440 | 0 → 0 | 0 → 0 |
| arc-inversions | 111,480 → 111,480 | 114,816 → 114,816 | 0 → 0 | 0 → 0 |

The reconstruction removes 63,215,040 quadrature evaluations (89.9%). The fitted curve still takes six refinement passes with 207 control points and 12,924 independent probes.

### 262.5 m time-authored fixture

| Operation | Before → after (ms) | Time saved (ms and %) | Managed bytes before → after (% reduction) | Gen 0/1/2 collections |
| --- | ---: | ---: | ---: | ---: |
| trajectory-build | 0.007 → 0.005 | 0.002 (27.9%) | 4,392 → 1,080 (75.4%) | 0/0/0 → 0/0/0 |
| trajectory-queries | 10.896 → 7.774 | 3.122 (28.7%) | 16,449,784 → 2,457,600 (85.1%) | 1/0/0 → 0/0/0 |
| reconstruction | 1641.970 → 1225.729 | 416.241 (25.4%) | 1,731,176,768 → 285,863,480 (83.5%) | 100/0/0 → 16/1/1 |
| quintic-fit | 709.510 → 584.540 | 124.969 (17.6%) | 237,669,560 → 42,897,304 (82.0%) | 15/3/2 → 4/2/2 |
| forward-verification | 393.410 → 251.156 | 142.254 (36.2%) | 194,513,472 → 18,604,784 (90.4%) | 11/1/0 → 1/0/0 |
| arc-map | 1.412 → 0.746 | 0.666 (47.2%) | 549,544 → 11,080 (98.0%) | 0/0/0 → 0/0/0 |
| arc-queries | 44.574 → 22.259 | 22.315 (50.1%) | 17,039,608 → 163,840 (99.0%) | 1/0/0 → 0/0/0 |
| arc-inversions | 76.174 → 38.690 | 37.484 (49.2%) | 30,273,840 → 703,464 (97.7%) | 2/0/0 → 0/0/0 |

| Operation | All quadrature evaluations | Spline basis calls | Squared-speed evaluations | Elapsed-time evaluations |
| --- | ---: | ---: | ---: | ---: |
| trajectory-build | 30 → 30 | 0 → 0 | 0 → 0 | 0 → 0 |
| trajectory-queries | 122,880 → 122,880 | 0 → 0 | 0 → 0 | 0 → 0 |
| reconstruction | 13,888,470 → 13,888,470 | 0 → 0 | 0 → 0 | 0 → 0 |
| quintic-fit | 1,358,145 → 1,358,145 | 398,580 → 398,580 | 0 → 0 | 0 → 0 |
| forward-verification | 1,211,310 → 1,211,310 | 372,554 → 372,554 | 0 → 0 | 0 → 0 |
| arc-map | 1,920 → 1,920 | 1,920 → 1,920 | 0 → 0 | 0 → 0 |
| arc-queries | 61,440 → 61,440 | 61,440 → 61,440 | 0 → 0 | 0 → 0 |
| arc-inversions | 104,055 → 104,055 | 106,896 → 106,896 | 0 → 0 | 0 → 0 |

The full fit uses six refinement passes with 139 control points and 5,828 independent probes. Reconstruction times varied between about 0.85 and 1.67 s in the baseline and 0.72 and 1.24 s after the change. A replay of the frozen binaries in baseline, candidate, candidate, baseline order used three measurements per process and one discarded warm-up. Its medians were 1.562 → 0.839 s for reconstruction (46.2% lower), 693.4 → 539.5 ms for fitting (22.2% lower), and 390.0 → 253.3 ms for forward verification (35.1% lower). The difference between the grouped and replay timings limits the precision of wall-clock claims. Allocation and numerical evaluation counts were consistent.

### 600 m distance trajectory with nonzero acceleration

| Operation | Before → after (ms) | Time saved (ms and %) | Managed bytes before → after (% reduction) | Gen 0/1/2 collections |
| --- | ---: | ---: | ---: | ---: |
| trajectory-build | 0.028 → 0.027 | 0.001 (2.9%) | 12,224 → 8,560 (30.0%) | 0/0/0 → 0/0/0 |
| trajectory-queries | 37.733 → 36.895 | 0.839 (2.2%) | 33,948,144 → 18,514,168 (45.5%) | 2/0/0 → 1/0/0 |

Both versions use 255 quadrature evaluations per build and 1,044,480 for the sample workload, of which 983,040 are squared-speed evaluations and 61,440 are elapsed-time evaluations. The nested calculation remains a bottleneck on the reference path.

### Peak process memory

The measured timing processes peaked at 87.7 → 170.9 MiB for the 600 m fixture, 84.5 → 74.6 MiB for the time fixture, and 47.8 → 47.9 MiB for the accelerating-distance microbenchmark. These are OS peak working-set readings for the entire warm-up-and-measurement process. The long fixture's peak was higher in the measured candidate process despite lower cumulative allocation. Separate count processes reported 85.8 → 91.0 MiB for the long fixture, so a general peak-memory reduction is unverified.

### Batch evaluation

The separate batch probe uses 4,096 samples on a 256-control weighted quintic. The scalar and batch paths return identical inversions and jets, with ordered and shuffled inputs. Caller-owned position, tangent and full-jet buffers record zero managed allocation on this fixture. Representative ordered batch medians were approximately 0.71 ms for positions, 0.95 ms for first-order jets and 1.71 ms for full jets. Ordered inversion took about 56 ms with either API and allocated about 1.06 MB for the workload. Quadrature and inversion dominate the ordered lookup savings at this resolution. The scratch buffer is reused within a batch. Larger spline degrees can still require heap scratch in the basis kernel. SIMD, hardware intrinsics, and alternate layouts for a production backend remain open pending a measurable use case.

## Numerical verification

`M1Benchmark` wrote matching SHA-256 fingerprints before and after for both full fixtures, including both sides at 401 reconstructed stations, boundary stations, pose axes, motion samples, fitted stations, spline knots and controls, and arc-length nodes. The checksums from the three 4,096-query workloads also matched. This compares sampled outputs and the listed serialized values bit for bit.

| Maximum fit residual | 600 m, before and after | 262.5 m, before and after |
| --- | ---: | ---: |
| Position (m) | 6.06788e-8 | 3.77041e-8 |
| Tangent angle (rad) | 8.75911e-8 | 8.71895e-8 |
| Curvature (1/m) | 1.87386e-7 | 2.83213e-7 |
| Station drift (m) | 4.61621e-8 | 1.85796e-8 |
| Largest component acceleration error (m/s²) | 7.24483e-5 | 7.18178e-5 |

The external benchmark consumer was compiled against baseline DLLs, then run without recompilation against the uninstrumented candidate Release SDK and companion mathematics DLLs. Both fixture runs completed with the same fingerprints. The public API signatures and package references are unchanged.

The normal Debug and Release solution runs each passed 587 tests with zero failures, skips, build warnings, or build errors. An initial Debug run exposed a new test assumption about the inverse immediately next to a repeated knot. The reference path can exhaust the representable bracket there. The final regression explicitly compares the scalar and batch result or diagnostic at those adjacent stations.

The separate Release build with XML API documentation generated both DLLs and both XML files under `artifacts/m1/sdk-release/bin/QuantumDynamixLib/release`. It completed with zero errors and 772 XML-comment warnings (CS1573 and CS1591).

## Reproduce and continue

Run from the SDK checkout in PowerShell.

```powershell
& ./tools/M1Benchmark/Measure.ps1 -Label current -Mode Timing -Runs 5
& ./tools/M1Benchmark/Measure.ps1 -Label current -Mode Counts -Runs 1
& ./tools/M1Benchmark/Measure.ps1 -Label batch -Mode Timing -Fixtures batch -Runs 7
dotnet test QuantumDynamixLib.sln -c Debug
dotnet test QuantumDynamixLib.sln -c Release
```

The benchmark uses a separate compiled DLL consumer and instruments generated source overlays under `artifacts/m1`. Normal SDK builds use the production sources. The frozen before/after builds and logs remain in that directory. `-Label baseline -Mode Timing -Step Run -Fixtures distance,time` replays the baseline binaries without rebuilding.

The follow-up reports document the incremental preview limitations and the measured CPU/GPU crossover for a resident spline batch. [Incremental reconstruction](M1IncrementalReconstruction.md) · [GPU compute benchmark](M1GpuComputeBenchmark.md)
