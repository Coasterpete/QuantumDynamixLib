# Alpha 3 SDK qualification

This record covers the preserved Alpha 3 SDK archive and its computational and behavioral checks on Windows x64. The archive's SHA-256 sidecar, DLL hashes, and production source manifest identify the distributed build. The archive retains its candidate-era build-base record. The publication checks compare the manifest to the release source and reproduce the DLLs, XML, and dependency manifests from that source using the candidate metadata. [SDK distribution and source provenance](SDKDistribution.md) · [Matched performance profiles](Alpha3PerformanceRefinement.md)

## Compatibility and regression results

| Check | Result |
| --- | --- |
| Full Windows x64 Debug tests | 724 passed, 0 failed, 0 skipped |
| Full Windows x64 Release tests | 724 passed, 0 failed, 0 skipped |
| Full precompiled Alpha 3 test suite with the exact staged release DLL pair | 724 passed, 0 failed, 0 skipped |
| Precompiled Alpha 2 regression suite with the candidate DLL pair | 624 passed, 0 failed, 0 skipped |
| Reflected signatures from SHA-256-verified published archives | All 2,642 Alpha 1 and 4,003 Alpha 2 entries retained. The candidate inventory contains 6,256 entries |
| Precompiled consumers | One Alpha 1 example, ten legacy geometry fingerprint rows, and all three Alpha 2 examples matched |
| Geometry and FVD numerical replay | All 110 deterministic track geometry rows matched Alpha 2 across five fixture lengths. Full 600 m distance- and time-authored FVD fingerprints matched the earlier Alpha 3 pair |
| Assembly identities and production dependency manifests | Both identities and manifests match Alpha 2 |
| XML API build | 772 existing warnings and zero new warnings. The warning inventory matches published Alpha 2 |
| Handbook | 12 standalone .NET 10 DLL consumers compiled and ran against the refreshed pair. The archived 14-page printable handbook retains its prior rendering and code-block verification |

The published Alpha 2 test binary contains 624 cases. The refreshed suite retains every test from the 722-case earlier candidate and also covers LU row swaps after elimination and implicit preview reuse at a validated incoming seam. The Alpha 3 tests cover representability, analytic force and structural references, coupled contact and redundant reaction checks, track-device transitions and clock origins, interval clearance, operations, and numerical stop conditions. The qualification records include raw test counts and the candidate DLL hashes.

## Initial candidate workload measurements

Measurements used a Core i7-14700KF on Windows x64 build 26300 with .NET SDK 10.0.404 and runtime 10.0.15. The vehicle and FVD CPU comparisons use one logical processor. Allocations are bytes on the calling thread and describe one measured run. Peak process working set is separately identified. Where warm p95 is reported, the nearest-rank convention applies.

| Workload | Cold ms | Warm p50 / p95 ms | Work, error, and achieved objective |
| --- | ---: | ---: | --- |
| Prepared varied 100 m FVD windows, reference | See FVD record | p95 133.818, 183.235, 151.122 | All exceeded 50 ms. |
| Prepared varied 100 m FVD windows, analytic option | See FVD record | p95 125.927, 195.556, 169.799 | All exceeded 50 ms. Allocation fell on all three windows. |
| Inverse and fitting, 100 m quarter circle | 107.587 | 1.417 / 1.667 | 561 evaluations and 81 verification samples. Met 2 s p95. |
| Three-region closure | 96.862 | 14.287 / 17.848 | 53 model/Jacobian calls. Closure residuals met the approved positional and angular thresholds. Met 10 s p95. |
| Level A, 24-car varied-grade replay | 64.646 | 60.133 / 66.901 | 4 simulated seconds, 9,600 grade evaluations. About 59.8 times real time at p95, above the 20-fold objective. |
| Level B, 32 prepared poses of 12 bodies | 21.984 | 15.097 / 16.991 | 384 resolved placements and 2,304 path evaluations. Maximum chord residual 5.20e-14 m. Met 50 ms p95. |
| Level C, one supported wheel, 1 ms timestep | 170.033 | 100.682 / 116.741 | 20 ms simulated. Maximum force deviation 3.56e-15 N. About 0.17 times real time at p95, below the real-time objective. |
| Structural, 1,000 free degrees of freedom | 27.156 | 1.326 / 3.057 | 2,000 nodes and 1,500 members with two PCG iterations. Met 1 s p95. |

The Level A/B/C reference rows have 30 warm runs. The first computation is cold with geometry and fixture objects prepared. The Level C figure includes full geometry querying, impulse solving, travel checks and accepted-state validation. Its 2,580 accepted endpoint search evaluations over 20 steps exclude the additional start, travel, and projection queries. Separate independent-wheel batches at four and twelve wheels took 413.287 ms and 1,243.945 ms p95 over five warm runs at each size. This scaling isolates contact counts.

A separate joined-train Level C replay on logical CPU 2 completed 36 trials at 20 steps of 1 ms. At 2, 4 and 8 chassis the coasting p95 values were 321.073, 640.280 and 1,315.098 ms. Applying a rolling pull increased those values to 339.489, 1,022.388 and 8,710.712 ms. The eight-chassis pull cumulatively allocated 8,780,169,184 B during a warm replay, while measured peak process working set was 54,616,064 B. Long articulated contact runs remain substantially below real time even on this stationary straight rail. The tighter geometry search and the analytical per-wheel and total-load checks are defined with the complete reference fixture. [Articulated contact benchmark](Alpha3ArticulatedContactBenchmark.md)

Maximum measured per-run allocations were 1,766,600 B for Level A, 565,248 B for Level B, and 20,886,304 B for the one-wheel Level C reference. The same process reached 54,775,808 B peak working set. The structural process allocated at most 3,060,312 B per run and reached 52,781,056 B peak working set. Its worst normwise backward error was 8.79e-16. The separate inverse and closure processes measured roughly 0.299 MB and 9.35 MB first-warm allocations and 44.13 MB and 52.84 MB peak working set, respectively.

Dynamic clearance built an index, screened a 100 m linear motion against each relevant continuous interval, and reproduced all analytical pair classifications. At 128, 512 and 2,048 indexed objects, warm p95 was 0.163, 0.559 and 3.358 ms. Six narrow intervals were visited per run. The fixture scales static obstacle index size while holding the number of relevant pairs fixed.

The analytic longitudinal acceleration option accelerated the tested 4,096-query batches. Constant acceleration p95 fell from 35.903 to 8.798 ms and affine acceleration p95 from 52.575 to 8.306 ms. The option consistently reduced allocation on the original prepared preview. The later preview profiling attributes that path's elapsed time to frame integration, displacement quadrature, and station and motion mapping. [Detailed FVD measurements](Alpha3InverseFvd.md) · [Structural fixture](Alpha3StructuralAnalysis.md)

### Published geometry benchmark replay

The same benchmark executable ran with the exact published Alpha 2 DLL pair and the staged Alpha 3 pair. Two 12-run series per pair ran on CPU 0 in Alpha 2, Alpha 3, Alpha 3, Alpha 2 order. The recorded outputs, geometry counts, unresolved counts, and numerical errors matched across all five 500–5,000 m fixtures. On the 5,000 m fixture, both produced 47,920 vertices, 65,824 triangles, 3,177 instances and reused 268 chunks in the edit.

| 5,000 m operation | Alpha 2 p50 / p95 ms | Alpha 3 p50 / p95 ms |
| --- | ---: | ---: |
| Full track generation | 184.031 / 228.419 | 183.109 / 208.647 |
| Prepared spine edit | 16.189 / 30.221 | 16.269 / 27.936 |

The replay compares binaries on the same workstation and workload. Peak working sets were 127,713,280 B for Alpha 2 and 127,987,712 B for Alpha 3. The geometry replay is separate from the prepared FVD preview. [Published geometry fixtures](Alpha2Benchmarks.md)

## Numerical limitations and optional compute

The inverse quarter-circle fit gave maximum measured errors of 4.22e-12 m, 6.03e-13 rad, 1.56e-11 inverse metres, 1.45e-9 m/s, zero roll-rate residual, and 2.01e-9 m/s² specific force. The reproduced reference covers the stated verification probes. A fitted result used in a hard continuous clearance constraint needs an independent interval bound.

The stress and displacement examples cover linear-elastic trusses and Euler–Bernoulli frames under their stated assumptions. The solver reports reduced systems whose rank or conditioning cannot be verified. Level C uses explicit smooth stationary patches and a single Coulomb coefficient. Large absolute poses or rates are handled through representability checks and diagnostic failures. Closed-loop and moving-rail contact dynamics, additional joint families, and wider physical validation remain separate from this candidate's verified scope.

The optional C# Zenith.NET 1.1.0 tool ran on DirectX 12 and Vulkan with an RTX 4070. It exercised rational NURBS positions, curve derivatives, surface first partials, and conservative broad-phase batches. Position-only FP32, FP64, and mixed precision passed the ordinary fixture. FP32 curve derivatives exceeded the predefined limit. At 10¹⁶ m the probe identified substantial loss of engineering positional agreement and flagged the case for CPU reference. The maximum sampled process working set for the final position replay was 462.4 MiB. At the largest position batch, the fastest measured CPU median beat the verified GPU round trips. Resident or broad-phase compute has a different crossover. Device-loss recovery and asynchronous GPU revision supersession remain unqualified. The production DLLs retain their CPU dependency manifests. [Measured compute feasibility](Alpha3ZenithComputeFeasibility.md)
