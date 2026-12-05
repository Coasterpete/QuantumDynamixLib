# M1 incremental reconstruction

## Scope and implementation

The SDK now has an internal revisioned preview session. `HeartlinePreviewRequest` carries the immutable snapshot, requested station interval, and work allowance. Opaque functions require an explicit immutable-capture assertion. The session resolves motion and validates the new authored joins before reusing an upstream checkpoint. A checkpoint includes the accepted pose and relative offset, original origin, next step, both available motion and banking limits, accumulated errors and accepted-piece index. It retains the original FP64 reconstruction budgets.

Transverse and banking edits rewind to the last validated boundary strictly before the first changed dependency. Changes to motion, clocks, settings, initial pose, selected channels, or global length can restart from the origin. The immutable piece buffer is shared for a fully retained prefix, or copied once into a combined publication when a suffix changes. An incomplete accepted prefix reports the actual visible intersection and the available endpoint sides. Cancellation is cooperative at work charges, including the nested longitudinal quadrature nodes, and cannot interrupt a user callback until control returns. A session lock makes revision registration and publication atomic. The engine stops obsolete work, and cancelled, failed or stale results leave the last published result available.

The production `HeartlineReconstructor.Reconstruct` and independent `FitToTrack` verification retain their original full-traversal paths. The internal preview integrates through the first accepted step that covers the requested end, so selecting a viewport does not change the trial-step sequence. An exhausted request may expose only completed pieces. Only resolved boundaries with captured valid limits can be retained as checkpoints.

The incremental files are `HeartlinePreviewSession.cs`, `HeartlineReconstructionInputs.cs`, `HeartlineReconstructionIntegrator.cs`, `HeartlineReconstructionDiagnostics.cs`, `HeartlineMotionMap.cs`, `HeartlineRotationPiece.cs`, and `ReconstructedHeartline.cs` in `QuantumDynamix.FVD`. The shared budget is in `QuantumDynamix.Math/Numerics/PreviewWorkBudget.cs`; it passes into the two trajectory work files. `ArcLengthMap.cs`, `GaussKronrod.cs`, and `AdaptiveGaussKronrod.cs` implement the opt-in adaptive seed experiment. Tests exercise both authored domains, invalidation, failure, work limits, concurrent publication, and fallback.

## Preview latency and allocation

Measurements use Release .NET 10 on the i7-14700KF. The low-curvature 600 m fixture starts straight and adds a small smooth edit to one 100 m region. The varied 600 m fixture uses sinusoidal lateral and vertical acceleration and banking. Both run at 20 m/s. Edited series begin with a full prepared session. Early, middle and late edits reused through 0, 200 and 400 m respectively. Mixed edits rotate among the regions and can invalidate the prefix prepared by the preceding edit.

Latency is from SDK submission to publication of sampleable geometry. External viewport sampling and drawing are separate from this measurement. In-flight stop timing is from cancellation or registration of a newer request to observation of the old stop. The cold series starts a new session each time and includes the first call per fixture. The first low-curvature call in the process includes first-use initialization. Times are median and nearest-rank p95. Allocation is the median cumulative managed bytes on the executing thread, shown in decimal MB. Peak process working set across both fixtures and the seed probe was **204.1 MiB**. It is a process peak, distinct from cumulative allocation per job.

| Workload | Runs per fixture | Low curvature, p50 ms / p95 ms / MB | Varied, p50 ms / p95 ms / MB |
| --- | ---: | ---: | ---: |
| Cold session, first 100 m | 8 | 1.611 / 59.3 / 1.13 | 128.4 / 138.5 / 41.68 |
| Full 600 m reconstruction | 5 | 14.1 / 14.6 / 7.00 | 1084.3 / 1224.2 / 247.16 |
| Warm unchanged 100 m | 20 | 0.007 / 0.031 / 0.0092 | 0.020 / 0.049 / 0.0101 |
| Early edit, 0–100 m | 20 | 4.145 / 5.110 / 2.44 | 130.2 / 150.9 / 41.68 |
| Middle edit, 300–400 m | 20 | 5.664 / 7.161 / 3.82 | 258.1 / 328.1 / 84.60 |
| Late edit, 500–600 m | 20 | 5.806 / 6.106 / 3.93 | 238.0 / 273.7 / 84.04 |
| Repeated early/middle/late edits | 20 | 8.469 / 9.511 / 5.62 | 482.3 / 515.7 / 160.81 |
| Pre-cancelled | 20 | 0.001 / 0.004 / 0.0007 | 0.003 / 0.020 / 0.0007 |
| Cancel in flight | 8 | 0.005 / 0.217 / 0.0101 | 0.048 / 0.103 / 0.0110 |
| Supersede in flight | 8 | 0.010 / 0.041 / 0.0101 | 0.077 / 0.100 / 0.0110 |
| Work budget exhausted | 1 | 1.436 / 1.436 / 0.9504 | 2.851 / 2.851 / 0.9428 |

The prepared low-curvature edits met **50 ms p95**. The varied edits missed it. In the varied fixture, reusing the first 15 tangent samples across the three position-quadrature components reduced the measured early, middle and late medians from 184.5, 363.6 and 337.2 ms to 130.2, 258.1 and 238.0 ms. Each component still uses its original Gauss–Kronrod arithmetic, refinement and tolerance checks. Later adaptive nodes are evaluated normally, and logical work charges stay the same. This is exact sample reuse, with about 1% greater cumulative allocation in the varied edited series. The timing runs were grouped rather than interleaved, so the percentages are indicative of this workstation run.

A 32,000-work request published `[0, 82]` m on the low-curvature fixture and `[0, 2.03125]` m on the varied one. The varied fixture required substantially more accepted trials and discarded more work when a mixed edit changed an earlier region. The measured worst case for repeated varied edits was above 500 ms p95. The first-call and cold replay figures are specific to this process and should be kept separate from prepared-edit latency.

## Numerical and reference verification

Position, station correspondence, banked and unbanked frame angle, unwrapped bank, elapsed time, speed and all three acceleration components matched the fresh full FP64 reconstruction at every successful comparison point. The benchmark checked **4,032** samples over early, middle and late 100 m windows on the two fixtures. It used a grid no more than 0.3 m apart and tested both available sides and adjacent doubles at authored joins. Four near-zero sided queries yielded the same existing numerical-budget diagnostic in preview and full paths. Regression coverage also includes analytic straight, circular and helical geometry.

A Release full-path replay reproduced both earlier fixture fingerprints, including source geometry, motion, spline fit and arc nodes. The 600 m grouped replay reconstructed in 1.040 s median, compared with 1.037 s before this work. Forward verification medians were 503.5 and 504.9 ms respectively. The 262.5 m replay measured 0.861 s for reconstruction and 252.2 ms for forward verification, compared with the earlier grouped 1.226 s and 251.2 ms. Earlier interleaved time-fixture results already varied substantially. The production reconstruction's cumulative allocation increased from 242.8 to 247.2 MB on the 600 m fixture and from 285.9 to 290.2 MB on the time fixture. The shared budget field and quadrature callbacks add overhead even when a full reconstruction has no preview budget. The original station-reduction gains and numerical fingerprints were retained.

Debug and Release each passed **596 tests**, with zero failures, skips, or normal build warnings. The console consumer compiled against the original pre-M1 assemblies ran against both updated Release DLLs without recompiling and reproduced both historical benchmark fingerprints. Existing public entry points and the mandatory SDK dependency graph are preserved.

The separate SDK Release build with XML generation produced **772 warnings** and zero errors. Comparing source paths and warning messages against the preceding M1 XML build found the same set. CS1591 accounts for 763 undocumented public types and members. CS1573 accounts for nine missing parameter tags in otherwise documented methods, such as the `ConstrainedMultibodyIntegrator.Step` time and state parameters. The release build and documentation outputs are under `artifacts/m1/sdk-incremental-xml`.

### Adaptive station seeds

The opt-in arc-map experiment stores monotone initial estimates from the accepted adaptive leaves of each original spline span. A seed only starts the safeguarded inverse. The original Gauss–Kronrod residual and error test still decide acceptance. An unsupported or failed seed attempt restores the original bracket and iteration allowance. Public arc queries, trajectory inversions and final FVD verification use the established path. This experiment qualified arc-length seeds on a weighted quintic. It has not qualified motion-map seeds or been enabled on the preview path.

Across 4,096 inversions on the adaptive fixture, accepted root iterations fell from 19,182 to 15,075 (21.4%). Median time fell from 1,384.7 to 1,087.7 ms (21.4%). All seeded queries passed the existing 1e-9 m combined residual/error limit. The maximum combined residual and estimate was 9.9702e-10 m with seeds and 9.9993e-10 m without them. Public knots, station anchors, error diagnostics and exact-station evaluation were identical.

### Nonzero longitudinal acceleration

For distance-authored motion the reference computes squared speed as `v0² + 2∫a(s) ds`. Elapsed time integrates its reciprocal square root. On the two measured 600 m profiles, each interior query used one 15-evaluation squared-speed integral at the target, plus another at each of the 15 elapsed-time nodes. At 4,096 sites that is **983,040 squared-speed and 61,440 elapsed-time evaluations**, together taking 36.2 ms for constant +0.2 m/s² and 57.4 ms for acceleration rising linearly from +0.05 to +0.35 m/s². Inner squared-speed evaluations are **94.1%** of all quadrature evaluations in both workloads. Each series allocated about 18.55 MB.

For the linearly varying fixture, the independent checks use the analytic quadratic for squared speed and its logarithmic reciprocal-square-root integral for elapsed time. The maxima were 3.56e-15 m/s and 1.78e-14 s. The outer numerical method remains in place for general profiles. A later optimization can investigate recognizing provably polynomial segments or preparing bounded reusable primitives. Arbitrary acceleration callbacks and their enclosure checks remain on the existing reference path.

## Reproduce

```powershell
& ./tools/M1Benchmark/Measure.ps1 -Label previews -Mode Timing -Fixtures preview -Runs 20
& ./tools/M1Benchmark/Measure.ps1 -Label reference -Mode Timing -Fixtures distance,time,accelerating,varying -Runs 3
& ./tools/M1Benchmark/Measure.ps1 -Label motion -Mode Counts -Fixtures accelerating,varying -Runs 1
```

Raw files for this run are under `artifacts/m1`. The no-reuse and reuse timing series are `incremental-preview.csv` and `incremental-preview-cached.csv`. The GPU experiment is recorded separately. [GPU compute benchmark](M1GpuComputeBenchmark.md)
