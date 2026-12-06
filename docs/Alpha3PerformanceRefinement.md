# Alpha 3 performance and qualification refinement

The earlier packaged Alpha 3 pair is the reference for performance comparisons. The published Alpha 2 pair remains the compatibility baseline. The benchmarks use Windows x64, .NET SDK 10.0.404 and runtime 10.0.15, and an Intel Core i7-14700KF. The matched replay tool runs the same consumers with each exact DLL pair, alternating before, after, after, before. The contact consumer uses logical CPU 2. The preview consumer uses logical CPU 0. Timing, cumulative managed allocation, and peak process working set are reported separately.

## Contact simulation profile

The instrumented run profiles two eight-chassis rolling-pull replays, of 20 one-millisecond steps each. The following results are inclusive wall time. Nested rows overlap and should not be summed. The phase counters use calling-thread allocation measurements and process-wide GC pause counters. Use the separate uninstrumented series for latency comparisons.

| Phase over 40 steps | Earlier candidate ms | Refined candidate ms |
| --- | ---: | ---: |
| Complete contact step | 17,612.635 | 1,172.219 |
| Coupled friction solve | 15,013.198 | 510.623 |
| Normal active set with bilateral constraints | 14,964.170 | 468.897 |
| Effective mass assembly | 3,755.369 | 35.249 |
| Scaled Cholesky factorization | 7,395.173 | 34.423 |
| Factored solve and scaled linear residual | 907.644 | 119.741 |
| Individual body momentum verification | 835.180 | 96.505 |
| Standalone bilateral assembly and rank checks | 45.800 | 39.562 |
| Contact geometry | 2,525.289 | 584.100 |
| Rail and spline work within contact geometry | 2,296.400 | 422.474 |
| Sampled travel checks | 1,251.131 | 451.114 |
| Position projection | 327.165 | 12.320 |
| Advance and snapshot construction | 0.605 | 0.576 |
| Process GC pauses | 92.796 | 3.170 |

Instrumented Cholesky constructions fell from 145,841 to 561 across the two replays. Geometry ran 320 searches before and 200 afterward. The refined searches evaluated 312,240 section profiles and sampled the rail station frame and spline 60,818 times. Managed allocation in the 40 complete contact steps fell from 17,560,324,560 B to 153,416,264 B. Array construction in the old normal solver and factorization accounts for most of the original cumulative allocation. The scoped advance allocation fell from 823,040 B to 277,760 B. The measured GC pauses were a small share of the original wall clock. The independent test consumer continues to check accepted motion and force on each step.

The normal matrix is fixed during each physical impulse step. With constraint Jacobian \(J\) and inverse mass and inertia operator \(M^{-1}\), the effective mass matrix is \(W = J M^{-1} J^T\). Trial tangential impulse changes the free velocity and the right-hand side \(b\) in \(W_A \lambda_A = b_A\), where \(A\) is the active subset and \(\lambda_A\) contains its impulses. The C# workspace prepares the response and effective mass once for the coupled solve. It retains a bounded set of scaled Cholesky factors keyed by active subset. It tries the previous subset against the new right-hand side, checks unilateral feasibility, and uses the original search if that trial fails. Reused buffers hold the factored solution. The solver checks scaled linear residual, feasibility, complementarity, reaction rank, and momentum. Body momentum checks traverse the existing nonzero row blocks in order and retain the per-body impulse balance.

Stationary rail sampling now caches exact stations and sided limits per patch within one step, using the pure scalar profile contract. Each distinct travel pose still has its own contact search and signed-gap checks. When velocity projection keeps the pose identical, the accepted witness uses that same searched geometry and a freshly evaluated material-point velocity. Projected poses still trigger their own geometry and joint checks.

### Matched contact replays

Each mode and size has ten warm replays per DLL pair. Every replay advanced 20 ms and met the original analytical thresholds. The table lists nearest-rank p95 and maximum cumulative calling-thread managed allocation per warm replay.

| Chassis | Mode | Earlier p95 ms | Refined p95 ms | Earlier allocation B | Refined allocation B |
| ---: | --- | ---: | ---: | ---: | ---: |
| 2 | Coast | 317.834 | 74.297 | 63,038,912 | 9,557,072 |
| 2 | Rolling pull | 332.091 | 76.746 | 106,493,312 | 10,000,656 |
| 4 | Coast | 656.152 | 146.219 | 130,890,720 | 23,452,112 |
| 4 | Rolling pull | 1,144.120 | 177.357 | 697,694,976 | 24,958,112 |
| 8 | Coast | 1,311.269 | 317.108 | 288,846,208 | 71,851,568 |
| 8 | Rolling pull | 8,608.447 | 548.167 | 8,780,169,184 | 76,709,104 |

The eight-chassis pull improved 15.7-fold at p95 and allocated 99.1% fewer bytes. The benchmark process reached 54,943,744 B peak working set before and 55,816,192 B after. All 144 first and warm replays completed across the two pairs. Both produced the same measured force, gap, speed, and spin errors and the same accepted endpoint geometry counts. The largest errors were 3.31e-6 N total support, 5.40e-7 N per-wheel normal reaction, 2.64e-6 N tangential reaction, 4.51e-14 m contact gap, 1.78e-15 m joint gap, 4.87e-11 m/s longitudinal speed, and 1.42e-8 rad/s spin.

The eight-chassis pull still takes 27.4 times its simulated duration at p95. The connected fixture forms a single contact island. Geometry and the coupled solve dominate the refined profile, while factorization accounts for about 3% of step time. This refinement applies exact geometry reuse within a step and an active-set warm start within the coupled solve. Persistence across moving poses, sparse factorization, SIMD, and bounded parallelism remain unqualified. Wider multi-wheel assemblies remain outside the measured scope. [Analytical fixture and original thresholds](Alpha3ArticulatedContactBenchmark.md)

## Prepared FVD preview profile

The varied fixture requests three 100 m windows. The profile includes 19 reconstruction calls across setup, preview, and independent full rebuilds. The six timed edits have a separate scope. Nested rows overlap.

| Profile scope | Earlier candidate ms | Refined candidate ms |
| --- | ---: | ---: |
| Frame and displacement integration | 9,125.745 | 4,913.378 |
| Displacement quadrature | 4,073.735 | 2,529.910 |
| Frame rate and profile evaluation | 4,066.741 | 1,780.920 |
| Station and motion mapping | 2,628.707 | 1,000.951 |
| Six timed prepared edits | 1,316.098 | 340.132 |

Spline fitting and fitted-track forward verification both had zero calls in this reconstruction experiment. A separate three-run distance-authored fit spent 2,663.825 ms inside fitting, including 1,031.325 ms across 18 independent verification passes. Displacement work inside verification also contributes to that fit profile's displacement counter.

The preview's constant-speed clock uses the same Gaussian–Kronrod estimate and logical charge for its identical first-panel values. Displacement shares sampled tangents in one first-panel calculation, while each scalar component uses the same error test. If any test fails or the work budget is too close to a limit, the existing adaptive path handles the request. For implicit edits at certain distance-authored region seams, the session now retains the validated incoming checkpoint and recomputes its outgoing target. It verifies the prior boundaries, settings, motion, and sided incoming target before reusing that state. Explicit checkpoint selection and the conservative policy for banking or time-authored changes still have their existing regression coverage.

### Matched prepared preview replays

Each window has 32 warm edits per DLL pair. The independent full reconstruction checks run outside the edit timing. The table lists nearest-rank p95, maximum cumulative calling-thread managed allocation per edit, and the reused prefix measured from the track origin.

| Window | Earlier p95 ms | Refined p95 ms | Earlier allocation B | Refined allocation B | Earlier to refined prefix m |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0–100 m | 99.643 | 63.254 | 43,910,216 | 23,090,752 | 0 to 0 |
| 300–400 m | 177.070 | 76.156 | 88,929,512 | 28,432,368 | 200 to 300 |
| 500–600 m | 170.404 | 64.964 | 88,121,360 | 29,023,688 | 400 to 500 |

All 192 warm edits completed across the two pairs. Position, station, orientation, bank, time, speed, and acceleration matched full reconstruction exactly at the 670 early and 673 middle and late successful probes per verification run. Two early sided probes returned the same `NumericalBudgetExceeded` diagnostic in both preview and reference, as in the earlier candidate. The highest process peak working set was 173,727,744 B before and 177,364,992 B after. It includes the independent rebuilds. All three windows remain above the 50 ms p95 objective. [FVD numerical and verification contracts](Alpha3InverseFvd.md)

## Reproduce and verify

From the checkout, run `python tools/Alpha3Qualification/compare_performance.py <earlier-unpacked-sdk> <refined-unpacked-sdk>` with both matching DLL pairs. The companion `profile_engineering.py` builds instrumented copies under `artifacts/alpha3-performance`. Its `--help` lists the profiling modes. The candidate archive includes the corresponding raw benchmark CSVs and scoped counters under `qualification`. [Compatibility and regression qualification](Alpha3Qualification.md)

## Production compute

The separately approved scope would begin with resident geometry work. The pinned tools-only feasibility results support this priority and still favor the CPU for verified host round trips at the largest tested curve position batch. [Optional GPU production integration recommendation](Alpha3GpuIntegrationRecommendation.md)
