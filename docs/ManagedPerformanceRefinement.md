# Managed C# performance refinement

This local refinement starts from M4 checkpoint `f4e7b14`. It uses the two-assembly .NET 10 SDK, CPU binary64 geometry and the existing exact Coulomb publication gates. The measured changes concentrate on allocation in station inversion and FVD, plus integer arithmetic in the contact certificate. [M4 implementation](M4PhysicsVehicleMechanics.md) · [Development roadmap](DevelopmentRoadmap.md)

## Measurement setup

Raw CSVs, logs, SDK fingerprints and TRX files are under `artifacts/managed-performance/`. Use the retained DLL pair `artifacts/m4/staged-compatibility/` as the M4 reference and the matched DLL/XML pair `artifacts/managed-performance/staged-sdk/` as the candidate. Both target .NET 10. The host was Windows 11 Pro build 26300 x64, .NET SDK 10.0.404 and runtime 10.0.15, on an Intel Core i7-14700KF with 20 physical cores and 28 logical processors under the Balanced power plan. The timed managed runners used logical CPU 0 (mask `0x1`). The existing articulated-contact runner sets mask `0x4`. The paired certificate replay uses mask `0x10`. The Release runners use workstation GC. The vehicle and M1 runners disable tiered compilation. The FVD runner is also replayed with its normal runtime configuration.

Run the DLL-only tools below twice, with the same commands, using a fresh runner artifact directory and the appropriate absolute DLL directory for each build. `vehicle 30` retains the original directed-route fixture. `kinematics 30` repeats it with a reused, single-entry caller bracket, then separately measures the hinge and wheel queries. Set the shell's processor affinity before launching the runners. The original certificate fixture uses the existing 1 ms test and 5,000,000 shared work units. [Vehicle inputs](../tools/M2GeometryBenchmark/VehicleBenchmark.cs) · [Hinge and wheel inputs](../tools/M2GeometryBenchmark/KinematicBenchmarks.cs) · [FVD inputs](../tools/BetaQualification/Program.cs) · [Certificate fixture](../QuantumDynamix.Tests/BetaContactEntranceTests.cs)

```powershell
$pair = (Resolve-Path 'artifacts/managed-performance/staged-sdk').Path
$out = Join-Path $PWD 'artifacts/managed-performance/replay-candidate'
(Get-Process -Id $PID).ProcessorAffinity = [IntPtr]1
dotnet build tools/M2GeometryBenchmark -c Release --artifacts-path $out "-p:SdkBinaries=$pair" -p:Alpha3Api=true -p:M4Api=true
dotnet build tools/M1Benchmark -c Release --artifacts-path $out "-p:SdkBinaries=$pair"
dotnet build tools/BetaQualification -c Release --artifacts-path $out "-p:SdkDirectory=$pair"
$geometry = Join-Path $out 'bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll'
$math = Join-Path $out 'bin/M1Benchmark/release/M1Benchmark.dll'
$fvd = Join-Path $out 'bin/BetaQualification/release/BetaQualification.dll'
dotnet $geometry vehicle 30
dotnet $geometry kinematics 30
dotnet $geometry spline 12
dotnet $geometry track 12
dotnet $geometry structure 12
dotnet $geometry contact-train 2
dotnet $math batch 20
dotnet $math managed-solvers 20
dotnet $fvd preview 100 Distance
dotnet $fvd preview 100 Time
dotnet $fvd fit 7 Distance
dotnet $fvd fit 7 Time
```

The report uses nearest-rank warm percentiles and maximum bytes per sample. A sample is an entire batch where a batch size is given. The `vehicle`, `kinematics` and M1 CSVs report caller-thread allocations. Preview reports process-wide allocations, including request construction and all 401 consumer queries. Peak working set is a process high-water mark. GC counts describe the named runner or batch sequence, including its cold call. The small two-run contact sample describes observed values with limited tail evidence. Separate Release builds used the repository's scoped phase profiler with the .NET runtime allocation, GC, pause and timestamp counters. Those instrumented measurements locate work and allocation, while the uninstrumented DLL runs supply latency. The existing fixture runners preserve the output checks and timing boundaries without adding any benchmark package to the SDK. [Phase profiler](../tools/Alpha3Qualification/profile_engineering.py)

## Implementation and measured hot paths

- **Arc length and route placement.** Arc inversion passed station, index and map through a value tuple and static callbacks. It reuses the existing bracket and solves the same residual with the same quadrature error and budget. Arc and derived rail distance now carry per-query quadrature limits as a value. The derived map owns a reusable speed callback. Branch validation uses the list indexer, and the chord residual asks the existing guarded spline tangent evaluator for its first jet. The guard retains the full jet for inputs outside its existing safe range. Stops and guide visit endpoints reuse values already computed with the same side convention. [Arc map](../QuantumDynamix.Geometry/ArcLengthMap.cs) · [Track distance](../QuantumDynamix.Track/TrackDistanceMap.cs) · [Route placement](../QuantumDynamix.Vehicles/ArticulatedPathPlacement.cs) · [Wheel sampling](../QuantumDynamix.Vehicles/KinematicWheelPath.cs)
- **Hinge and nonlinear fitting.** One contiguous per-fit array owns local targets and both attachment-space offsets. The existing optimizer uses a stack buffer for each analytical Jacobian block up to 64 doubles and reuses a solve-local managed array above that size. Each callback still sees every entry initialized to `NaN`, including on subsequent calls. Empty constraints reuse immutable zero-length storage and the solve-local zero-row matrix. Final results own their arrays. Hinge pivot closure, the angle branch and final world-space guide checks still govern acceptance. [Hinge fit](../QuantumDynamix.Vehicles/KinematicHingePlacement.cs) · [Optimizer scratch and validation](../QuantumDynamix.Mathematics/NonlinearOptimizerEvaluation.cs)
- **FVD and longitudinal sampling.** The public preview profile identified displacement quadrature as the largest instrumented integration phase. Distance-authored motion sampling and scalar target evaluation had about 605 MB and 387 MB of exclusive allocation over the profiling run, which includes cold requests and the verified fit. Allocation came from closure creation even when the analytic or constant cases bypassed adaptive quadrature, and from captured predicates on the scalar composition path. Closures now live inside the quadrature fallback, and the composition checks the same breakpoint interval by index. Full FVD reconstruction now shares the same first quadrature panel between components when all three estimates pass. The path charges the original 45 evaluations and falls back to the existing adaptive integration when bounds or work require it. Time integration can likewise use the exact `+0` first panels for a built-in zero acceleration on their verified inward domain. Independent fit verification, checkpoint selection, cancellation and revision publication share the existing gates. [Scalar composition](../QuantumDynamix.Mathematics/FunctionComposition.cs) · [Distance trajectory](../QuantumDynamix.Track/LongitudinalTrajectory.Distance.cs) · [Displacement quadrature](../QuantumDynamix.FVD/HeartlineRotationPiece.cs)
- **Contact certificate.** The instrumented pair called rational normalization about 9.02 million times and spent most instrumented time there. The 990 attempted exact basis inversions and 504 independent box radii together took about 146 ms in that profile. The exact fraction type now cancels across products before multiplying and sums with the least common denominator. Once denominators share `g = gcd(b, d)`, a sum of reduced inputs can only cancel further by a divisor of `g`. Binary64 conversion similarly removes the significand's trailing zero bits before creating the exact power-of-two denominator. The 8,192-bit bound still applies to the reduced result. The box calculation uses bounded span scratch and converts each lift entry outward once. The observable projection reuses prepared Gram columns. All original interval checks and charged work remain in the path. [Exact fractions](../QuantumDynamix.Physics/ExactCoulombCertificate.cs) · [Comparison refinement](../QuantumDynamix.Physics/ExactCoulombComparisonRefinement.cs)
- **Other profiled paths.** On the reduced eight-chassis contact pull, geometry queries and coupled friction iteration each dominated their side of the step. The instrumented variant recorded about 591 ms in contact geometry and 524 ms in friction iteration across 40 steps. On the two-train operations workload, the clock path including model and record work accounted for about 596 MB of cumulative allocation. Phased operations accounted for about 18 MB and record construction 16 MB. The workloads support investigating orchestration, geometry and linear-solver scaling in M6. The single-threaded scalar and batch spline jets already allocated zero at the measured degree and workspace size. [Contact benchmark](../tools/M2GeometryBenchmark/ArticulatedContactBenchmark.cs) · [Operations and record workload](../QuantumDynamix.Tests/BetaOperatingTimelineTests.cs)

The separate operations and record replay passed nine tests. The three probed record deserializations totaled 21.5 ms and 38,976 bytes including first use. The nominal two-train records still match across offline and paced execution, including accepted ordering and alternate-deck routing. This small replay establishes interchange coverage for the profiling tool. Serialization throughput at representative session sizes remains an M6 measurement. [Record regression](../QuantumDynamix.Tests/EngineeringRecordTests.cs)

## Release measurements

Before editing the placement path, the retained runner reproduced the original 384 accepted placements, 2,346 path evaluations, 576,288 peak allocated bytes and `5.1958437552457326e-14 m` maximum chord error. The warm reproduction was 16.130 / 17.368 / 18.219 ms. The archived p50 / p95 / p99 were 15.980 / 16.200 / 16.207 ms. The two baseline distributions illustrate host timing variation.

| Warm fixture | M4 p50 / p95 / p99 (ms) | Candidate p50 / p95 / p99 (ms) | Peak allocated bytes, M4 → candidate |
| --- | ---: | ---: | ---: |
| Level A, 24 cars over 4 s and 9,600 evaluations | 64.294 / 107.879 / 126.299 | 62.812 / 65.060 / 67.328 | 1,766,600 → 0 |
| Level B, original 384 directed placements | 16.503 / 33.908 / 34.353 | 16.440 / 17.344 / 17.814 | 576,288 → 132,096 |
| Level B, same directed workload in focused runner | 16.592 / 18.011 / 20.444 | 16.384 / 17.277 / 17.407 | 576,288 → 132,096 |
| Level B, reusable caller bracket | 16.878 / 17.719 / 18.375 | 16.307 / 16.884 / 17.687 | 560,928 → 116,736 |
| Hinge fits, 384 attempts | 2.559 / 2.863 / 3.943 | 2.529 / 4.140 / 4.798 | 6,224,256 → 5,909,120 |
| Circle wheel path, 384 samples | 151.115 / 157.405 / 167.213 | 152.952 / 157.926 / 159.208 | 3,165,000 → 38,664 |
| Arc inversion, 4,096 ordered stations in a batch | 59.607 / 62.024 / 67.099 | 59.332 / 62.331 / 64.695 | 1,064,880 → 116,336 |
| Weighted quintic, 4,096 batch jets on the nominal 500 m spline | 1.921 / 3.365 / 3.365 | 1.895 / 2.134 / 2.134 | 0 → 0 |
| Track, rail and support sweeps, nominal 2,000 m | 52.397 / 60.066 / 60.066 | 51.633 / 66.763 / 66.763 | 25,914,968 → 25,549,584 |
| Batched clearance, nominal 2,000 m | 9.418 / 10.082 / 10.082 | 9.199 / 9.840 / 9.840 | 262,672 → 262,672 |
| Reduced articulated eight-chassis pull, 20 accepted steps | 565.368 / 572.531 / 572.531 | 564.967 / 571.985 / 571.985 | 76,710,064 → 72,331,168 |
| Paired-bar structural fixture, 1,000 free degrees of freedom | 1.464 / 3.833 / 3.833 | 1.455 / 4.223 / 4.223 | 3,060,224 → 3,060,224 |
| Managed SPD solver, 128 systems of order 48 | 16.066 / 25.372 / 25.615 | 16.329 / 25.078 / 29.057 | 15,021,056 → 15,021,056 |

The caller bracket costs 15,360 bytes per batch on both pairs, or 40 bytes per placement. Reusing it isolates the drop from 560,928 to 116,736 bytes in the placement workload. Directed placement still accepts all 384 poses with the archived chord error and work. The focused median throughput was about 23,100 → 23,400 placements/s. Two-visit preparation remained 408 bytes. In the focused runner the original directed batch saw GC counts of 1/0/0 → 0/0/0 and the wheel batch 5/0/0 → 0/0/0. The hinge sequence saw 11/0/0 → 11/1/0. Process peak working set for the focused runner remained about 49 MiB. The primary wheel and arc gains are in allocation. Rail-distance quadrature still dominates wheel runtime.

The local hinge optimizer used 3,088 model evaluations in each batch, accepted the same 361 fits and left the same 23 unresolved. The maximum accepted error against the authored hinge angle was `4.879e-9 rad`. The independent analytic circle reference matched wheel phase to `2.132e-14 rad` over all 384 samples. The arc benchmark checked equality of scalar and batch inversions and jets. Neither pair collected during the timed ordered batch invocations. The reduced contact pull retained 0.020 s, 31,520 geometry evaluations and `2.636e-6 N` maximum traction error with about 55 MiB peak process working set. The structural residual and errors matched, including maximum displacement error `6.618e-23 m` and reaction error `1.351e-13 N`. The SPD benchmark's known solution matched to `3.553e-15`. Across the geometry, track, structure and reduced contact fixtures the result columns matched row for row. Station and solver CPU scaling remain M6 work.

The ordered arc queries had similar scalar and batch medians on each pair. The bracket is input storage and the current pose is a value result. The performance case for a destination buffer depends on measured batching or publication benefits. Geometry preparation amortizes map construction. The wheel profile points to current and reference distance integration on every interior sample. Measure a prepared reference or numerical workspace with changing anchors and reversed visits as well as repeated anchors. This pass uses immutable published prefixes and their read-only spans. The adaptive FVD fallback retains its bounded temporary tangent rental and returns it on every exit.

### Preview and verified fit

Each default-runtime replay changed the same six 100 m windows, three each in Distance and Time, with 100 warm edits per window. Every request published its full window and all 401 samples. Reuse, accepted bounds and charged work matched. The fresh reconstruction of each last edit passed the existing accuracy checks. The table gives the first replay of each pair. [Preview parity checks](../tools/BetaQualification/Program.cs)

| Domain and window (m) | M4 p50 / p95 / p99 (ms) | Candidate p50 / p95 / p99 (ms) | Peak managed bytes, M4 → candidate | Maximum work |
| --- | ---: | ---: | ---: | ---: |
| Distance 0–100 | 23.406 / 105.732 / 107.300 | 22.489 / 104.323 / 109.094 | 17,749,712 → 4,370,960 | 464,019 |
| Distance 300–400 | 26.764 / 30.467 / 39.103 | 24.076 / 31.303 / 35.993 | 21,682,744 → 7,277,448 | 489,581 |
| Distance 500–600 | 31.259 / 40.126 / 51.639 | 27.438 / 33.642 / 49.474 | 26,283,112 → 9,542,376 | 571,958 |
| Time 0–100 | 22.644 / 104.879 / 109.476 | 21.541 / 103.092 / 107.842 | 11,921,488 → 4,373,256 | 1,133,688 |
| Time 300–400 | 25.676 / 35.741 / 38.713 | 23.309 / 25.691 / 29.274 | 15,532,040 → 7,280,448 | 1,196,070 |
| Time 500–600 | 28.990 / 32.555 / 40.996 | 27.525 / 30.308 / 39.920 | 19,076,512 → 9,548,816 | 1,397,305 |

The middle and late candidate windows remained under 50 ms p95 in the second default-runtime replay, with p95 values of 34.937 and 41.768 ms in Distance and 26.797 and 30.781 ms in Time. Early p95 remained above target in both runs. The candidate's slower early calls clustered at the beginning of the fresh process. For the first runs, the Distance process including cold requests and fit had GC count 429/120/96 → 124/100/99, total pause 207 → 131 ms and peak working set 179 → 138 MiB. Time had 312/103/92 → 129/105/104, 184 → 109 ms and 178 → 119 MiB. The repeat had peak working set 181 → 166 MiB for Distance and 195 → 174 MiB for Time. These are observations from separate fresh processes.

Disabling tiered compilation in a diagnostic replay changed the latency distribution substantially. Candidate Time p95 was 33.582 / 40.185 / 43.538 ms and candidate Distance p95 was 51.696 / 52.872 / 68.716 ms. A 40-edit diagnostic replay disabling tiered PGO alone still had early p95 in the 94–99 ms range for both pairs. Runtime warm-up remains a factor to isolate for the early consumer case. The candidate retains the existing runtime settings.

With tiered compilation disabled for both pairs, seven full 600 m reconstruction and verified-fit repetitions per domain all completed. Distance consumer p50 / p95 went from 796.337 / 819.957 ms to 580.389 / 622.023 ms with peak managed allocation 179.79 → 44.86 MB. Time went from 859.659 / 900.313 ms to 487.036 / 495.635 ms and 220.94 → 44.86 MB. Both retained work of 2,505,861 in Distance and 2,505,867 in Time. Peak process working set in these separate short runs increased from 74 → 112 MiB for Distance and 71 → 110 MiB for Time while cumulative managed allocation fell. Fit, reconstruction and verification times are separate in the raw CSVs.

### Archived exact certificate

Both original 1 ms entrances still prove existence and inactivity at 16 of 24 contacts, complete 495 attempted bases, and return `UnresolvedMotion`. Accepted production Level C trajectory duration remains 0 s. The timed cells are individual exact replays of each payload, with identical diagnostic output and per-payload work on both builds. [Historical bounds](M4PhysicsVehicleMechanics.md#frozen-contact-verification)

| Payload | Elapsed seconds, M4 → candidate | Caller-thread allocated bytes, M4 → candidate | GC gen 0/1/2, M4 → candidate | Work of 5,000,000 |
| --- | ---: | ---: | ---: | ---: |
| Symmetric | 31.806 → 17.845 | 3,460,849,240 → 2,255,409,800 | 205/50/7 → 132/45/3 | 4,165,073 |
| Eccentric | 38.011 → 17.588 | 4,202,371,328 → 2,656,649,672 | 253/55/9 → 159/52/6 | 4,207,001 |

The actual change is in managed integer arithmetic and scratch costs per charged work unit. Doubling the upper linear impulse radii yields `5.971e-10` and `5.947e-10 N·s` rounded upward for display. They still exceed the `1e-10 N·s` gate before publication rounding. Velocity radii are identical to the original path. Neither entrance produced an admitted state or impulse.

The candidate's instrumented replay still found exact sums and cross-cancelled products dominant, at about 5.89 million and 3.01 million calls respectively for the pair. Across 504 independent box-radius calculations, exclusive allocated bytes dropped from about 581 kB to 16 kB. The before and after rational probes use different hook boundaries. The uninstrumented table measures the overall certificate change.

## Correctness and compatibility

- **Managed regressions.** Debug and Release each passed 823 tests with zero failures or skips. A separate Release focus replay passed 47 placement, geometry, optimizer and preview cases. The new optimizer case exercises the reused large scratch buffer and checks that an incomplete second Jacobian callback returns `NumericalFailure`.
- **Independent exact verification.** Four B1 and seven B2/B2.1 Python tests passed. The archived equation inputs and pose sidecars are identical to `f4e7b14`. Independent B2.1 feasibility of the tighter linear impulse bound is retained for the two archives.
- **Distribution.** Both Release DLLs and their XML files were generated. The nine missing `<param>` entries in the integrator documentation are now present. The XML build reported zero warnings with the existing CS1591 suppression for missing member summaries. The Release test, timed DLL-only runners, DLL-only smoke and precompiled Alpha replays used the same candidate DLL hashes. The unchanged Alpha 2 and Alpha 3 test assemblies passed 624 and 724 tests. The precompiled Alpha 1 example and ten Alpha 1 geometry fingerprints matched, as did all three precompiled Alpha 2 examples.
- **Public inventory.** The reflected 7,333-entry M4 inventory was identical. It retained all 2,642 Alpha 1, 4,003 Alpha 2 and 6,256 Alpha 3 entries. The dependency manifests match the accepted baseline with the retained `0.1.1-functions.1` local Mathematics package version. The evidence directory contains the staged DLL/XML SHA-256 list and test results.

## Tooling and language audit

| Tooling | Classification and disposition |
| --- | --- |
| `M1GpuProbe/Main.cpp`, `Probe.h`, `DirectXBackend.h`, `VulkanBackend.h`, `Spline.hlsl`, `Build.cmd`, `Measure.ps1` | Historical research and superseded experiments for new GPU work. Keep the complete native build, timing and parity record for reproduction. The existing Zenith.NET feasibility probe is the starting point for a future approved compute workload. |
| `ZenithComputeProbe/Spline.slang`, managed probe and project | Active for optional standalone feasibility work. Production application requires end-to-end transfer, synchronization, numerical coverage and device-loss evidence. The production DLLs retain their existing dependency manifests. |
| `ContactFormulationResearch/entrance.py`, `test_entrance.py`, `ContactVerification/verify_entrance.py`, `test_verify_entrance.py` | Independent verification. Retain the separate Python exact arithmetic, fixture parsing and test cases. |
| `Alpha3Qualification/Compare-PublishedSdk.ps1`, `Test-PublishedConsumers.ps1`, `Test-DeveloperExamples.ps1`, `Test-FunctionExpansionConsumers.ps1` | Active release and compatibility tooling. A future consolidation candidate is the shared precompiled-consumer staging and replay logic if the parallel scripts become costly to maintain. |
| `Alpha3Qualification/Package-LocalSdk.ps1`, `Package-FunctionExpansion.ps1` | Active packaging or retained local distribution tooling. Keep package version handling, provenance and reproducibility. |
| `Alpha3Qualification/compare_performance.py`, `profile_engineering.py`, `M1Benchmark/Measure.ps1` | Active analysis and replay tools with historical evidence. Instrumentation orchestration and statistics are candidates for managed C# consolidation when changes to workflow justify it. |
| `Alpha3Qualification/print_handbook.py` | Retained document-generation tool, a candidate for retirement only after confirming its release-document workflow has a maintained successor. |

The existing managed tools remain the entry points for reproducible workloads. The pass adds no production language, dependency or unsafe code. [Managed development policy](../AGENTS.md#managed-c-and-performance-standards-for-m4m8-and-later) · [Zenith.NET study](Alpha3ZenithComputeFeasibility.md) · [Native probe record](M1GpuComputeBenchmark.md)

## M4 status and handoff

The next production contact step is to identify paired original rows from the input equations, after bilateral projection, and verify their shared normal and slip coordinates. The independent proof uses a four-pair coordinate construction from the archive. Its lower bounds depend on positive outer loads, a positive combined inner load and upper bounds on lateral forces coupled to roll. Production must derive that relation and its signs and enclose the original-row tails. The shared slip contradiction requires a strictly positive friction-disk margin after longitudinal force is subtracted. Grouping by wheel identity or assuming archive lever coefficients would leave these applicability conditions unproven. Keep the grouped observable remainder and outward-rounding checks through publication. This remains the blocker before smaller entrances, shared-bogie admission and both 36 m courses. [B2.1 derivation](B2FrozenEntranceContactVerification.md#b21-linear-impulse-bounds) · [Independent implementation](../tools/ContactVerification/verify_entrance.py)

Review the additive M5 DLL façade for one prescribed Level A/B route first. Compose existing track and rails, a device/block policy, branch-aware chassis poses and accepted seat telemetry. Define revision, visit, units, cancellation and failure contracts at the façade boundary before implementing public types. Keep the authoring mesh, renderer and application at the consumer boundary. [M5 starting scope](DevelopmentRoadmap.md#m5--high-level-engineering-sdk)

M6 should continue with varied-speed and mixed-domain preview replays, cancellation and supersession under load, larger route/rail workloads, and a justified prepared wheel reference or batch interface if production measurements support one. Profile repeated scaled factorizations, geometry queries, and record publication at integrated workload sizes before changing storage or concurrency. Establish deterministic merge order and coverage before SIMD or parallel scaling claims. Level C scalability and representative real-time claims depend on acceptance evidence over the full declared trajectory and events. The mandatory Beta gates still include accepted Level C results, end-to-end public workflows, and exact-candidate distribution and compatibility checks. [M6 computation](DevelopmentRoadmap.md#m6--production-computation) · [Beta qualification](DevelopmentRoadmap.md#m7--beta-integration-and-qualification)
