# M6 production computation and qualification

17 December 2026 · Local branch `development/production-computation` · GitHub main `ada1f60` · Tested source `6495b59`

**Restricted Level A/B development checkpoint. Qualification remains open.** Median time for 384 curved wheel samples fell from 104.78 to 53.29 ms. Median 16-car preparation fell from 0.958 to 0.155 ms and step allocation from 176,520 to 72,304 bytes. All 2,340 paired rows agreed on the compared work, coverage and error fields. The 50 ms preview objective remains unmet across configurations. Cold p95 worsened in both domains. The eccentric regression, six Alpha 1 fingerprints and continuous Level C gates remain open.

## What changed

Before editing the SDK, the M5 DLL consumer allocated 510,209 bytes per two-run pair. At step 160 the commanded 16-car fixture allocated 229,168 bytes. The curved wheel batch cost roughly 108 ms after startup. Late-window p95 reached 59.202 ms for Distance and 55.152 ms for Time. These were diagnostic runs with the original runtime defaults, separate from the controlled comparison below.

- [Session](../QuantumDynamix.Operations/Engineering/Session.cs) and [operations](../QuantumDynamix.Operations/RideOperations.cs) retain the accepted replay state and a cursor into the model's time/order-sorted commands. A trial clones mutable dictionaries, occupant sets, dwell and dispatch state. It applies localization at order −1, then the admitted same-time commands. Only a successful trial advances the checkpoint. The ordinary replay API and separately phased runner keep their ordering. Scheduled runs still charge the whole logical history and can exhaust MaximumEvents. The event counter measures that budget. Actual calls cover only the current batch. Copy cost can still grow with the dispatch ledger.
- [Model](../QuantumDynamix.Operations/Engineering/Model.cs) indexes car and bogie occurrences and shares prepared wheel paths within one immutable route for equal ordered rail IDs. [Frame](../QuantumDynamix.Operations/Engineering/Frame.cs) fills one bracket array per chord directly and retains the frozen replay block list. Branch and origin maps remain trial-owned. Captures share accepted state. Query results still carry their own run provenance.
- [Wheel path](../QuantumDynamix.Vehicles/KinematicWheelPath.cs) still computes signed travel as current cumulative guide distance minus reference distance. Phase adds signed travel divided by radius in metres, with axle sign. For a default bank and built-in constant track and rail offsets, the first computed reference can be reused at the identical binary64 route coordinate. Each path owns one immutable entry. Volatile.Read and Interlocked.CompareExchange publish its key and value together. A competing reference may miss and recompute. Current guide, engagement, alignment, direction and numerical checks still execute. Changing the prepared route creates new paths. The concurrent test races distinct anchors on both circular rails.
- The [integrator](../QuantumDynamix.FVD/HeartlineReconstructionIntegrator.cs) stages accepted pieces in 128-element pages instead of growing a contiguous list of large structs. Read-only references avoid copying rotation pieces into probes. Span copies build an owned compact snapshot including the validated prefix. Pages remain local and collectible. This still copies prefixes and allocates a final array. Short jobs can leave most of one page unused.
- [Quaternion normalization](../QuantumDynamix.Math/Quaterniond.cs) divides four components in independent `Vector256<double>` lanes when accelerated. Maximum-component scaling, ordered sum of four squares, square root and second division retain the scalar formula and rounding order. Tests compare component bits through subnormal and maximum finite scales. Scalar fallback remains available. No fused reduction, fast reciprocal, native dependency, shared scratch buffer or parallel event queue. The sequential integration and event dependencies give no evidence for changing merge order. The measurements compare the bundle of changes. They do not isolate the SIMD contribution.

## Matched experiments

Windows x64 build 26300, Core i7-14700KF, 28 logical processors, Balanced, SDK 10.0.404 and runtime 10.0.15. Same DLL-only runners, CPU 0, tiered compilation disabled for both pairs. Final candidate followed by baseline after regression jobs finished. One process per series except the separate fresh launches. Times use Stopwatch and nearest-rank percentiles. Small n makes p99 the maximum in several rows. A single pass cannot establish general throughput or isolate scheduler noise. Allocation counts are process-wide for FVD and caller-thread for the consumer and kinematics. Peak working set includes runtime and earlier activity in that process.

### Interactive preview and geometry

The [FVD runner](../tools/BetaQualification/Program.cs) builds six adjacent regions on one authored axis, 600 m at 20 m/s with a distance-authored bank. Each visual request includes edit creation, submission and 401 samples at 0.25 m spacing. First means a new process with fixture and assembly identification already done, timed from edit construction. OS launch is excluded. Warm rows start at the listed station after a full seed. Mixed rotates starts through 500, 300, 0, 300, 500, 0 twice, replacing the previous perturbation. It includes the initial unseeded request. Full rebuilds the same input across 600 m and consumes the same window. Fit separately includes reconstruction, fitting and forward verification.

| Fixture | n | M5 p50 / p95 / p99 ms | M6 p50 / p95 / p99 ms | Median bytes M5 → M6 |
| --- | ---: | ---: | ---: | ---: |
| Distance-first | 20 | 97.6565 / 100.7915 / 101.6596 | 110.0558 / 184.4179 / 185.6797 | 4362304 → 2966608 |
| Distance-warm-0 | 30 | 41.6652 / 43.9849 / 45.4302 | 38.5818 / 40.5639 / 57.8545 | 4362144 → 2965928 |
| Distance-warm-300 | 30 | 43.8463 / 48.9304 / 50.4831 | 42.5436 / 47.3988 / 50.2660 | 7269928 → 5946432 |
| Distance-warm-500 | 30 | 52.4799 / 56.5254 / 56.8265 | 49.4375 / 52.3494 / 54.7944 | 9534480 → 8353448 |
| Distance-mixed | 12 | 52.5096 / 326.6872 / 326.6872 | 49.1247 / 319.8868 / 319.8868 | 7270424 → 5946672 |
| Distance-full | 12 | 263.3031 / 269.4381 / 269.4381 | 243.4344 / 248.0298 / 248.0298 | 30520536 → 17913672 |
| Distance-verified-fit-warm | 7 | 503.8288 / 510.3971 / 510.3971 | 485.0707 / 492.9970 / 492.9970 | 40347800 → 27735840 |
| Time-first | 20 | 98.8824 / 100.7837 / 104.4593 | 97.3915 / 106.0456 / 151.5704 | 4366736 → 2971040 |
| Time-warm-0 | 30 | 30.9004 / 32.6216 / 35.5484 | 28.5965 / 32.8548 / 38.6281 | 4365952 → 2968480 |
| Time-warm-300 | 30 | 34.1270 / 38.7778 / 38.8408 | 31.4214 / 34.4514 / 34.4735 | 7272480 → 5948936 |
| Time-warm-500 | 30 | 40.0471 / 42.5117 / 43.2773 | 36.7097 / 38.3398 / 39.3168 | 9537272 → 8355752 |
| Time-mixed | 12 | 39.3528 / 271.0531 / 271.0531 | 37.3494 / 256.6779 / 256.6779 | 7272976 → 5948984 |
| Time-full | 12 | 196.8182 / 202.4831 / 202.4831 | 179.8434 / 183.4100 / 183.4100 | 30523088 → 17916272 |
| Time-verified-fit-warm | 7 | 433.0322 / 442.3912 / 442.3912 | 414.0134 / 419.9404 / 419.9404 | 40346840 → 27738304 |

Both pairs completed all 180 warm requests, 40 first requests and 24 mixed requests with zero failed samples. Maximum observed position difference at fresh comparisons was 0 m. The final late Time request used 1,397,305 preview units and reused through 500 m. The corresponding Distance request used 571,958. Full reconstruction counters exclude some nested preview charges. Do not compare counts across those modes as equivalent units. Verified fits completed in both domains. The candidate first verified fits took 663.062 ms Distance and 588.186 ms Time.

- Distance warm misses at 0/300/500 m changed from 0/1/30 to 1/1/10. Time had zero warm misses on both pairs. All 40 fresh launches per pair exceeded 50 ms. Mixed misses changed from 7 to 6 Distance and remained 6 Time. Even after the first mixed request, rebuilding a Time prefix from 0 through 400 m took 117.49 ms.
- For the entire preview processes, including the final fit and checks, Distance collections (generations 0/1/2) went from 61/52/51 to 48/41/31 and peak bytes from 117,870,592 to 114,782,208. Time went from 76/69/69 to 48/46/32 and 121,884,672 to 115,064,832 bytes. Mixed peak bytes fell from 135,905,280 to 116,793,344 Distance and 135,708,672 to 110,841,856 Time.
- A separate M5-style default-runtime replay without CPU pinning, 20 warm edits per window, measured Distance p95 of 42.272/46.317/52.812 → 41.764/55.556/46.826 ms and Time 36.338/52.956/53.520 → 40.764/51.072/48.207 ms. The middle-window misses remain. Reproduce by running the built BetaQualification.dll directly with `preview 20 Time` and `preview 20 Distance` in fresh shells.

A supplementary five-process diagnostic on CPU 0 with regression traffic present found default-tiering first-request medians of 535 ms Distance and 365 ms Time. Disabling tiering reduced these to 110 and 97 ms. This is a host configuration experiment. No runtime setting is forced on consumers. JIT and startup costs remain material. A preloaded session can serve repeated edits, but its preparation must still be counted. An upstream change can invalidate the entire prefix. Preserve the 50 ms p95 objective for consumer-ready requests.

Fresh reconstructions check both sides where available, frame directions, position, bank, station, elapsed time, speed and accelerations. These comparisons share the forward algorithm. Separate evidence comes from the verified-fit forward checks, analytic circle and straight fixtures and existing geometry regressions. A complete visual window alone grants no engineering admission. Cancellation during nested integration, concurrent supersession, stale edits and prefix limits run in the regression suite.

### Track authoring and motion

The [consumer](../tools/EngineeringConsumer/Program.cs) measures Apply versus Build on a 3 km line. Four section samples per edit compare track and rails exactly. Marker edits retain rails, rail offsets rebuild rails, bank changes and the degree-one to degree-two straight spline replacement rebuild the heartline. The latter changes spline representation without changing the physical line. Repeat includes construction and a one-second timed run crossing onto visit five of a four-arc circuit, checking a 9 m seat radius at 0.4 rad/s against 1.44 m/s². The long layout is straight. Arbitrary network topology changes and long mixed-curvature multi-train runs remain unqualified.

| Fixture | n | M5 p50 / p95 / p99 ms | M6 p50 / p95 / p99 ms | Median bytes M5 → M6 |
| --- | ---: | ---: | ---: | ---: |
| marker | 100 | 0.0042 / 0.0056 / 0.0069 | 0.0041 / 0.0050 / 0.0111 | 816 → 816 |
| marker-full | 100 | 0.2737 / 0.3399 / 0.6229 | 0.2700 / 0.3709 / 1.1102 | 181608 → 181616 |
| rail | 100 | 0.1675 / 0.1974 / 0.2348 | 0.1671 / 0.2282 / 0.2363 | 109944 → 109944 |
| rail-full | 100 | 0.2706 / 0.3030 / 0.3797 | 0.2710 / 0.3202 / 0.5975 | 181336 → 181344 |
| bank | 100 | 0.2327 / 0.2947 / 0.3062 | 0.2321 / 0.3052 / 0.3466 | 181016 → 181024 |
| bank-full | 100 | 0.2691 / 0.3422 / 0.4582 | 0.2703 / 0.3495 / 0.7853 | 180992 → 181000 |
| spline | 100 | 0.3141 / 0.3946 / 0.6050 | 0.3132 / 0.3764 / 0.4904 | 181360 → 181368 |
| spline-full | 100 | 0.3522 / 0.4066 / 0.4937 | 0.3496 / 0.4202 / 0.4796 | 181336 → 181344 |
| repeat | 30 | 3.4408 / 3.7471 / 5.8843 | 3.5127 / 4.0310 / 7.2741 | 905984 → 901880 |

The commanded Level B line uses 1, 4 and 16 cars of 250 kg at 2 m pitch, sharing intermediate bogies with two 0.2 m wheels each. The model starts at 100 m and 4 m/s. A block reservation becomes active at 1 s. Each of 160 calls advances 0.125 s, queries every chassis and wheel, checks occupancy ownership and compares X to the analytic car midpoint and phase to 2.5 rad per step. Preparation excludes track construction and session start. Capture is measured separately. Steps include the first call. Standalone route, hinge and wheel rows use [directed placement](../tools/M2GeometryBenchmark/VehicleBenchmark.cs) and [kinematics](../tools/M2GeometryBenchmark/KinematicBenchmarks.cs).

| Fixture | n | M5 p50 / p95 / p99 ms | M6 p50 / p95 / p99 ms | Median bytes M5 → M6 |
| --- | ---: | ---: | ---: | ---: |
| prepare-1 | 20 | 0.1599 / 0.1728 / 0.1990 | 0.1457 / 0.1581 / 0.1608 | 17872 → 16392 |
| step-1 | 160 | 0.3640 / 0.5380 / 1.6525 | 0.2816 / 0.3415 / 1.2941 | 114840 → 18320 |
| checkpoint-1 | 160 | 0.0005 / 0.0008 / 0.0060 | 0.0006 / 0.0009 / 0.0017 | 88 → 88 |
| prepare-4 | 20 | 0.3204 / 0.3376 / 0.3817 | 0.1218 / 0.1518 / 0.1572 | 33384 → 25360 |
| step-4 | 160 | 0.6675 / 0.7747 / 1.2724 | 0.5925 / 0.7363 / 1.3076 | 130256 → 30968 |
| checkpoint-4 | 160 | 0.0005 / 0.0008 / 0.0014 | 0.0006 / 0.0008 / 0.0010 | 88 → 88 |
| prepare-16 | 20 | 0.9582 / 1.0439 / 1.3951 | 0.1548 / 0.1803 / 0.1811 | 93232 → 58696 |
| step-16 | 160 | 1.9306 / 2.2308 / 3.9491 | 1.8322 / 2.0729 / 3.7063 | 176520 → 72304 |
| checkpoint-16 | 160 | 0.0006 / 0.0009 / 0.0015 | 0.0007 / 0.0010 / 0.0013 | 88 → 88 |
| level-b-route-preparation | 30 | 0.0001 / 0.0019 / 0.0024 | 0.0001 / 0.0022 / 0.0055 | 408 → 408 |
| level-b-directed-32x12 | 30 | 11.7998 / 15.0171 / 15.3906 | 11.7777 / 12.9421 / 13.5272 | 132096 → 132096 |
| directed-reused-bracket-32x12 | 30 | 11.6477 / 13.1436 / 13.5167 | 11.8667 / 12.1691 / 12.2132 | 116736 → 116736 |
| hinge-fit-384 | 30 | 1.9087 / 3.5650 / 4.4668 | 1.8409 / 4.8205 / 5.3893 | 4678080 → 4678080 |
| wheel-sample-384 | 30 | 104.7810 / 107.5472 / 110.0942 | 53.2886 / 54.9957 / 56.1305 | 38664 → 38664 |

Each consist completed 20 simulated seconds without a 125 ms overrun. Maximum absolute deviation across chassis X (m) and wheel phase (rad) was 2.85e−13 or less. At step 160 both 16-car runs charged 162 logical events, 80 placement evaluations and 34 wheel samples. Allocations rose from 81,048 bytes on step one to 272,528 on M5 and from 71,952 to 72,312 on M6. Capture stayed at 88 bytes. Scale measurement intervals recorded GC 13/0/0 → 11/1/0 and process peak 58,011,648 → 58,159,104 bytes.

The 384 directed placements retained 2,346 evaluations and 3.51e−14 maximum reported error or less. All 384 hinge fits completed with 3,134 evaluations and maximum accepted guide residual 9.757e−9 m or less. Hinge p95 increased and allocations remain high. The complete circular revisit also slowed at p95. No uniform speedup is claimed. Wheel phase error stayed below 2.14e−14 rad across 384 samples. Both kinematics processes recorded 8/1/0 collections in the full hinge batch, none on wheel samples and peaks of 51,511,296 → 51,830,784 bytes.

The standard enabled/disabled launch consumer completed 100 pairs and 1,600 steps per build with direct comparisons. First calls including output were 238.224 → 232.602 ms. Warm p50/p95/p99 were 0.6179/0.9389/2.4285 → 0.5975/1.0316/2.1219 ms, with 509,969 → 493,689 bytes per pair, GC 3/1/0 for both and peak 58,011,648 → 58,433,536 bytes.

The 125 ms interval is a comparison to simulated elapsed time only. No owner-approved real-time envelope exists for these measurements. The example covers a reservation, shared pins, device on/off, a denied crossing with atomic retry, a two-pin fit and a separate circular revisit. It does not combine all of them in the largest consist. No contact loads, suspension dynamics or continuous rigid-body qualification follow.

## Numerical, binary and historical checks

| Gate | Observed |
| --- | --- |
| Full Debug and ordinary Release | 882/882 each, zero skipped. Focused Release with DOTNET_EnableAVX=0 passed 28/28. |
| Extended Release with retained entrance archive and sweep | 881/882. ProductionCoulombCertificateDoesNotPublishUnprovedEntranceReactions(True) retained expected Y = 0, delta 1e−7, observed −0.1787168316842473. |
| Independent Python | Formulation 4/4 and verification 7/7. Both fresh primary systems passed angular velocity, linear velocity and impulse checks at 495 bases each. Twice-rounded radii 1.851174692832005e−12 and 1.8509492779085426e−12 N·s. Four pose and equation files identical across Debug, Release and extended. No independent shared-system proof. |
| Compatibility | Precompiled Alpha 2 passed 624/624 and Alpha 3 passed 724/724. Strict Alpha 1 stopped on six of ten legacy geometry checksums. All ten matched M5. Three separately replayed Alpha 2 examples agreed with originals. |
| Public API and artifacts | 8,326 case-sensitive entries identical to M5. Alpha 1/2/3 retained 2,642/4,003/6,256. Both manifest changes passed the existing Mathematics 0.1.1-functions.1 rule. XML parses with 2,737 and 196 entries. Test documentation generated CS1591 warnings. No SDK warning observed. |
| DLL consumers | Both smoke and engineering programs passed. Release test, historical test, GPU and timed runner DLL hashes matched their staged pair. |

Keep the [M4 findings](M4Completion.md) and [M5 limits](M5Implementation.md). No changes to eccentric expectations, fingerprints, tolerance, solver limits or publication criteria. The six mandatory primary continuous Level C references still have 0 s accepted each. Frozen results cannot qualify trajectories. The 25% time and 30% allocation reductions remain unevaluated.

### Local SDK

The staged development pair is under `artifacts/m6/final/sdk` with symbols and dependency manifests. The checkout-local evidence is ignored by Git. The baseline pair under `artifacts/m6/final/base` was built at the fetched merge using Release and GenerateDocumentationFile=true. SDK SHA-256 values follow.

| Candidate file | SHA-256 |
| --- | --- |
| QuantumDynamixLib.dll | `95C374131D0B88A6F915620FE743F858B48BBB969B8B2CA0C3353F3607BB0435` |
| QuantumDynamixLib.xml | `0C9FD69B2F45EB0066281D20147129FB6F63CCCE92590390102396FDD46BFC3F` |
| QuantumDynamix.Mathematics.dll | `0B2E5D76F2FF51A5737FD69F2ED093E2519F04201D5B539EA882381A5C6747D4` |
| QuantumDynamix.Mathematics.xml | `A4B60E9B5D2682F133861AC2AEE21A37EB9BD0745A8274C6E818412E3B1A0CFB` |

## Zenith.NET decision

Keep the two managed SDK assemblies and CPU binary64 authority. A separate [Zenith.NET probe](../tools/ZenithComputeProbe/Program.cs) using the staged pair ran FP64 shuffled rational curve positions with 15 measured repetitions on the desktop RTX 4070, driver 617.42. Median milliseconds below include concurrent regression traffic, so crossovers are indicative. Both backends stayed within 1.43e−14 m on these two sizes.

| Backend | Samples | CPU 8 workers | Verified round trip | Resident | Submit and wait | Host verification |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Vulkan | 16,384 | 1.177 | 1.015 | 0.258 | 0.377 | 0.516 |
| Vulkan | 262,144 | 11.469 | 18.506 | 6.258 | 7.996 | 8.530 |
| DirectX 12 | 16,384 | 1.597 | 1.174 | 0.372 | 0.576 | 0.473 |
| DirectX 12 | 262,144 | 9.747 | 18.296 | 6.391 | 9.205 | 7.735 |

At 262,144 sites the Vulkan pack, stage and host readback medians were 0.326, 0.934 and 0.616 ms. DirectX 12 measured 0.333, 0.106 and 0.635 ms. Component medians need not sum to total medians. Device setup plus compilation exceeded 900 ms on both. Resident evaluation is promising for large independent samples and visual mesh preparation when data stays on device. No end-to-end mesh pipeline was measured. Branch-dependent continuation, ordered events, interval proofs and tiny interactive jobs have no demonstrated advantage here.

The [earlier precision and validation evidence](Alpha3ZenithComputeFeasibility.md) found micrometre-scale FP32 and mixed position differences and larger surface derivative errors. Agreement on ordinary inputs cannot establish cross-device bit determinism. Before any adoption, verify output coverage against CPU references, fence in-flight work, discard stale revisions, test deliberate device loss and recovery, and recompute on CPU after an invalid result. Those recovery paths remain unqualified. No production GPU dependency or application work.

## Reproduce on Windows desktop or laptop

Use PowerShell 7 and .NET 10 in the checkout. Use the same two staged DLL directories on each machine, including their manifests and XML. The scripts build development runners in fresh output directories. Record power mode, CPU, GPU driver and plugged-in state. Close other heavy jobs, use the same affinity, then reverse the order for a second pass. The RTX 5090 laptop was not measured here.

```powershell
$r = (Resolve-Path artifacts/m6/final).Path
$out = (New-Item -ItemType Directory "artifacts/m6-run-$(Get-Date -Format yyyyMMdd-HHmmss)").FullName
./tools/Measure-Production.ps1 "$r/sdk" "$out/after"
./tools/Measure-Production.ps1 "$r/base" "$out/before"
./tools/Compare-Production.ps1 "$out/before" "$out/after" | Export-Csv "$out/comparison.csv"
```

[Measure](../tools/Measure-Production.ps1) verifies each copied DLL hash and retains host data, raw CSVs, smoke and stderr logs. Add `-DefaultTiering` to both commands with fresh paths for the host-default experiment. [Compare](../tools/Compare-Production.ps1) checks paired keys and recorded work, error and coverage fields before reporting percentiles. Its Over50ms column is descriptive outside preview requests. Inspect separate consumer and GC logs. Initial scale and kinematic rows are first calls within a process. Error and work fields with no corresponding measurement are zero in the scale CSV. Only step rows measure chassis and phase error. Mixed rows validate fresh geometry outside timing.

For an optional GPU replay with the existing probe packages restored, run

```powershell
dotnet build tools/ZenithComputeProbe -c Release --artifacts-path "$out/gpu" "-p:SdkBinaries=$r/sdk"
$probe = "$out/gpu/bin/ZenithComputeProbe/release/ZenithComputeProbe.dll"
nvidia-smi --query-gpu=name,driver_version --format=csv
foreach ($api in 'vulkan','dx12') {
    dotnet $probe $api 64 262144 15 > "$out/$api.csv"
}
```

Confirm the device in the CSV header on hybrid laptops. Use the [M5 regression procedure](M5Implementation.md#reproduction) with a fresh output root and the [archived compatibility and Python replay](M4S2Reliability.md#reproduction-in-the-permanent-checkout). Compare against the M5 inventory case-sensitively. Local raw evidence is in `artifacts/m6/final`, including run-sdk, run-base, comparison.csv, captures, historical stages, TRX and probe CSVs. Python unit logs and the initial diagnostic runs are one directory above. Historical archives are separate prerequisites for verification.

## M7 handoff

Retain the exact candidate and baseline for replay. The measured profiles support restricted A/B experimentation and offline numerical review. Keep first-request, late Distance and cross-region latency open. Recheck the pacing envelope with owner-selected course, active services, outputs, accuracy and deadline before any real-time claim. Resolve the eccentric interpretation and Alpha 1 compatibility decision separately. Require all continuous Level C comparisons before Beta. No M7 implementation, merge, tag, push or release.
