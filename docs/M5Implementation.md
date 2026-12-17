# M5 engineering SDK implementation and qualification

17 December 2026 · Local development/engineering-sdk · Base 6de1d85

**Restricted Level A/B implementation. Qualification remains open.** The local .NET 10 DLL pair supports the workflows below. Two preview measurements exceed the performance objective. The historical extended and compatibility gates remain red. No release, merge or M6 work has been performed.

## Public surface

- [Contracts and factories](../QuantumDynamix.Operations/Engineering/Contracts.cs) introduce QuantumDynamix.Engineering inside QuantumDynamixLib.dll. EngineeringResult, EngineeringIssue and ResultOrigin clarify the review names Outcome, Issue and Origin. See the [approved review record](M5EngineeringSdkProposal.md) and [programming handbook](SDKProgrammingHandbook.md). The declarations in source are authoritative.
- [TrackEditor](../QuantumDynamix.Operations/Engineering/Authoring.cs) accepts versioned continuous tracks, including weighted splines and bank profiles. A marker edit can reuse the entire prepared rail set. A rail change can reuse the underlying heartline. A changed spline or bank triggers reconstruction. Existing [spline](M2SplineGeometry.md), [forward preview](M1IncrementalReconstruction.md), [inverse and hybrid design](Alpha3InverseFvd.md) operations remain the editing tools. There is no automatic conversion from a preview to accepted geometry.
- [RideBuilder](../QuantumDynamix.Operations/Engineering/Builder.cs) and [EngineeringModel](../QuantumDynamix.Operations/Engineering/Model.cs) prepare one directed itinerary and one consist. Collections are copied at admission. Named occurrences share pins only when explicitly referenced. Delegate-backed scalar functions are excluded from retained engineering profiles. The underlying offset factory marks its own constant closures. Scalar composition carries information about external functions.
- [EngineeringSession](../QuantumDynamix.Operations/Engineering/Session.cs) uses the existing clock. The prescribed path solver accepts additional operational cuts through an internal overload, preserving its stopping and discriminant logic. OnPath requires identity mapping. Timed supports admitted monotone intervals and repeated visits. The session refuses an unresolved crossing instead of estimating the event by interpolating display frames. Review accepted time even after a refusal.
- [EngineeringFrame](../QuantumDynamix.Operations/Engineering/Frame.cs) assembles branch-bracketed chords, authored hinges, independent wheel guides and rigid seat readings. Level A differentiates the banked path using station derivatives. With signed speed v and acceleration a the linear acceleration is T a + T′ v². Rotation follows the analogous frame-rate relation. PointTelemetry applies angular and centripetal offset terms before subtracting gravity and rotating to sensor axes. Fitted Level B poses only supply derivatives in the admitted straight translation case. Contact resultants are unavailable throughout A/B. Advanced records keep their existing contact semantics.

## What ran

Evidence lives under the ignored checkout directory `artifacts/m5`. The staged SDK contains two DLLs, XML documentation, managed symbols and dependency manifests. No production dependency was added. The Release pair matched the test output, historical test stages, smoke runner and DLL example by SHA-256.

| File | SHA-256 |
| --- | --- |
| QuantumDynamixLib.dll | `81BA9C6205E0D963EA8C74BCD0E4912E798B7F545FEFE5BDACBBC0E98A9F84EB` |
| QuantumDynamixLib.xml | `0C9FD69B2F45EB0066281D20147129FB6F63CCCE92590390102396FDD46BFC3F` |
| QuantumDynamix.Mathematics.dll | `904B58C37A25D55E872520B0E0ED54EDCC947AAF1F1B92F394DC49D1C880E7BB` |
| QuantumDynamix.Mathematics.xml | `A4B60E9B5D2682F133861AC2AEE21A37EB9BD0745A8274C6E818412E3B1A0CFB` |

| Check | Observed | Local evidence |
| --- | --- | --- |
| Debug and ordinary Release | 880/880 each, zero skipped. Includes [five new tests](../QuantumDynamix.Tests/EngineeringSessionTests.cs). | Debug.trx, Release.trx |
| Extended Release with archive | 879/880. Sole failure in ProductionCoulombCertificateDoesNotPublishUnprovedEntranceReactions(True). Y measured −0.1787168316842473 against zero with delta 1e−7. | extended.trx |
| Independent Python | Formulation 4/4 and verification 7/7. Fresh symmetric and eccentric primary captures each passed velocity, angular velocity and impulse checks at 495 bases. Debug, Release and extended captures matched byte for byte. | ContactFormulationResearch.log, ContactVerification.log, fresh.log, poses-* |
| Historical binaries | Alpha 2 624/624 and Alpha 3 724/724. Alpha 1 example and all three Alpha 2 examples matched. | alpha2.trx, alpha3.trx, strict.log, three.log |
| Strict geometry fingerprints | Six of ten differ from Alpha 1, zero differ from the M4 candidate. Compare length, repetition and checksum. Raw CSV comparison also includes elapsed time. | fingerprints.log and *-M2GeometryBenchmark/out.txt |
| API inventory | 8,326 entries, 993 additions, no removed M4 entries. Alpha 1/2/3 retained 2,642/4,003/6,256. Both manifest changes passed the existing Mathematics version rule. | reflect.log, verified.txt |
| Documentation | XML parses for both assemblies, 2,737 and 196 member entries. Generating XML for the entire test build also produced CS1591 warnings on test code, including the new tests. No SDK compiler warnings in the Release log. | Release.log, hashes.csv |
| DLL-only | Existing smoke passed. [Consumer](../tools/EngineeringConsumer/Program.cs) built without warnings. Enabled 15 m and 6 m/s, disabled 14 m and 4 m/s after one second. Both matched direct path motion and chord poses at all eight steps. | smoke.log, consumer-build.log, consumer-1.log through consumer-3.log |

The example also verifies a two-pin attachment, 10 rad of wheel travel across a seam, both blocks occupied, a shared bogie, failure atomicity on denied entry, successful reserved entry and an offset seat on the fifth visit of a four-arc circuit. Missing wheel guide and Level C requests are refused. The tests exercise reverse travel, a stop, stale and cancelled edits, pause, restart, recorder saturation, checkpoint lineage, timed motion, bank edits, geometry reuse, circular acceleration and device conflict.

## Performance

Windows x64, Intel Core i7-14700KF, SDK 10.0.404, .NET 10.0.15. The consumer benchmark includes construction, two runs, 16 steps, direct comparisons and queries per pair. Each process performed 100 warm pairs with full coverage. First invocation includes console output and JIT, excludes process startup. Bytes measure allocations on the calling thread. Peak is process working set.

| Process | First ms | Warm p50 / p95 / p99 ms | Bytes per pair | GC 0/1/2 | Peak bytes |
| --- | ---: | --- | ---: | --- | ---: |
| 1 | 213.635 | 3.7254 / 4.6416 / 7.1417 | 510,209 | 3/1/0 | 55,410,688 |
| 2 | 260.769 | 3.5842 / 7.8792 / 11.6053 | 510,209 | 3/1/0 | 56,365,056 |
| 3 | 231.467 | 3.6141 / 4.3961 / 5.9874 | 510,209 | 3/1/0 | 55,369,728 |

An initial probe measured 596,577 bytes per paired workflow. For a single consist without stations or commands, current localization determines occupancy. That case now replays only current localization. Other cases retain bounded history and can exhaust the event budget. Additional validation and example checks changed between probes, so the difference is descriptive. No isolated speedup or production throughput claim follows. No SIMD, native changes or new pooling policy.

| Preview window | Distance p95 ms | Time p95 ms |
| --- | ---: | ---: |
| 0–100 m | 38.959 | 40.766 |
| 300–400 m | 46.620 | **59.349** |
| 500–600 m | 49.187 | **54.476** |

All 120 warm previews completed with zero failed queries. Each domain also ran cold windows and verified fit. The 50 ms p95 objective was missed twice. See preview-Distance.csv and preview-Time.csv for work, allocations, coverage, wall times and peak memory.

## Reproduction

From the permanent checkout use a fresh evidence directory. The following commands assume restored SDK and test projects. Keep the M4 evidence and this run intact.

```powershell
$r = (New-Item -ItemType Directory "artifacts/m5-$(Get-Date -Format yyyyMMdd-HHmmss)").FullName
foreach ($config in 'Debug','Release','extended') {
    $build = if ($config -eq 'extended') { 'Release' } else { $config }
    $env:QD_B2_POSE_DIRECTORY = "$r/poses-$config"
    $env:QD_FROZEN_DIAGNOSTIC_DIRECTORY = $env:QD_B2_POSE_DIRECTORY
    if ($config -eq 'extended') {
        $env:QD_B2_ARCHIVE = "$pwd/artifacts/beta-gates/entrance-final"
        $env:QD_ENTRANCE_SWEEP = '1'
    }
    dotnet test QuantumDynamix.Tests --no-restore -c $build -p:GenerateDocumentationFile=true --results-directory $r "--logger:trx;LogFileName=$config.trx"
}
Remove-Item Env:QD_B2_POSE_DIRECTORY,Env:QD_FROZEN_DIAGNOSTIC_DIRECTORY,Env:QD_B2_ARCHIVE,Env:QD_ENTRANCE_SWEEP
$pair = (New-Item -ItemType Directory "$r/sdk").FullName
Copy-Item bin/Release/net10.0/Quantum* $pair
Copy-Item QuantumDynamix.Mathematics/bin/Release/net10.0/*.deps.json $pair
dotnet build tools/EngineeringConsumer -c Release "-p:SdkDirectory=$pair"
1..3 | ForEach-Object { dotnet tools/EngineeringConsumer/bin/Release/net10.0/EngineeringConsumer.dll --benchmark }
dotnet build tools/BetaQualification -c Release --artifacts-path "$r/smoke" "-p:SdkDirectory=$pair"
$smoke = "$r/smoke/bin/BetaQualification/release/BetaQualification.dll"
dotnet $smoke smoke
foreach ($domain in 'Distance','Time') { dotnet $smoke preview 20 $domain > "$r/preview-$domain.csv" }
foreach ($tool in 'ContactFormulationResearch','ContactVerification') { python -B -m unittest discover -s "tools/$tool" -v }
```

Use the [retained replay and compatibility commands](M4S2Reliability.md#reproduction-in-the-permanent-checkout) with the new capture directory and staged pair. Compare the inventory against artifacts/m4finish/final/verified.txt case-sensitively, allowing additions only. The strict comparison stops at Alpha 1, so run all three later examples separately.

## Remaining limits and M6 handoff

Keep the [M4 decisions](M4Completion.md) open. No changed historical thresholds or expected values. Continuous representative Level C coverage remains 0 s for each of six runs. Frozen primary evidence does not establish shared-system independence or trajectory validity.

- Timed admission requires supported acceleration enclosures and refuses unresolved interior reversals or ambiguous crossings. General force-driven repeated itineraries, moving geometry, coupled mechanism loops, suspension response and wheel reactions remain outside the supported domain.
- The new layer reuses existing FVD, closure, rail and device kernels. Direct high-level parity has not been demonstrated for every actuator, compound edit, station dispatch policy, hinge branch, simultaneous event or solver budget. The example compares selected channels. Advanced interval records do not encode every high-level field. The checkpoint is process-local.
- Work counters cover orchestrated calls and reported solver evaluations. They are not a bound on wall time or every inner numerical operation. Cancellation is cooperative. Command-bearing sessions replay history and can reach the configured event cap. No broad profile qualification or all-device performance claim.
- For a future authorized M6 effort, retain these fixture inputs and accepted coverage. Measure command-history scaling, trial copying, marker and rail rebuild cost, and the two time-authored preview overruns. Isolate direct, orchestration and recorder costs before changing memory layout, JIT behavior or vectorization. Preserve replay determinism, failure atomicity, binary64 and independent evidence. M6 has not started.
