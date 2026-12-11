# Local Beta development checkpoint

The source checkpoint is `7ba457f7b93e8c35b152a49edeb602e0211ca571`, based on the committed mathematical function expansion at `34ffcdd2360697f156ecca13cbd78e5b9848fd74`. It preserves the existing Beta implementation, independent reference solvers, regressions, and DLL consumer. The published SDK remains `v1.0.0-alpha.3` at `b967c754c35e`. [Alpha 3 qualification](Alpha3Qualification.md) · [Function expansion](MathematicalFunctions.md)

## Qualification status

| Scope | Evidence |
| --- | --- |
| Published Alpha 3 | 724 passing Debug, Release, and staged-DLL cases on the published Windows x64 baseline. |
| Committed mathematical expansion | 759 passing Debug and Release cases. The local Mathematics package is `0.1.1-functions.1`, with assembly identity `0.1.0.0`. |
| Beta checkpoint regressions | The December 6, 2026 records contain 813 passes in Debug and Release, including the replay with the verified staged pair, and retain all 802 prior case names. The same verified pair passed the 624-case precompiled Alpha 2 and 724-case precompiled Alpha 3 suites. The distribution record reports retained Alpha API entries and 17 matched archived consumer outputs. |
| Level A/B fixture | The two-train operating test passed with the protected alternate moving-deck route, repeated dispatch, sensor reset, failed launch, and bounded train/pier clearance. Offline execution and both display pacing configurations agreed on the accepted records. The fixture supplies its motion and operating policy from the test harness. |
| Level C representative fixture | Both 24-wheel primary payloads returned `UnresolvedMotion` on the frozen production entrance at 1, 0.5 and 0.25 ms. Both returned no post-impulse velocity state or resultant. Independent numerical witnesses and certified reduced problems support the investigation. Qualification of both 36 m runs and dynamic evaluation of the separate shared-bogie variant remain open. |

The focused December 11, 2026 replay passed **62 cases with zero failures or skips** on the verified Release pair. It covered the operating timeline, both production entrance payloads, independent entrance diagnosis, reduced Coulomb and course reference tests, directed geometry, record interchange, load laws, preview, and analytic distance trajectories. The DLL-only `BetaQualification smoke` also passed, including the reduced frozen certificate. These checks reused the verified binaries. Full-suite, benchmark and curved-course workloads were outside this replay. [Operating test](../QuantumDynamix.Tests/BetaOperatingTimelineTests.cs) · [Distribution and compatibility](SDKDistribution.md#verify-the-local-beta-checkpoint-apis) · [Level C verification](BetaLevelCVerification.md)

## Retained evidence

The two SHA-256 manifests use paths relative to the SDK checkout. [Compiler source checksums](qualification/beta-checkpoint/sources.sha256) covers 140 SDK, 24 Mathematics, 67 test and one standalone consumer source file. The checksums came from the portable PDBs matched to their DLLs by CodeView identity and stamp. All 232 raw files matched those checksums, and their content matched the source commit after Git's configured text normalization. Thirty-four files had working-copy line endings that differ from the Git blobs. The archive includes the original compiler input bytes under `checkout-source/` for exact checksum comparisons. The manifest excludes generated and toolchain sources.

[Retained artifact checksums](qualification/beta-checkpoint/retained.sha256) identifies 74 original evidence files. The ignored local archive at `artifacts/checkpoints/beta-2026-12-11/evidence.zip` contains those files, the 232 source files, and both manifests. All 308 entries were checked against their SHA-256 digests. Archive SHA-256 is `448615abd61fff7097e4598ca8f670be919f1c0494f11ee35644d690746dc130`. The archive preserves selected evidence and original checkout bytes. Replaying the tests also uses the original test host and dependency directories under `artifacts/beta-gates/`.

| Evidence | Original checkout location |
| --- | --- |
| Verified Release DLL pair, portable PDBs, XML API documentation, and dependency manifests | `artifacts/beta-gates/staged-verified/`. The standalone smoke, the 813-case verified Release replay, and both verified precompiled replays use identical SDK DLLs by SHA-256. |
| Full development and archived regression records | `artifacts/beta-gates/qualification/verified-{debug,release,alpha2,alpha3}.trx`. `staged-final.trx` is the earlier staged replay. `PublicApi-verified.txt` is the retained API listing. The 802-case comparison uses `artifacts/beta-continuation/results/release-verified.trx`. |
| Saved rounded production entrance equations | `artifacts/beta-gates/entrance-final/{symmetric,eccentric}.json` and `entrance-final.trx`. Each capture records mass blocks, bilateral and contact rows and targets, free velocity, signed gaps, impulses, residuals, and recovery diagnostics. `artifacts/beta-gates/entrance-refinement/probe.log` records the smaller-step and shared-bogie outcomes. |
| Matched public preview and verified-fit results | `artifacts/beta-gates/replay-{preview,fit}-{base,final}-{Distance,Time}.{csv,log}`. The reported hashes identify the 802-case reference in `artifacts/beta-continuation/staged-sdk/` and the measured candidate in `artifacts/beta-gates/staged-regression/`. The measured candidate has different DLL hashes from `staged-verified`. Its compiler source checksums match the current implementation except for `FrozenCoulombRoot.cs`. |
| Historical matched Alpha 3 timings | `artifacts/alpha3-performance/comparison/` and `artifacts/alpha3-performance/geometry-replay/`. The archive retains the matched contact/preview logs and CSVs and the two geometry replay logs. |
| December 11 focused replay and smoke | `artifacts/checkpoints/beta-2026-12-11/focused-release.trx` and `dll-consumer-smoke.log`. |

The checked-in diagnostic can recapture the two entrance systems by running `ProductionEntranceDiagnosisTests.CompareIndependentSolverOnOriginalProductionRows` with `QD_FROZEN_DIAGNOSTIC_DIRECTORY` set to a fresh ignored output directory. Keep the archived captures as the original comparison inputs. [Capture source](../QuantumDynamix.Tests/LevelCReference/ProductionEntranceDiagnosisTests.cs) · [Benchmark interpretation](SDKProgrammingHandbook.md#composed-profile-performance-fixture)

## Next engineering task

Use the two saved rounded production entrance systems to diagnose the coupled Coulomb regimes under the existing frozen-row equations. Establish an admissible certified branch and an all-solutions bound for the required motion and resultants, or retain the unresolved outcome with the failed conditions identified. The approved rigid law, payloads and tolerances remain the comparison baseline. Continuous chart and event coverage and the full-course runs follow this entrance work. [Open production work](BetaLevelCVerification.md#open-production-and-full-course-work) · [Roadmap](EngineeringGapAnalysis.md#recommended-implementation-sequence)
