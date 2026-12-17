# QuantumDynamixLib development roadmap

**Updated 2026-12-17 · Five primary milestones remaining.** This roadmap organizes development into substantial, outcome-oriented work packages. M4–M8 are the only remaining primary milestones. All numbered subphases, including M4.S.1–M4.S.6, are internal engineering objectives and acceptance criteria, not separate assignments or user-facing milestones.

**Local engineering checkpoint.** The [M5 implementation report](M5Implementation.md) records supported Level A/B sessions on development/engineering-sdk from main 6de1d85. Debug and ordinary Release passed 880/880 each. Extended Release passed 879/880. The [M4 report](M4Completion.md) retains the unresolved eccentric expectation, Alpha 1 fingerprints and zero accepted representative Level C duration. No release decision has been made.

A passing result applies only to the named fixture, model, binary pair and observed quantities. Retain the managed C# implementation, two-assembly SDK, .NET 10 target, CPU binary64 engineering authority, independent verification, approved physical models, existing compatibility and numerical qualification gates.

## Primary roadmap

| Milestone | Outcome | Status |
| --- | --- | --- |
| **M4** | Physics, vehicle mechanics, numerical stabilization and engineering hardening | Implementation advanced, qualification blocked |
| **M5** | High-level engineering SDK and supported consumer workflows | Local Level A/B implementation and DLL checks complete for the reported cases. Qualification remains open. |
| **M6** | Production computation, responsiveness and scalability | Partial foundations; full milestone pending |
| **M7** | Integrated engineering verification and Beta qualification | Pending; release gates remain open |
| **M8** | Production readiness and stable version 1.0.0 | Pending |

## Milestone execution and checkpoints

- Authorize one substantial milestone at a time, rather than individual subphases. Once approved, execute its complete applicable scope autonomously as prerequisites clear.
- Treat the detailed identifiers below as internal tracking and traceability references. Do not introduce new primary milestones or require additional prompts merely to move between internal objectives.
- Use meaningful local Git checkpoints and consolidated engineering evidence. Report progress primarily at milestone level, with accepted scope, outstanding blockers and the next meaningful deliverable.
- Continue independent approved objectives when an engineering blocker prevents another objective from advancing. Do not mark a blocked requirement complete or waive a release gate. An approved, restricted M5 workflow may proceed independently of unresolved Level C work; this is not M4 or Beta qualification.
- Ordinary internal implementation, testing, profiling and documentation decisions within an approved scope do not require separate owner approval. Stop for material changes to governing physical models, numerical methods outside the approved scope, tolerances, fixtures, compatibility contracts, qualification requirements, dependencies or release decisions.
- Keep production code in the permanent SDK checkout and use the project branch prefixes in `AGENTS.md`. Record input and artifact hashes, fixture/model, tolerances, reference versions, accepted coverage, work limits and unresolved evidence. Use finite budgets; retry a failed method only with new evidence or a materially different approach. Preserve accepted trajectory prefixes and explicit refusals.
- Preserve historical release tags, independent archives and evidence. Do not push, merge, publish or tag unless authorized by the owner. [Repository instructions](../AGENTS.md) · [Engineering approval boundaries](EngineeringGapAnalysis.md#decisions-and-approval-boundaries)

## M4 — Physics and Vehicle Mechanics

**Qualification blocked.** Frozen shared contact, circular flight events in a restricted domain, two-pin fitting, numerical publication checks, managed allocation reductions and public XML documentation are implemented. General curved event coverage and uncertainty propagation still block both 36 m trajectories at all three step sizes. Coupled placement with unknown bogies, general joint topology and calibrated physical models remain open. Retain both failed regression gates and the initial preview latency misses in the [qualification record](M4Completion.md). The detailed requirements below remain in force.

**Completion:** satisfy the existing applicable M4 and stabilization acceptance criteria, with evidence for every claim. Retain unresolved requirements explicitly if a finite engineering budget or approval boundary prevents closure. In particular, do not confuse an admitted frozen entrance or reduced straight-flight coverage with an accepted continuous trajectory. No Beta qualification follows from completing a restricted portion of M4.

[Physics and vehicle mechanics evidence](M4PhysicsVehicleMechanics.md) · [Physical stabilization](PhysicalStabilization.md) · [Managed performance refinement](ManagedPerformanceRefinement.md) · [Internal stabilization criteria](#m4s--engineering-stabilization-and-numerical-hardening)

## M5 — High-Level Engineering SDK

**Local implementation under review.** See the [engineering report](M5Implementation.md), [programming handbook](SDKProgrammingHandbook.md) and [design record](M5EngineeringSdkProposal.md). Keep the engineering layer additive and separate from future application frameworks. Preserve advanced APIs and the existing qualification boundaries.

**Completion:** integrated public workflows with parity, revision handling, cancellation, failure semantics, deterministic operation and tested consumer contracts for the declared Level A/B scope. Physical load claims remain subject to their independent Level C gates. Execute the entire applicable milestone once approved; unresolved rigid contact qualification need not block independent approved Level A/B work.

## M6 — Production Computation

**Partial foundations; full milestone pending.** Deliver measured CPU performance, allocation and memory improvements, SIMD and deterministic parallelism where justified, incremental geometry and FVD responsiveness, prepared vehicle articulation and real-time execution envelopes. Optional Zenith.NET compute requires a justified consumer and verified end-to-end parity; retain CPU binary64 authority.

**Completion:** reproducible matched-binary evidence against approved workloads, including accepted coverage, error, cold/warm latency, deadlines, memory and work. Preserve the existing 50 ms p95 interactive preview objective and representative Level C performance objectives within their qualified scope. Do not count omitted work or refusals as a speedup.

## M7 — Beta Integration and Qualification

**Pending; Beta release blocked.** Integrate public authored track, force-driven design, geometry, vehicles, operations, clearance, telemetry and supported engineering workflows. Qualify the declared execution profiles and the mandatory representative Level C comparisons. Verify the exact candidate DLL/XML pair and compatibility, packaging and distribution evidence.

**Completion:** all retained mandatory Beta gates pass on the selected candidate. Any model-specific or conditional extensions remain outside the release claims until independently supported. Beta publication requires separate owner approval.

## M8 — Version 1.0.0

**Pending.** Stabilize supported numerical and API contracts, programming examples, documentation, packaging, platform support, maintenance policy and reproducibility evidence after Beta.

**Completion:** the owner-approved 1.0.0 engineering envelope and exact release candidate pass all applicable qualification and compatibility requirements. Stable release publication requires separate approval.

---

## Internal engineering acceptance criteria — reference only

The following detailed criteria are preserved for engineering traceability, audit disposition and verification. They are **not additional milestones or separate user assignments**. Internal identifiers and historical evidence links remain valid. Execute these objectives within their parent milestone and report remaining blockers without fragmenting the user-facing roadmap.

### M4 — Physics and Vehicle Mechanics — internal objectives

**In progress.** The work divides into representative rigid Level C qualification and a kinematic track for Levels A/B. The kinematic phases can advance under their own approved domains while continuous rigid trajectories remain unqualified.

| Internal objective | Status and next gate |
| --- | --- |
| **M4.1 Contact formulation and independent entrance verification** | **Complete for B1–B2.1.** Reuse the two hashed archives, exact original-row checks, finite 495-basis verification, pose sidecars, component enclosures and failure regressions. Keep existence, bounds for all admissible solutions, exact motion uniqueness, identifiable reactions and production admission as distinct findings. Exact uniqueness and individual running-wheel and joint reactions remain unestablished on the archived systems. [Verification scope and cost](B2FrozenEntranceContactVerification.md#work-limit-and-replay) |
| **M4.2 Production C# certificate** | **Primary frozen entrance gate passed.** Both 1 ms archives and the current 1, 0.5 and 0.25 ms primary inputs return bounded motion and an enclosed linear resultant. Individual reactions remain unresolved. Shared motion and resultant bounds also pass at all three sizes. See the [eccentric discrepancy](M4Completion.md#why-the-extended-sweep-is-red). [Evidence](PhysicalStabilization.md) |
| **M4.3 Continuous contact geometry and events** | **Partial.** The rigid step exposes the predicted endpoint and numerical projection changes in momentum and kinetic energy. The reduced projection regression checks a fresh requery. The [circular kernel](M4Completion.md#continuous-coverage-and-vehicle-envelope) adds planar exterior radial flight. The internal straight-flight kernel encloses first events for declared radial branches with bounded gap and rate inputs. [Reduced scope](PhysicalStabilization.md) Continuous production branch coverage, overlap identity and event order with propagated uncertainty still gate the short curved windows. [Projection evidence](M4PhysicsVehicleMechanics.md#projection-accounting-and-continuous-contact) |
| **M4.4 Curved-course qualification** | **Blocked by continuous M4.3 coverage and subsequent frozen-state admission.** Complete repeatable 36 m traces for symmetric and eccentric 24-wheel payloads at 1, 0.5 and 0.25 ms. Use independently assembled geometry and contact equations, a reference step initially at most 0.125 ms with 0.0625 ms and further refinement as needed, the quarter-budget reference rule, and separate production convergence checks. The existing position, attitude, speed, event, resultant, momentum, energy/work, geometry and solve limits govern. [Frozen course quantities and budgets](BetaLevelCVerification.md#comparison-quantities-frozen-for-the-curved-course-fixture) |
| **M4.5 Route-aware kinematic placement** | **Implemented for fixed admitted routes and caller-bracketed branches.** Directed visits, rigid axle spacing, bank, stops, reverse, repeated visits, seam sampling and explicit refusal reuse the existing chord solve. The integrated motion and device workflow and moving docks remain follow-ups. [Fixed-route kinematics](M4PhysicsVehicleMechanics.md#fixed-route-kinematics) |
| **M4.6 Hierarchical bogies and vehicle topology** | **Partial.** Bounded single-axis parent/child fitting preserves pivot closure with authored frames, limits and guide residual checks. The verified slice covers mirrored saddle pivots and sequential trailer positioning. Two known spherical anchors now admit a [roll fit](M4Completion.md#continuous-coverage-and-vehicle-envelope). Unknown coupled placements, multiaxis joints, general topology and dynamic coverage remain open. [Hinge verification](M4PhysicsVehicleMechanics.md#fixed-route-kinematics) |
| **M4.7 Independent wheel paths and rolling** | **Implemented for a declared continuously engaged wheel guide.** Prepared route-based distances and signed phase preserve each wheel's separate guide, mounting and rolling radius through stops and reversals. Integrated wheel placement and changes of engagement still need geometry and event evidence. [Guide paths and phase](M4PhysicsVehicleMechanics.md#fixed-route-kinematics) |
| **M4.8 Compliant contact, suspension and traction** | **Foundations reviewed. Expansion conditional.** Choose required load outputs and obtain installed clearance and preload, tread and suspension measurements, and held-out traction data before selecting a calibrated model. [Conditional model evidence](M4PhysicsVehicleMechanics.md#conditional-physical-models) |

### M4.S — Engineering Stabilization and Numerical Hardening

**In progress, 2026-12-13.** The [independent engineering audit](QuantumDynamixLib-Independent-Engineering-Audit-2026-12-12.md) at `d6cb8ae` supplies the finding IDs below. M1–M7 in this table are audit findings. The historical milestones retain their numbers. **M4.S.1 and the four M4.S.2 reliability cases pass for the tested scope. M4.S.3 passes the rotating fixtures. M4.S.4 bounds primary and shared entrances with one disputed expectation. M4.S.5 covers restricted straight and circular flight. Representative trajectories and full M4.S.6 qualification remain open.** The strict Alpha 1 geometry fingerprint gate remains open. Six of ten outputs differ by one binary64 spacing on both M4.S.1 and M4.S.2. [Comparison and limitations](M4S2Reliability.md#evidence) Each internal objective requires its own evidence before closure; these are not separate milestone assignments.

Retain the existing assemblies, managed C# and authoritative binary64 computation, exact and outward proofs, independent reference programs, public source and binary compatibility, and frozen qualification and work limits. Separate successful regression, safe refusal and positive engineering qualification in every report.

| Internal objective and audit scope | Acceptance criteria |
| --- | --- |
| **M4.S.1 — Computational geometry stabilization** · H1, M1 | Reproduce both defects first. Both length paths must recover analytical straight and curved references under extreme rational weights or explicitly fail when unresolved. Include partial stations, inversion, zero-chord excursions and sided knots. Constant polygons must have zero derivatives and length, no tangent and no invertible map. Check translated jets through third order, curvature and torsion, retain tiny real motion, run Debug and Release regressions and compare matched geometry timings and allocations. [Evidence](M4S1Geometry.md) |
| **M4.S.2 — Numerical and SDK reliability** · M2, M3, M4, clock checkpoint | Resolve the coincident 7 m start, 6 m/s, −6 m/s² stop at 10 m and 1 s with zero speed and deterministic event precedence. Test nearby separate events. Resolve all 384 analytical hinges including 161–183 within the existing 1e−8 m guide limit and retain infeasible refusals. Reject omitted mandatory JSON data including datum, sequence, times, revision, fidelity and required channels while preserving explicit valid zeros and round trips. Reject inconsistent epoch/tick/time checkpoints including tick 1000 at time zero for a 1 ms clock. Reproduce uninterrupted restart results. **Verified at `7a881e7`.** Both configurations passed 860/860. All 384 hinge fits passed with a maximum accepted guide error of 9.7564e−9 m. [Reproductions, measurements and compatibility exception](M4S2Reliability.md) |
| **M4.S.3 — Physical impulse correctness** · H2 | Independently verify acceleration compatibility and physical impulse divided by step for free and supported rotating pairs at 1, 0.5 and 0.25 ms and further refinement. Require convergence to 1 N joint force and 17.62 N support respectively, correct engagement without artificial lift, and separate state, reaction, projection, momentum and energy/work evidence. Keep calibrated compliant predictions conditional on M4.8 data. [Verified rotating pairs](PhysicalStabilization.md#rotating-pairs) |
| **M4.S.4 — Production contact certification** · H3, M5, M6 | Bind ordinary equation digests to both archived proofs, replay the production recovery inputs including approximate velocity, and report admission separately from containment. Pass M4.2 for both 1 ms entrances under 5,000,000 units each, then verify smaller steps and shared bogies including 12 contacts beyond the 32-row limit. Test coupled friction, redundant reactions and nonunique motion. Specify and exercise rounding-inclusive component, vector, radius and diameter gates immediately inside and outside each publication boundary across working-set, sliding and comparison paths. Require proof over all admissible solutions and atomic refusal on uncertainty. [Current shared bounds](M4Completion.md) and [prior refusal](PhysicalStabilization.md#frozen-contact) |
| **M4.S.5 — Continuous contact qualification** · H4 | Independently demonstrate interval exclusion, branch identity and overlap ownership, guide/upstop transfers, simultaneous release and engagement, ordered localized events and propagated geometry uncertainty. Pass short windows then both complete 36 m payload traces at all M4.4 steps against independent refined references under every frozen gate. Sampled coverage alone leaves this open. [Reduced coverage and remaining gates](PhysicalStabilization.md#continuous-coverage) |
| **M4.S.6 — Performance and SDK hardening** · H5, M7, L1 | Measure accepted coverage, latency distributions, allocations, GC, memory, proof work and errors for contact, geometry, fitting, vehicle and FVD workflows on matched release binaries. Demonstrate repeatable improvements against baseline within approved profiles. Document Track/Physics responsibilities, shared kernels and compatibility wrappers, trace certificate stages to equations and proof tests. Triage the 878 CS1591 diagnostics and complete engineering contracts for units, frames, domains, precision, ownership, cancellation, failure, loads and coverage. Verify DLL/XML consumption, API compatibility and qualification on the actual release pair. |

For M4.S.6, isolate wheel/patch identifier lookup, repeated dense Jacobian construction, largest-error quadrature interval selection and exact proof arithmetic in profiles. Record their contribution before deciding whether to change them. Include accepted work and refusals so losing difficult cases cannot count as a speedup.

The restricted M5 fixed-route implementation is under review. Level A/B results cannot qualify physical loads. M4.S does not grant Level C admission or supersede M7–M8.

### M5 — High-Level Engineering SDK — internal objectives

**Supported scope.** The [DLL consumer](../tools/EngineeringConsumer/Program.cs) exercises enabled and disabled runs, bounded placement, repeated visits, operational denial and seat telemetry. The report lists remaining evidence gaps.

| Internal objective | Status and next gate |
| --- | --- |
| **M5.1 Public C# design and first DLL workflow** | Implemented and exercised against the staged pair. Retain direct comparison and refusal cases. |
| **M5.2 Geometry, reusable definitions and authoring** | **Partial.** Reuse continuous spline/rail geometry, directed track and vehicle definitions, bank profiles, and forward, inverse and windowed FVD. The engineering API now composes reusable definitions, independent device intervals and station blocks. Broader device combinations still need parity checks. Verify sided intervals and seams, revision-aware spline/bank edits, mixed-region authoring, multivariable closure and independently sampled fit. Apply any continuous constraint only within its proven bound. [Geometry and FVD packages](EngineeringGapAnalysis.md#2-geometry-for-track-junctions-and-bounded-sweeps) · [Geometry-driven authoring](A1SdkArchitectureReview.md#continuous-geometry-and-distance-based-operations) |
| **M5.3 Sessions, devices and operations** | **Partial.** The clock, devices and blocks passed the scoped Level A/B harness. The session orchestrates a single consist on fixed geometry. Review concurrent pause, bounded replay and coincident event behavior across broader fixtures. Preserve existing direct-force device behavior, unknown occupancy and repeatable offline and paced acceptance. [Operations and timing requirements](EngineeringGapAnalysis.md#4-route-aware-simulation-devices-and-operations) |
| **M5.4 Telemetry and engineering result queries** | **Partial.** Accepted records, timestamped telemetry and JSON interchange exist. Accepted frames expose poses, available derivatives, specific force and events. A/B contact resultants remain unavailable. Preserve grouped resultants independently of reaction availability and retain unresolved and event-sided outcomes. [Records and interoperability](EngineeringGapAnalysis.md#8-accepted-engineering-records-and-interoperability) |
| **M5.5 Extensibility and consumer boundaries** | Immutable inputs and accepted observations form the integration boundary. Hosting, rendering, audio and GPU work remain outside the SDK. |

### M6 — Production Computation — internal objectives

**Partial.** The Alpha milestones and local Beta checkpoint provide CPU optimizations, benchmarks and optional GPU experiments. Representative improvements need matched measurements over accepted work.

| Internal objective | Status and next gate |
| --- | --- |
| **M6.1 CPU baseline, SIMD, parallelism and memory** | **Partial.** The managed pass reproduced pinned Release geometry, solver, vehicle, contact, clearance and structural baselines. It removed measured allocations while retaining numerical outputs for the sampled workloads. Profile representative scaling before choosing layout, SIMD or parallel changes and check deterministic merge order and numerical parity. The representative Level C time and allocation objectives (25% and 30% reductions) await a qualified reference workload. [Measured refinement](ManagedPerformanceRefinement.md) · [Scaling requirements](EngineeringGapAnalysis.md#9-measured-cpu-performance-and-scalability) |
| **M6.2 Incremental FVD and geometry** | **Partial.** Revisioned checkpoints, public windowed preview and prepared mesh reuse are in place. Matched Distance and Time replays reduced allocations and retained coverage and work. Early fresh-process requests remain above the **50 ms p95** consumer-ready objective. Exercise mixed regions, bank/rail/topology edits, concurrent supersession and cold/warm costs against fresh rebuilds. Preserve separate verified-fit evidence. [Preview refinement](ManagedPerformanceRefinement.md#preview-and-verified-fit) |
| **M6.3 Prepared articulation and real-time execution** | **Partial foundations.** The pass measured directed route placement, reusable caller brackets, bounded hinge fits and wheel samples independently. Rail-distance integration still dominates wheel sample time. Measure setup, invalidation and composed pose queries as larger workloads become available. Qualify a declared hardware/workload/deadline contract using p50/p95/p99, missed deadlines, accepted time and accuracy with events active. Real-time representative Level C remains unqualified. [Kinematic measurements](ManagedPerformanceRefinement.md#release-measurements) · [A1 workloads](A1SdkArchitectureReview.md#focused-evidence-before-adding-new-functionality) |
| **M6.4 Optional Zenith.NET compute** | **Feasibility measured. Production integration is conditional.** Standalone probes establish workload-dependent results and limits. Require a justified consumer, end-to-end transfer and synchronization costs, numerical and coverage parity, revision admission and device-loss recovery. CPU binary64 retains engineering authority. [Compute feasibility](Alpha3ZenithComputeFeasibility.md) · [Optional compute boundaries](EngineeringGapAnalysis.md#12-consumer-boundaries-and-optional-compute) |

### M7 — Beta Integration and Qualification — internal objectives

**Blocked for Beta release.** The scoped A/B fixture passed with matching offline and paced records. The exact Beta source/DLL checkpoint has regression, smoke and compatibility evidence. Representative Level C must pass M4.2–M4.4 and the retained independent comparison before Beta. Preserve the qualification scope and measure the accepted workloads on the selected candidate. Calibrated contact, flexible-track dynamics and production GPU compute remain conditional extensions outside the retained Beta scope. [Beta scope](EngineeringGapAnalysis.md#beta-qualification-scope)

| Internal objective | Status and next gate |
| --- | --- |
| **M7.1 Supported end-to-end workflows** | **Partial.** Retain the two-train operating fixture, geometry/authoring and clearance checks, and accepted-record interchange. On the candidate pair, run the supported authored track and FVD, rail/support geometry, route/device/block, fault/reset, clearance, and record export/replay workflows through public DLL entry points. [End-to-end verification requirements](EngineeringGapAnalysis.md#verification-strategy) |
| **M7.2 Execution profiles** | **Partial.** **Interactive Preview** has scoped windowed FVD coverage and latency evidence. Finish revision/cancellation and coverage qualification for advertised paths. **Real-Time Simulation** has A/B repeatability and primitive performance baselines. Establish the integrated motion/event accuracy and deadline envelope. **Engineering Analysis** has existing geometry, clearance and preliminary structural evidence, with representative Level C blocked. **Numerical Verification** has analytic, reduced and archived entrance evidence and finite-work failure tests. Qualify the supported independent workflows and representative trajectory comparisons. Declare the physical model, execution budget and supported outputs for each profile. [A1 profile contracts](A1SdkArchitectureReview.md#6-simulation-profiles-and-numerical-verification) |
| **M7.3 Integrated engineering verification** | **Partial, with the mandatory Level C component blocked.** Retain scoped Level A/B operations, conditional clearance and geometry bounds, and preliminary static structural regression for any included claim. Compare integrated accepted vehicle, contact, operations and geometry outputs against independent references within the retained budgets. Preserve the approved beam reference and its limits as the gate for future structural dynamics work. Moving-load, modal and flexible-track extensions follow separately approved evidence and prerequisites. [Structural verification](EngineeringGapAnalysis.md#10-structural-loads-and-dynamics) · [Approved beam reference](EngineeringGapAnalysis.md#decisions-and-approval-boundaries) |
| **M7.4 DLL compatibility and Beta distribution** | **Partial.** Retained checkpoint reports document 813 Debug and Release passes, staged-pair replay, precompiled Alpha 2/3 replays and DLL-only smoke. Repeat Debug/Release, precompiled replays, API/XML/assembly checks and DLL-only examples on the exact Beta candidate. Record package and binary provenance, supported platform, compatibility and representative performance. Publication requires separate owner approval. [Retained verification](BetaCheckpoint.md#qualification-status) · [Distribution guide](SDKDistribution.md#verify-the-local-beta-checkpoint-apis) |

### M8 — Version 1.0.0 — internal objectives

**Pending release qualification.** Beta and the owner-approved 1.0.0 engineering envelope are prerequisites. Existing Alpha documentation, packaging and compatibility evidence provide the baseline.

| Internal objective | Status and next gate |
| --- | --- |
| **M8.1 Public API and numerical contracts** | **Pending stabilization.** Define supported models and operating domains, numerical and schema contracts, units, frames, ranges, tolerances, failure semantics and compatibility rules. Approve any breaking change or new physical validity claim separately. [Numerical and release contracts](EngineeringGapAnalysis.md#1-numerical-and-release-contracts) |
| **M8.2 Documentation and programming examples** | **Partial foundations.** XML docs, programming guides and C# examples exist. Bring the public examples and numerical limits up to the supported 1.0.0 API, and verify the examples with the released DLL pair. [Programming handbook](SDKProgrammingHandbook.md) |
| **M8.3 Packaging and platform compatibility** | **Partial foundations.** The existing Windows x64 .NET 10 Alpha qualification and matched DLL/XML distribution provide the baseline. Qualify the exact release bundle and any separately selected additional platforms or distribution channels. Carry forward the package symbol and provenance policies. [Distribution guide](SDKDistribution.md) · [Native symbol policy](NativeSymbolStorage.md) |
| **M8.4 Release qualification and maintenance** | **Pending.** Establish the supported maintenance and compatibility policy, exact-candidate qualification, archived reproducibility evidence and owner-approved release decision. Validate physical claims against held-out measurements where applicable. [Verification and validation criteria](EngineeringGapAnalysis.md#verification-strategy) |

---

## Release history and checkpoint

| Published pre-release | Release commit | Historical scope |
| --- | --- | --- |
| `v1.0.0-alpha.1` | `f7190c6` | M1 Computational Performance Foundation. [Publication verification](M1PublicationVerification.md) |
| `v1.0.0-alpha.2` | `1c207d4` | Advanced Computational Geometry, including the geometry documented under M2. [Release notes](Alpha2ReleaseNotes.md) · [M2 spline geometry](M2SplineGeometry.md) |
| `v1.0.0-alpha.3` | `b967c75` | Consolidated Rapid Engineering Development. Keep the earlier M3, M3.1, M3.2 and M3.3 inverse FVD milestones and phase identifiers in their original development history. [Release notes](Alpha3ReleaseNotes.md) · [M3.x status](../README.md#m3x-development-status) |

The published roadmap and release tags use the historical identifiers above. M4–M8 identify remaining development objectives. The existing numbered engineering packages 1–12 remain references to requirements and verification details, with their placement shown below. [Engineering packages](EngineeringGapAnalysis.md#implementation-packages)

The preserved Beta source and qualification-tool checkpoint is `7ba457f`, with provenance at `32c830c` and the `development/beta-checkpoint` tip at `88d7964`. The latest audited research checkpoint is `57428b4` on `development/contact-verification`, descended from the Beta checkpoint via B1, A1 and B2. The verified Beta DLL pair has its own source and artifact hashes. It predates the later independent entrance refinements. Alpha 3 remains the latest published pre-release. [Checkpoint and retained artifacts](BetaCheckpoint.md#retained-evidence)

The later local checkpoint `c658f0e` and its report preserve those archives and document the primary frozen production admission breakthrough. [Current physical stabilization evidence](PhysicalStabilization.md)

## B-series and A-series crosswalk

| Prior task or follow-up | Audited disposition | Internal reference |
| --- | --- | --- |
| **B1** contact formulation, physical-model assessment and exact entrance feasibility (`435b75d`) | Complete for the research scope. Proved existence for both archived 1 ms inputs and zero guide/upstop reactions across all admissible solutions. Initial motion and linear impulse bounds were too wide for the frozen publication gates. The model survey leaves calibrated contact and traction subject to separate evidence and approval. | M4.1, M4.8, M7.2. [B1 report](B1ContactFormulationResearch.md) |
| **B2** frozen entrance contact verification and moment datum (`466ef1e`) | Complete for the initial research scope. Independently passed both frozen velocity gates with rounding and bounded both common-datum angular resultants. Its initial whole-train linear impulse bound exceeded the frozen gate. Exact reaction attribution remains open. | M4.1–M4.2. [B2 bounds before refinement](B2FrozenEntranceContactVerification.md#b2-bounds-and-frozen-gates-before-refinement) |
| **B2.1** component-wise whole-train linear impulse refinement (`57428b4`) | Complete for the two archived 1 ms inputs. Outward twice-rounded bounds of `1.852e-12` and `1.851e-12 N·s` pass the independent `1e-10 N·s` check. The later M4.S.4 replay admits both frozen inputs. | M4.1–M4.2. [B2.1 bounds](B2FrozenEntranceContactVerification.md#b21-linear-impulse-bounds) |
| **B-series production and trajectory follow-up** | M4.S.4 admits the two original archives and six current primary entrances. Six shared entrances have bounded motion and resultant. The eccentric expectation and both full traces remain open. | [Current evidence](M4Completion.md) · [Prior evidence](PhysicalStabilization.md) · [Historical Level C verification](BetaLevelCVerification.md) |
| **A1** SDK architecture, numerical libraries and geometry-driven articulation (`27e8330`) | Complete as a review. It audited the public API, proposed usage and compatibility contracts, compared reference libraries, examined chord and hierarchy options and defined profile requirements. M4 and the managed pass supply the fixed-route, hinge and wheel slices and scoped measurements. The integrated M5 façade and profile qualification are pending. | M4.5–M4.7, M5.1, M6.1–M6.3, M7.2, M8.1. [A1 review](A1SdkArchitectureReview.md) |
| **A2** first high-level SDK implementation follow-up | The [M5 checkpoint](M5Implementation.md) implements the first restricted Level A/B workflow. Broader qualification remains open. | M5.1–M5.2, with M4.5 and M6.1 baseline evidence. [A1 priorities](A1SdkArchitectureReview.md#8-priorities-and-relationship-to-b2) |
| **A-series workflow and benchmarking follow-up** | Public windowed FVD, directed geometry, operations, clock and records already supply partial implementation. M5 adds reusable definitions and guided wheel queries. General articulation, external extensions and broader performance qualification remain open. | M4.5–M4.7, M5.2–M5.5, M6, M7 and M8. [A1 focused evidence](A1SdkArchitectureReview.md#focused-evidence-before-adding-new-functionality) |

## Existing engineering package index

| Existing package | Roadmap placement |
| --- | --- |
| [1 Numerical and release contracts](EngineeringGapAnalysis.md#1-numerical-and-release-contracts) | Shared across M4–M8, with release compatibility in M7.4 and stabilization in M8.1. |
| [2 Geometry for track, junctions and bounded sweeps](EngineeringGapAnalysis.md#2-geometry-for-track-junctions-and-bounded-sweeps) | M4.3/M4.5, M5.2 and M7.1/M7.3. |
| [3 Force-vector authoring, closure and preview](EngineeringGapAnalysis.md#3-force-vector-authoring-closure-and-preview) | M5.2, M6.2 and M7.1/M7.2. |
| [4 Route-aware simulation, devices and operations](EngineeringGapAnalysis.md#4-route-aware-simulation-devices-and-operations) | M4.5, M5.3 and M7.1–M7.3. |
| [5 Representative stationary-rail train contact](EngineeringGapAnalysis.md#5-representative-stationary-rail-train-contact) | M4.1–M4.4 and M7.2/M7.3, with performance in M6 after qualification. |
| [6 Advanced vehicle mechanisms, actuation and moving contact](EngineeringGapAnalysis.md#6-advanced-vehicle-mechanisms-actuation-and-moving-contact) | M4.6–M4.8 with model approvals and validated inputs. |
| [7 Continuous clearance and envelope composition](EngineeringGapAnalysis.md#7-continuous-clearance-and-envelope-composition) | M7.1/M7.3, with geometry and accepted-motion prerequisites in M4/M5. |
| [8 Accepted engineering records and interoperability](EngineeringGapAnalysis.md#8-accepted-engineering-records-and-interoperability) | M5.4–M5.5 and M7.1. |
| [9 Measured CPU performance and scalability](EngineeringGapAnalysis.md#9-measured-cpu-performance-and-scalability) | M6 and candidate workload evidence in M7.4. |
| [10 Structural loads and dynamics](EngineeringGapAnalysis.md#10-structural-loads-and-dynamics) | M7.3 for the supported static scope. The approved beam reference and later moving-load, modal and flexible coupling sequence retain their separate gates. |
| [11 Optional CAD and terrain geometry](EngineeringGapAnalysis.md#11-optional-cad-and-terrain-geometry) | Conditional extension of M5.2 with its own use case, dependency and evidence review. |
| [12 Consumer boundaries and optional compute](EngineeringGapAnalysis.md#12-consumer-boundaries-and-optional-compute) | M5.5 and M6.4. |

## Retained engineering execution requirements

Authorize substantial milestones with their approved phase scope, public contracts and engineering methods. Proceed through the approved phases as prerequisites clear, using local checkpoints for meaningful evidence and rollback points. Continue independent approved phases when one phase blocks. Use the permanent SDK checkout and the project branch prefixes in `AGENTS.md`. Record inputs and hashes, fixture/model and tolerances, candidate and reference versions, tests, accepted coverage, work limits and unresolved evidence so the next phase can resume from the recorded result. [Repository instructions](../AGENTS.md)

When contact work resumes, retain the two original 1 ms publication gates and the independent B1–B2.1 evidence. Bind each new geometry build to its own equation captures before applying proof claims. The Level A/B route, placement and wheel slices supply the restricted M5 workflow. M6 uses stable, representative workloads as they become available. M7 holds the exact candidate to the mandatory engineering and distribution gates. M8 stabilizes the supported scope after Beta.

Run finite, documented computational budgets with reproducible intermediate checkpoints. Stop at unsupported assumptions, a proposed physical law, tolerance, fixture or breaking API change, or an unresolved verification failure that blocks the phase. Preserve the accepted prefix and report the failed condition, achieved bound, work spent and decision needed. Retry a failed method only when new evidence or a materially different method addresses the failure. Resume from the saved evidence once the gate is resolved. [Engineering approval boundaries](EngineeringGapAnalysis.md#decisions-and-approval-boundaries)
