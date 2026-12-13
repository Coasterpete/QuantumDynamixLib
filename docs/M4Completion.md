# M4 completion report

13 December 2026 · Local branch `development/physics-stabilization` · Baseline `c658f0e` · Tested SDK source `8cdba0d`

**M4 remains unqualified.** Both primary and shared-bogie payloads now return bounded frozen motion and a bounded whole-system linear impulse at 1, 0.5 and 0.25 ms. The extended sweep disagrees with a retained static-weight assertion for the freely rolling eccentric chassis. The strict Alpha 1 geometry gate also fails. Accepted representative trajectory duration remains **0 s for each of the six primary runs**. The [M5 handoff](M5EngineeringHandoff.md) limits independent consumer work to supported Level A/B behavior.

## Physical and numerical results

The [prior evidence](PhysicalStabilization.md) covers the joint acceleration bias, analytical 1 N free joint and 17.62 N support, projection balance, primary entrance, and straight transfer. Retained regressions exercise those cases and the [geometry](M4S1Geometry.md) and [reliability](M4S2Reliability.md) corrections. No physical law, friction coefficient, time step, proof limit or accepted tolerance changed.

The [entrance tests](../QuantumDynamix.Tests/BetaContactEntranceTests.cs) use stationary rails, 4 m/s initial travel, gravity 9.81 m/s², friction coefficient 0.20 and local geometry tolerance 1e−10 m. The 41-body shared train has 192 bilateral rows and 36 wheel contacts. Strict comparison excludes 24. The remaining 12 contacts give 36 original normal and tangent rows, 27 comparison coordinates and 220 candidate bases. The previous [refusals](PhysicalStabilization.md#shared-bogies) exhausted the 5,000,000-unit allowance. Each new solve retains that cap, the 495-basis ceiling and the 8,192-bit rational limit.

Shared results below are outward display bounds for **radii**, including publication rounding. Twice the respective radius must fit 1e−8 m/s, 1e−10 rad/s and 1e−10 N·s. No individual contact or joint reaction split was identified.

| Payload | ms | Work | Linear m/s | Angular rad/s | Impulse N·s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Symmetric | 1 | 2,594,206 | 1.976e−13 | 5.839e−12 | 9.515e−12 |
| Symmetric | 0.5 | 2,594,206 | 1.111e−13 | 7.467e−12 | 1.668e−11 |
| Symmetric | 0.25 | 2,594,206 | 7.929e−14 | 1.317e−11 | 3.218e−11 |
| Eccentric | 1 | 2,599,388 | 2.335e−13 | 6.956e−12 | 9.541e−12 |
| Eccentric | 0.5 | 2,599,636 | 1.285e−13 | 7.664e−12 | 1.669e−11 |
| Eccentric | 0.25 | 2,600,132 | 8.902e−14 | 1.328e−11 | 3.219e−11 |

### Why the extended sweep is red

The original conditional check in `MeasureAdditionalEntrances` expects (0, 0, 21.85668) N·s at 1 ms. Before admission it only tested refusal. The new certificate reports approximately (−2.319e−11, −0.178716831684, 21.813166336780) N·s. Its Y component fails the existing 1e−7 N·s test. That assertion remains active and unchanged.

The two spherical pins allow rotation about their joining line. For the first car, the pin-axis inertia is 100 + 460 × 0.25² + 300 × 0.4² = 176.75 kg·m². The transverse mass moment is 28 kg·m. Gravity therefore gives Δω = −28 × 9.81 × h / 176.75 rad/s. Multiplying the COM velocity increment Δω × r by mass adds (0, 115 Δω, 28 Δω) N·s to the static support impulse. The independent `SharedBogieFreeRollBalancesMomentum` check derives these values from fixture dimensions, verifies chassis rotation and all body linear velocities, and passes at all three steps. It checks the analytical idealization at the existing comparison scale. It cannot independently validate every last bit of the original-row certificate. Changing the historical expected vector requires an explicit decision. Adding a roll lock would change the model.

### Proof and implementation trace

- [Frozen algebra](../QuantumDynamix.Physics/ExactCoulombCertificate.cs) retains binary64 inputs as exact rationals. The factor and projected response columns now store nonzero indices per frozen problem. Setup scans and visited arithmetic are charged. For A = L D Lᵀ, angular projection uses (L⁻¹R)ᵀ D⁻¹ (L⁻¹R). This removes backward solves while keeping the full symmetric block. The conservative trace fallback remains available.
- [Strict comparison](../QuantumDynamix.Physics/ExactCoulombComparison.cs) establishes feasibility and inactivity. [Basis refinement](../QuantumDynamix.Physics/ExactCoulombComparisonRefinement.cs) keeps the original row tails and seed defect. [Carrier contraction](../QuantumDynamix.Physics/ExactCoulombPairs.cs) verifies equal lateral rows, equal roll half-differences and exact invertibility of six axle means, three rolls, six lateral and twelve longitudinal coordinates. No wheel names select a proof. Dual impulses transform by inverse transpose.
- Positive axle totals and a roll difference strictly below total load force support on both sides. Complementarity traps roll between the two zero-slack thresholds. Outside the common lateral zero band, disk saturation would exceed the available lateral force. At least one wheel has at least half the axle load P. If longitudinal force is below μP/4 on both, the more loaded wheel has longitudinal slip magnitude at most its lateral slip magnitude, including sticking. Retain the union of both assignments when bounding the total. This tightened the symmetric 0.25 ms impulse radius from 6.431e−11 to 3.218e−11 N·s or less.
- For the shared projection, the selected span uses the contracted coordinate box. Its orthogonal complement is bounded by the seed residual and original force tails. Centres are shifted to interval midpoints with outward deviations. The published centre need not itself be an admissible witness. If the carrier structure cannot be proved, no carrier contraction is used.
- Working-set, sliding and comparison paths share `TryPublish`. Each component must round within one quarter of tolerance. The vector radius includes the Euclidean rounding error. Twice the outward reported radius must fit the exact tolerance. A [new regression](../QuantumDynamix.Tests/ContactPublicationTests.cs) first reproduced acceptance of a four-spacing diameter against a three-spacing subnormal budget. The fix stages three doubles on the stack and copies only after all checks pass. [Boundary and contact cases](../QuantumDynamix.Tests/WheelRailContactTests.cs) exercise the shared gate, coupled friction, redundancy and exhaustion. Boundary straddles target the common implementation directly.

## Continuous coverage and vehicle envelope

[Curved coverage](../QuantumDynamix.Physics/CircularContactCoverage.cs) handles in-plane affine centre flight outside a stationary circular tube with a perpendicular axle, crown radius no greater than equatorial radius, and declared material sectors. In that domain the equatorial radial witness attains the global minimum. With D equal to bend plus tube plus wheel radius, the gap has the sign of |p + vt|² − D². Divide the polynomial rate at the root by 2D to recover m/s. Outward position and velocity boxes propagate into coefficients and sector ownership. The [shared quadratic search](../QuantumDynamix.Physics/StraightContactCoverage.cs) isolates the first descending zero, including a hidden crossing between clear endpoints. A common interior sector owns each material branch. Simultaneous release precedes engagement. Ambiguous order, tangency, missing coverage or exhausted work refuse the batch.

[Analytical chord tests](../QuantumDynamix.Tests/CircularContactCoverageTests.cs) compare independent arrival times and rates, uncertainty, overlap and refusal. These internal kernels require exhaustive supplied branches. The representative [course](../QuantumDynamix.Tests/LevelCReference/ReferenceCourse.cs) has changing yaw, grade and bank over stations 10–28 m. Its rotating finite treads and swept sections cannot use the radial reduction. A frozen velocity enclosure does not enclose moving stationary surface roots, trim crossings, branch birth or loss, and accumulated attitude, transport and projection errors through an event. Local queries and the reference frame integration supply no such proof. No short representative window or 36 m trace was accepted or compared. Keep the [quarter-budget and refinement requirements](BetaLevelCVerification.md#comparison-quantities-frozen-for-the-curved-course-fixture), including 0.125 and 0.0625 ms initial reference steps. No representative load history, event count or performance envelope follows.

[Two-pin fitting](../QuantumDynamix.Vehicles/KinematicHingePlacement.cs) reduces two already placed spherical anchors to one remaining roll. It validates chord length, directed attachment frames and both world pivots. [Tests](../QuantumDynamix.Tests/KinematicMechanicsTests.cs) cover adjacent cars sharing a pin, independent roll, cancellation, coincident pins and incompatible spacing. Existing route placement and per-wheel travel remain restricted to admitted routes and authored engagement. Solving unknown bogies and cars together in general loops, arbitrary multiaxis assemblies, moving docks and physical engagement changes remain outside this result. [Calibrated compliance, suspension and traction](M4PhysicsVehicleMechanics.md#conditional-physical-models) still need measured inputs and held-out validation.

## Matched Release measurements

Windows x64, SDK 10.0.404, runtime 10.0.15. The retained baseline DLL hashes match [c658f0e](PhysicalStabilization.md#regression-compatibility-and-handoff). Used the [managed workload commands](ManagedPerformanceRefinement.md#measurement-setup) with affinity mask 1, articulated contact mask 4. Cold calls are excluded from the table. Primary certificates used mask 16, three fresh test hosts per pair in baseline/candidate/candidate/baseline/baseline/candidate order. Each host ran symmetric then eccentric. Times are median / nearest-rank p95 in ms. Bytes are median allocated per operation, process-wide for FVD and caller-thread for certificate and kinematics. Small samples and concurrent host work limit latency conclusions.

| Workload | n | Baseline ms | Candidate ms | Baseline → candidate bytes |
| --- | ---: | ---: | ---: | ---: |
| Primary symmetric 1 ms | 3 | 6992 / 7032 | 5086 / 5114 | 640,906,648 → 460,123,720 |
| Primary eccentric 1 ms | 3 | 6706 / 6884 | 5750 / 5836 | 830,926,840 → 527,076,816 |
| 384 hinge fits | 30 | 2.742 / 4.480 | 2.059 / 3.375 | 6,019,888 → 4,678,080 |
| 384 directed poses, kinematics | 30 | 12.429 / 23.365 | 12.361 / 14.434 | 132,096 → 132,096 |
| 384 wheel samples | 30 | 108.231 / 112.029 | 107.450 / 118.942 | 38,664 → 38,664 |
| Single curve jets, five lengths | 60 | 1.228 / 1.386 | 1.131 / 1.480 | 0 → 0 |
| Full track, five lengths | 60 | 65.148 / 154.156 | 64.046 / 158.376 | 26,792,160 → 26,792,160 |
| Eight-chassis pull, 20 steps | 2 | 502.244 / 507.377 | 526.730 / 527.136 | 72,331,168 → 72,139,168 |
| Distance fit including consumption | 7 | 419.846 / 1312.523 | 426.444 / 1138.045 | 44,831,448 → 40,321,656 |
| Time fit including consumption | 7 | 420.640 / 1271.603 | 405.307 / 1134.146 | 44,829,984 → 40,325,984 |

All 2,272 paired non-cold CSV rows agreed after removing timing, memory, allocation and GC fields, including recorded status, work, coverage and numerical outputs where present. This includes vehicle, kinematics, spline, track, structure, articulated contact, batch, managed solvers, both fit domains and both previews. All 600 warm preview windows completed with zero failed queries. Candidate consumer p95 for windows starting at 0/300/500 m was 106.869/36.349/45.031 ms for distance and 103.593/31.035/43.631 ms for time. Both initial windows missed 50 ms. The first distance cold call took 149.564 ms. The varied Level A p95 rose from 58.723 to 92.574 ms. No uniform speedup or real-time guarantee is claimed.

- Primary work fell from 3,874,986/3,906,546 to 2,411,072/2,426,876 at 1 ms with identical published radii. GC 0/1/2 fell from 37/2/1 to 26/2/1 and 48/1/0 to 30/1/0. Maximum observed primary process peak went from 108.37 to 106.64 MB. Velocity enclosure alone allocated 55.86/59.56 MB versus the earlier 237/363 MB. Bilateral elimination still allocated 163/178 MB. The shared 1 ms solves allocated 846/1,128 MB, with GC 51/5/2 and 68/7/4. Their previous refusals are excluded from timing improvement claims.
- Baseline scoped probes measured 16,800 identifier resolutions at 3.114 ms and 1,612,800 bytes. [Ordinal indexes](../QuantumDynamix.Physics/WheelRailDefinitions.cs) replace repeated searches with storage owned by the immutable binding. The [Jacobian path](../QuantumDynamix.Mathematics/NonlinearOptimizerEvaluation.cs) took 2.786 ms and 918,696 bytes over 7,974 calls. A solve-local workspace clears finite-difference columns before reuse. [QR](../QuantumDynamix.Mathematics/ConstrainedLeastSquares.cs) scans columns directly and overwrites only private temporary matrices. The 384 fits retained 3,134 evaluations and 4.879e−9 rad or smaller error. GC changed from 11/1/0 to 8/1/0. Kinematics peak was 51.43 → 51.53 MB. Distance fit GC was 19/13/12 → 17/12/11 with candidate peak 126.98 MB.
- Largest-error selection cost 0.400 ms over 9,151 instrumented track selections with zero allocation. Retained the scan and its deterministic tie behavior. Probe timings include instrumentation overhead.

## SDK boundaries and qualification

Track owns stationing, rail sections and authored device effort. [Device laws](../QuantumDynamix.Track/TrackDeviceForceLaws.cs) reuse physical curve evaluation. Physics consumes stationary rail geometry and owns witness search, constraints, reactions and numerical corrections. Both reside in QuantumDynamixLib. The separate Mathematics assembly supplies shared quadrature, optimization and interval kernels. The existing Math.Functions and timeline wrappers preserve public type and sided evaluation contracts. No new dependency, assembly split, unsafe path or public API was added.

The unsuppressed Release SDK rebuild with warnings as errors passed. The original 878 CS1591 diagnostics were addressed in 56 source files, including positional record parameters and enum members. Both XML files parse, with 2,562 distinct engineering member entries and 196 Mathematics entries. XML generation on the full solution also emits missing-comment warnings in the test project. XML coverage does not certify the completeness of every engineering explanation.

| Check | Observed result |
| --- | --- |
| Debug and ordinary Release | 875/875 each, zero skips |
| Release with archive replay and extended sweep | 874/875, zero skips. Sole failure is the retained eccentric static expectation above |
| Independent Python | Formulation 4/4, verification 7/7. Both archived and both byte-matched fresh primary captures passed all three checks at 495 bases each. One-basis runs exhausted work and failed closed |
| Precompiled tests and examples | Alpha 2 624/624, Alpha 3 724/724. Alpha 1 consumer and all three Alpha 2 examples matched |
| Reflected API and dependencies | Zero differences against the 7,333-entry stabilization inventory. All Alpha 1/2/3 entries retained (2,642/4,003/6,256). Both manifests passed the existing local Mathematics version rule |
| Staged DLL consumer | Public FVD, loads, clock, records, directed geometry, frictionless step and frozen certificate smoke passed |

**Alpha 1 remains red.** The unchanged legacy tool runs each length twice. At 500, 1000 and 3000 m the 4,096-sample checksum differs by one binary64 spacing. Both runs at 2000 and 5000 m match. All ten agree with the M4 baseline. In three checkout-local diagnostic builds of [SplineCurves](../QuantumDynamix.Splines/Curves/SplineCurves.cs), replacing only pivot-relative position accumulation with absolute accumulation restored all ten. Replacing only derivative accumulation left six differences. Replacing both restored all ten. This isolates rounding of the position sum for these inputs. No diagnostic binary is in the candidate. Keep the translation and extreme-weight fixes, expected fingerprints and strict comparator unchanged pending a compatibility decision.

### Reproduction and retained evidence

Local evidence is under `artifacts/m4finish`. Use `base/sdk` and `final/candidate/sdk` for the matched pairs, `profile` for scoped probes, `ablate10`, `ablate01`, `ablate11` for the diagnostic variants and `final` for TRX files, staged consumers, captures and API inventory. The [physical replay procedure](PhysicalStabilization.md#regression-compatibility-and-handoff) applies with new empty capture paths and documentation enabled without suppression for SDK qualification. Set QD_ENTRANCE_SWEEP=1 only for the extended run. Use the [independent replay](B2FrozenEntranceContactVerification.md#work-limit-and-replay), [fresh capture check](M4S1Geometry.md#downstream-evidence) and [compatibility commands](M4S2Reliability.md#reproduction-in-the-permanent-checkout).

The fresh primary capture SHA-256 values are `623740d463fd2bb347182c5c0b592d7dc21f139243457d46df676c8ab41af796` symmetric and `ee3802092d9ccff62fc966816a5a0f9b2d3731a1e764b16dd8774bae68c01c76` eccentric. Debug and Release equations and pose files match byte for byte. The unchanged [pose tests](../QuantumDynamix.Tests/LevelCReference/FrozenEntrancePoseTests.cs) bind the original equation digests. The Python impulse diameters for the fresh primary pair were 1.851175e−12 and 1.850950e−12 N·s or less. Python does not independently certify the shared systems.

| Staged file | SHA-256 |
| --- | --- |
| QuantumDynamixLib.dll | `a2f7f459e8ea85ca70fa96ebc9e0ca5b79e343eee2b205a8af5ceedd196e5ef2` |
| QuantumDynamixLib.xml | `67c604d16043440d1189c3690b4663de957e3e9fa6334bccc2bb906b30baf7bc` |
| QuantumDynamix.Mathematics.dll | `3ebd25c69d93c1addf69c7b92a399226977bb15ba7da18c9003129f10d930af4` |
| QuantumDynamix.Mathematics.xml | `a4b60e9b5d2682f133861ac2aee21a37eb9bd0745a8274c6e818412e3b1a0cfb` |

DLL hashes were checked across the Release tests, benchmark runners, primary replay and precompiled test stages. No publication, tag, push or merge was performed.
