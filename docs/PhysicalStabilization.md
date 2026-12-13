# Physical stabilization and contact qualification

Local branch `development/physics-stabilization` starts at clean `611fd6c`. The [audit](QuantumDynamixLib-Independent-Engineering-Audit-2026-12-12.md) and [M4 evidence](M4PhysicsVehicleMechanics.md) describe the prior behavior. The [roadmap](DevelopmentRoadmap.md) retains the acceptance gates.

## Rotating pairs

**H2 corrected for the analytical fixtures.** The [rigid step](../QuantumDynamix.Physics/ContactMultibodyIntegrator.cs) uses the existing acceleration bias on every bilateral row. Differentiating the constraint gives `J a = −J̇ v`. The first-order target becomes `J v⁺ = −C/h − h J̇ v`. The position stabilization term remains. Its force contribution can scale as initial assembly error divided by h². Endpoint pose projection and velocity restoration remain separate numerical corrections.

Two unit masses with unit inertias rotate at 1 rad/s about their midpoint. Each requires 1 N inward. With the lower center supported, its initial vertical acceleration vanishes and the upper acceleration is −2 m/s². Summing gives N = 2 × 9.81 − 2 = 17.62 N. The joint acts downward on the lower body with 7.81 N. Initial total power is zero. The discrete velocity kick adds h² J free or 2h² J supported in these SI fixtures. The [regression](../QuantumDynamix.Tests/WheelRailContactTests.cs) checks this term plus projection energy, linear momentum with external impulses, angular momentum about the initial lower center, both raw and accepted vertical velocities and lower center height.

| h (ms) | Prior free joint (N) | Prior support (N) | Corrected free joint (N) | Corrected support (N) | Accepted lower acceleration, free / supported (m/s²) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | −1.11e−10 | 19.620000000 | 0.99999999989 | 17.61999999978 | 1.000000417 / 6.67e−7 |
| 0.5 | −4.44e−10 | 19.619999999 | 0.99999999956 | 17.61999999911 | 1.000000104 / 1.66e−7 |
| 0.25 | −1.78e−9 | 19.619999996 | 0.99999999822 | 17.61999999645 | 1.000000026 / 3.99e−8 |
| 0.125 | −7.11e−9 | 19.619999986 | 0.99999999289 | 17.61999998579 | 1.000000007 / 3.31e−9 |

The baseline failed before the production edit. At 1 ms its supported gap grew by about 5e−7 m. Corrected supported gaps stay within 2.78e−17 m. Maximum projection changes across the corrected rows were 1.60e−20 kg·m/s, 1.00e−6 kg·m²/s and 1.26e−13 J in magnitude. Acceleration converges under refinement. The initial physical forces already match to the assembly roundoff floor, with increasing cancellation at smaller h. These single-step tests do not qualify long-duration loads or calibrated compliance.

## Frozen contact

**H3 passes the primary entrance gate only.** Strict comparison proves feasibility and excludes inactive rows. The finite basis calculation retains original row errors through dual mass tail norms. For each comparison coordinate, momentum is bounded by the inverse Gram test direction, the full motion radius and the support of the original normal and coupled tangent disk tails. The [paired contraction](../QuantumDynamix.Physics/ExactCoulombPairs.cs) groups equal comparison lateral rows, verifies equal half-difference normal rows and inverts the proposed change of basis exactly. Wheel names, dimensions and archived answers never enter production.

Write A,D for outer mean normal coordinates, B,C for inner means and R,S for the two rolls. The supplied comparison rows must satisfy C = B + r(D−A) and Lc = Lb + r(Ld−La) + uR + vS with r positive. The coefficients come from the rows. Work conjugacy transforms the momentum enclosure by the inverse transpose. It bounds P_A − rP_C, P_D + rP_C and P_B + P_C. Twice |f_C| is bounded by μ(P_B+P_C) + |f_B+f_C|. This bounds both outer lateral impulses and both roll differences. Positive outer loads, positive combined inner load and loads on both sides of each body are required. Each roll lies between original slack thresholds. Loaded axles attain their feasibility floor, and at least one inner axle attains its floor.

Outside an axle zero-slip band the lateral signs agree. Saturation requires at least μ times the load less the sum of longitudinal magnitudes. Strict contradictions confine the outer slips and the shared inner coordinate. Two longitudinal sweeps intersect zero-force/zero-slip hulls. All intervals include original row tails. Failed applicability supplies no tighter bound. The [observable projection](../QuantumDynamix.Physics/ExactCoulombComparisonRefinement.cs) retains its original center, so the impulse radius can exceed the independently recentered B2.1 radius.

**M5** pins both [current equation hashes](M4S1Geometry.md#downstream-evidence), verifies archive bytes and mass blocks on replay and passes numerical velocity and row impulses into diagnostic recovery. Current 1 ms tests require bounded motion, rounded diameters within limits and unresolved reaction attribution. Neither uniqueness nor a per-wheel load split follows from containment.

**M6** uses a common publication gate for working sets, sliding and comparison. Component rounding error must fit one quarter of tolerance. Twice the vector radius including Euclidean rounding must fit the tolerance, including the outward reported radius. Sliding encloses the global hull around the witness midpoint using exact binary64 endpoint ratios. A half-tolerance vector bound implies the former three-component L1 tolerance by Cauchy–Schwarz. Tests straddle the common component and diameter thresholds and combine three rounding errors. Existing working-set, coupled sliding, redundant reaction, distinct-motion and exhaustion tests exercise the callers. The near-boundary cases target the common gate directly.

### Results and cost

The 5,000,000-unit cap applies independently to each frozen problem. Reported radii below are rounded upward for display. The angular and impulse diameter limits are both 1e−10 in their respective units. The linear velocity diameter limit is 1e−8 m/s.

| Payload | ms | Work | m/s | rad/s | N·s | Time ms | Allocated MB | GC 0/1/2 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Symmetric | 1 | 3,874,986 | 2.700e−12 | 3.477e−11 | 1.160e−11 | 5102 | 641 | 38/4/2 |
| Symmetric | 0.5 | 3,874,986 | 2.632e−12 | 3.383e−11 | 1.139e−11 | 4635 | 641 | 37/0/0 |
| Symmetric | 0.25 | 3,874,986 | 2.599e−12 | 3.336e−11 | 1.132e−11 | 4513 | 641 | 39/5/2 |
| Eccentric | 1 | 3,906,546 | 2.649e−12 | 3.458e−11 | 1.151e−11 | 6155 | 831 | 48/2/0 |
| Eccentric | 0.5 | 3,906,546 | 2.605e−12 | 3.395e−11 | 1.135e−11 | 6433 | 831 | 49/1/1 |
| Eccentric | 0.25 | 3,906,704 | 2.583e−12 | 3.362e−11 | 1.130e−11 | 6519 | 831 | 49/3/1 |

Release sweep process peak reached 124.00 MB. The original binaries' saved equations replayed through production recovery with the same reported 1 ms radii as the fresh geometry. The independent Python checks passed 4 formulation and 7 verification tests. Both archive and fresh pairs passed all three research gates with 495 bases per input. The fresh twice-rounded impulse radii were 1.851175e−12 and 1.850950e−12 N·s. Historical files and manifests were read only.

The [managed refinement](ManagedPerformanceRefinement.md) motivated measuring the actual verification stages. Before reordering, the Release symmetric/eccentric elimination allocated 975/1042 MB and velocity bounds allocated 754/1013 MB. Reversing only the exact bilateral elimination order places bearings before couplers and reduces fill in this assembly. The original row numbering, exact checks and charge per operation are preserved. Prior 1 ms work was 4,204,553/4,246,481 with 2267/2669 MB allocated. Both variants admitted the same equations and produced identical reported radii. The timings are single observations with concurrent host activity. No speedup distribution is claimed.

Stage observations for the reordered 1 ms Release recovery use the same mathematical work as the table above. Assembly includes the geometry query and numerical candidate solve. The separate geometry probe is independent of that timing. The reduced straight event call took 0.0184 ms and allocated 2024 bytes in one run.

| Stage | Symmetric ms / MB | Eccentric ms / MB |
| --- | ---: | ---: |
| Geometry query | 7.9 / 0.214 | 7.8 / 0.214 |
| Assembly including candidate | 26.3 / 4.71 | 17.7 / 5.11 |
| Exact bilateral elimination | 904 / 163 | 1030 / 178 |
| Working sets and sliding | 1262 / 156 | 1541 / 191 |
| Strict comparison and reduced Gram | 293 / 39 | 361 / 49 |
| Comparison bases | 185 / 21 | 183 / 21 |
| Velocity bounds | 1727 / 237 | 2860 / 363 |
| Impulse contraction | 168 / 19 | 192 / 21 |

### Shared bogies

The initial shared attempts exhausted the budget during sliding recovery. The certificate now prioritizes comparison when the combined charge for a full sliding response and all projected angular solves would exceed remaining work. The bounded workspace admits 36 original comparison rows. The same 495-basis ceiling and full-rank checks apply. When the projected angular solves alone cannot fit, the square root of the trace of the full inverse inertia block bounds the angular dual norm. Restricting to the bilateral nullspace cannot increase this norm. This costs sharpness but retains all directions. A reduced 12-contact redundant test checks containment with a known resultant.

Both 41-body, 1 ms systems prove feasibility, exclude 24 of 36 contacts and complete 220 comparison bases for the surviving 12 contacts. Both refuse production admission. Bounds below precede publication rounding.

| Payload | Comparison work | Linear m/s | Angular rad/s | Linear impulse N·s | Total work | ms / MB / GC |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Symmetric | 4,707,404 | 6.605e−12 | 1.855e−10 | 8.339e−10 | 4,999,991 | 19743 / 1608 / 95,5,2 |
| Eccentric | 4,976,954 | 2.028e−3 | 6.018e−2 | 0.2734 | 4,999,999 | 10324 / 1123 / 66,5,2 |

The symmetric angular and impulse diameters exceed the gates. All three eccentric diameters exceed them. Peak process working set reached 124.00 MB. Remaining working-set recovery needed 25 units with 9 left and 2 with 1 left, respectively. Neither state nor impulse was returned. A stronger multi-bogie bound and, especially for eccentric motion, a better feasible comparison center remain open. These refusals do not prove nonuniqueness. No smaller shared steps or dynamic bogie runs were admitted.

## Continuous coverage

**H4 remains open.** The [straight-flight kernel](../QuantumDynamix.Physics/StraightContactCoverage.cs) requires a supplied exhaustive set of fixed-normal branches, each with one interior radial witness, affine station and constant normal acceleration. Chart restrictions share material identity by construction. One chart must contain the entire station enclosure in its interior. The lowest eligible chart ID owns the branch. Interval evaluation of g₀ + t(v₀ + at/2) over the full horizon can prove exclusion. On closing limbs two directed bisections bound the earliest and latest possible crossing. A convex gap can close and reopen between clear endpoints. The vertex bounds the first descending search. Tangency uncertainty, missing ownership, duplicate identities, budget exhaustion and ambiguous event order refuse the entire batch.

Only identical exact gap histories or proven common zero-time changes can establish simultaneous events. Releases precede engagements within a batch, followed by wheel, rail and material order. Subsequent motion requires a new physical solve. [Analytical tests](../QuantumDynamix.Tests/StraightContactCoverageTests.cs) cover 2 and 3 mm gaps at each nominal step, uncertain geometry and acceleration, overlap and ambiguous order. The reduced physical impact uses the analytical arrival state and compares normal impulse, work, accepted position and projection separately. The independent [whole-train flight](../QuantumDynamix.Tests/LevelCReference/ReferenceCoulombTests.cs) checks both 3 mm transfers.

The general wheel query still supplies local candidates. It cannot establish a global time-dependent enclosure of all stationary tread/rail witnesses, including chart boundaries, branch birth and loss, and accumulated pose and frame error. The reduced kernel cannot infer those prerequisites from point samples. No certified transition from a bounded frozen velocity set to a continuously enclosed curved pose has been established. Accordingly no short curved window or complete 36 m run was attempted. Accepted representative duration is **0 s** for each of the six primary traces. Only initialization and frozen results are available. No trajectory comparison, event count or physical load history is inferred. Retain the [independent refinement and quarter-budget gates](BetaLevelCVerification.md#comparison-quantities-frozen-for-the-curved-course-fixture) including 0.125 and 0.0625 ms reference steps and further refinement as required.

## Regression, compatibility and handoff

Implementation checkpoints are `0bfba67` (H2), `d059c93` (paired proof and publication), `d8ff0a4` (elimination and shared bounds) and `05e13a6` (reduced events). Local evidence is under `artifacts/stabilization`. The Release pair uses .NET SDK 10.0.404. SHA-256 hashes are `06072C5E251274604CCC8BFEDE8E80BE848DBB5FF3A81C048BAD835A614B7B80` for QuantumDynamixLib and `E8EEDCEB591A75BC1910891F73A4C4B584156EA3D40EF718AE294695AD71A7EE` for Mathematics.

Full Debug and Release passed 868/868 each with zero skips. Release included the extended sweep and archive replay. Both configurations produced byte-identical capture pairs. Precompiled Alpha 2 passed 624/624 and Alpha 3 passed 724/724. See the local DebugComplete and ReleaseComplete logs and TRX files, with consumer evidence under `complete`.

The full Debug and Release runs use `dotnet test QuantumDynamixLib.sln -c Debug --no-restore -p:GenerateDocumentationFile=true -p:NoWarn=1591` and its Release counterpart. Use separate fresh checkout-local directories per configuration for `QD_B2_POSE_DIRECTORY` and `QD_FROZEN_DIAGNOSTIC_DIRECTORY` (both variables point to the same directory within one configuration). Set `QD_B2_ARCHIVE` to the absolute path of `artifacts/beta-gates/entrance-final` and `QD_ENTRANCE_SWEEP=1` for the extended Release run. Keep the archive directory separate from both output directories. The independent [fresh replay](M4S1Geometry.md#downstream-evidence) uses the matching pose and equation files. The [archive verification](B2FrozenEntranceContactVerification.md#work-limit-and-replay) checks the historical manifest.

The sorted inventory matches the retained M4.S.2 inventory exactly, 7,333 entries. Alpha 1/2/3 retain 2,642/4,003/6,256 entries. DLL-only BetaQualification smoke passed. The precompiled Alpha 1 example and all three Alpha 2 examples match. The strict Alpha 1 geometry gate remains failed. Six of ten accumulated checksums differ by one binary64 spacing from the original and all ten match M4.S.2. No historical expected output, geometry correction or acceptance rule changed. [Inherited exception](M4S2Reliability.md#evidence)

**Recommended M4.S.6 scope.** Profile matched release workloads and latency distributions for the residual angular solves, exact elimination and interval searches, keep failed cases in the coverage denominator, check cancellation and scratch lifetimes, and complete the documented XML and DLL qualification work. Keep the unresolved shared and curved physical gates in M4.S.4–5.
