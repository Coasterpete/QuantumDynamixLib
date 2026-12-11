# B2 frozen entrance contact verification

B2 covers the two saved 1 ms, 24-wheel production entrance problems. It independently verifies that every admissible frozen velocity lies within the existing linear and angular velocity limits after binary64 rounding. The whole-train linear impulse enclosure is about five times wider than the impulse admission limit after doubling the rounded radius. The SDK replay returns `UnresolvedMotion` for both payloads. [Archived inputs and hashes](BetaCheckpoint.md#retained-evidence) · [Existing publication path](../QuantumDynamix.Physics/ExactCoulombCertificate.cs)

## Bounds and frozen gates

Radii below enclose every admissible solution about the exact B1 comparison center or its associated momentum observable. Displayed radius upper bounds are rounded outward. The B2 tool explicitly evaluates the error of the nearest binary64 center and conservatively compares twice the radius including that error with each frozen setting.

| Observable | B1 symmetric | B2 symmetric | B1 eccentric | B2 eccentric |
| --- | ---: | ---: | ---: | ---: |
| Mass-metric velocity radius, √kg·m/s | 7.31e-7 | 7.07e-12 | 8.41e-7 | 7.06e-12 |
| Max body linear velocity radius, m/s | 3.27e-7 | 5.49e-13 | 3.76e-7 | 5.61e-13 |
| Max body angular velocity radius, rad/s | 6.37e-6 | 3.38e-11 | 7.33e-6 | 3.37e-11 |
| Whole-train linear impulse radius, N·s | 3.03e-5 | 2.65e-10 | 3.48e-5 | 2.64e-10 |
| Whole-train angular impulse radius, N·m·s | — | 7.37e-10 | — | 7.25e-10 |

| Frozen gate | Symmetric twice-rounded upper bound | Eccentric twice-rounded upper bound | Independent result |
| --- | ---: | ---: | --- |
| Linear velocity ≤ 1e-8 m/s | 1.10e-12 | 1.13e-12 | Pass for both |
| Angular velocity ≤ 1e-10 rad/s | 6.75e-11 | 6.74e-11 | Pass for both |
| Linear impulse ≤ 1e-10 N·s | 5.29e-10 | 5.28e-10 | Unresolved for both |

The separate quarter-tolerance rounding comparisons pass. The maximum per-body linear rounding errors are below 3.78e-16 m/s. Angular rounding errors are below 6.38e-32 rad/s. Whole-train linear impulse center rounding errors are below 1.41e-15 N·s. The angular resultant is verification evidence about a declared datum. The frozen SDK impulse publication gate applies to linear impulse, and the course-level common-datum angular comparison uses its separate N·m·s budget. [B1 baseline](B1ContactFormulationResearch.md#2-independent-exact-entrance-results) · [Course acceptance quantities](BetaLevelCVerification.md#comparison-quantities-frozen-for-the-curved-course-fixture)

Both linear impulse centers have vertical component about 16.79472000010 N·s and horizontal components below 4.15e-13 N·s in magnitude. The common world datum is (2.5, 0, 0) m in both payloads. In world XYZ the angular impulse centers are approximately (0, −30.23049600018, 0) N·m·s for the symmetric and (0.27468000001, −30.23049600018, 0) N·m·s for the eccentric case. The certified angular radii include the difference between geometric contact moments and the adjusted virtual-rotation calculation. The vector error for that mapping is below 7.71e-15 N·m·s in both cases.

## Exact comparison and original equation checks

The proof begins with B1's strict comparison and existence result. Each original archive must match the retained SHA-256 before use. The exact constrained comparison center is the same as in B1. Both strict margins exceed 0.00781249 m/s, the normal impulse sum is below 17.01331 N·s, and each original guide and upstop has slack above 1.9999996 m/s throughout the B1 ball. Each of those contacts has zero normal and tangential impulse by the original complementarity and disk conditions. The other eight contacts remain subject to every original normal inequality, complementarity condition and Coulomb disk. [B1 exact comparison](B1ContactFormulationResearch.md#motion-net-impulse-and-inactive-contacts)

Let `u_c` be that center and `u = u_c + F x` any solution. The exact nullspace lift `F` chooses car 0 world translation, both car rotations and each wheel spin as free coordinates. Sparse rational elimination determines all other coordinates. Its 33 columns are checked against every original bilateral row. Use `H = Fᵀ M F` as the reduced mass metric. The reduced rows are fitted to a 16-row comparison basis with five normal coordinates, three lateral coordinates and eight independent longitudinal spin coordinates. The fourth lateral row is related to the other three by extrapolating the two car pairs to the articulation pin. The comparison basis uses the exact fixture lever ratio `2 (0.65 − 0.08) / 1.2 = 19/20`. The checked right inverse of the comparison rows minimizes the H-norm. The Gram matrix and its inverse are computed exactly. Row equilibration for the condition diagnostic is defined by unit dual mass norm. [B2 verifier](../tools/ContactVerification/verify_entrance.py)

The normalized mass-scaled comparison rows have certified 2-norm condition upper bounds of 27.55 and 27.56, from the traces of their Gram matrix and inverse. The comparison rows give exact linear identities for constructing test directions. In the original reduced momentum and contact evaluations, every row difference is included explicitly. The largest dual-norm differences are below 3.98e-15 for normals and 1.07e-15 for tangents. The exact reduced momentum defect of the center relative to the nonnegative B1 reference normal impulses and the comparison rows is below 3.84e-14 in the dual mass norm. The full contact-force defect is bounded by 7.13e-14 using the original disk inequalities and the cap on the sum of normal impulses. The B1 exact original-row momentum residual bound is 1.03e-14 symmetric and 1.71e-15 eccentric in the dual mass norm. The repeated independent numerical solver reports same-equation physical residuals of 4.082e-14 and 1.946e-14 in its own scaling. The reference center and residual provide comparison evidence, while feasibility follows from the B1 existence proof. [Independent original-equation test](../QuantumDynamix.Tests/LevelCReference/ProductionEntranceDiagnosisTests.cs)

The verifier also reports the 26 original-equation body residuals of the comparison center with the archived trial reactions. The largest linear momentum residuals are below 1.87e-13 and 1.54e-14 N·s for symmetric and eccentric. The largest body-local angular momentum residuals are below 9.88e-15 and 1.92e-15 N·m·s.

### Bounding mixed regimes with test directions

For a true solution `x`, choose a correction `q` so `y = x − q` has nonnegative comparison normal components, with zero components at each contact carrying positive normal impulse. With `a_i = N′_i x`, this gives `N′_i q ≤ a_i` for every running normal and equality when the original impulse is positive. Original normal slack and the row error in the B1 ball give `a_i ≥ b_i − N_i u_c − error_i`. When the original impulse is positive, complementarity also supplies `a_i ≤ b_i − N_i u_c + error_i`.

For each lateral group let `a_j = T′_j x`. Use the original center slips and exact row-error bounds to define an error `e_j` valid for both wheels on the axle. If `|a_j| ≤ e_j`, require `T′_j q = a_j`. Otherwise constrain `T′_j (x − q)` to have the sign of `a_j` or to be zero. The first case annihilates that component of virtual slip. The second preserves the sign of every original slip component in the group. Each original tangent impulse component therefore does nonpositive work on `y`. This follows from maximum dissipation for any mixture of sticking and sliding, including irrational sliding directions and zero impulses. The longitudinal constraints set `T′_j q` to `a_j` clamped to `[−e_j,e_j]`. The eight independent spin coordinates let those values coexist with all other constraints. The correction polyhedron is nonempty because `x`, with those eight coordinates adjusted via the comparison right inverse, meets its constraints.

Take `q` of minimum H-norm in this polyhedron. Its stationarity expresses `Hq` using an independent subset of binding constraint rows. Keep arbitrary signs for equality multipliers and the prescribed signs for inequality multipliers. This independent subset exists by taking an equality basis and a minimal conic representation of the remaining projection normal modulo that span. Extend the subset to a full comparison basis. Form `q0` from the supported right-hand sides and zero for the added rows. For a binding inequality with nonnegative right-hand side, replacing that value by zero can only increase its contribution to the stationarity work because the multiplier of a `≤` row is nonpositive. Consequently `||q||²_H ≤ ⟨q,q0⟩_H`. All possible `q0` values lie in the exact right-hand side boxes in the tool. This step uses only small comparison row sets of 8 from 12, always including the eight spin coordinates. The sets represent algebraic bases and need no stick/slip assignments.

Test original momentum with `y`, using the bounded row differences. True normal impulses do zero comparison work. Subtracting the nonnegative reference normals can only reduce that work. Thus `⟨x,x−q⟩_H ≤ E ||x−q||_H` with `E` equal to the two dual momentum error terms above. These inequalities imply

~~~text
||q − q0/2||_H ≤ ||q0||_H/2
||x − q/2||_H  ≤ ||q||_H/2 + E
||x − q0/4||_H ≤ 3 ||q0||_H/4 + E
||x||_H ≤ ||q0||_H + E.
~~~

The tool encloses each right-hand-side box using exact rational arithmetic and upward dyadic square roots. It evaluates the resulting balls and translated centers for each observable. A larger all-solutions bound than its gate shows unresolved publication evidence. These calculations supply neither an example of separated production motions nor a uniqueness proof. The independent duplicate-normal regression has one motion and many reaction splits. The separate sliding yaw regression has genuinely different motion. Individual reactions and exact uniqueness remain unresolved on the two rounded entrances. Guides and upstops are the exception, with identically zero impulses.

## Independent moment datum

Pose capture reconstructs the start state from the checked-in fixture and records each world COM position, body-to-world orientation and contact wheel point through a separate test. The two sidecars carry an equation digest over little-endian binary64 step, friction, per-body mass and inertia entries, free velocity, targets and row matrices, preceded before the mass blocks by the little-endian 32-bit bilateral row count. This matches the archived equation bits including signed zeros. The tool verifies contact and patch ordering and confirms each raw contact row acts only on the associated captured body. Both payloads use the same rail-center datum already used by the entrance fixture. Release recapture reproduced both sidecars byte for byte. [Capture test](../QuantumDynamix.Tests/LevelCReference/FrozenEntrancePoseTests.cs) · [Symmetric sidecar](qualification/contact-verification/symmetric-pose.json) · [Eccentric sidecar](qualification/contact-verification/eccentric-pose.json)

Whole-train linear impulse follows from testing original momentum with common translation. For angular impulse, a world unit rotation about the datum prescribes each body's COM velocity by the cross product with its moment arm, and its angular velocity through the captured orientation. Substitute the free coordinates from that virtual rotation into the exact lift. This makes bilateral virtual work exactly zero. For every original contact row compare the adjusted virtual work with the geometric moment `(wheelPoint − datum) × direction`. Bound their difference with the original Coulomb disks and the proven normal impulse cap. This accounts for imperfect rotational cancellation in the binary64 inputs and leaves bilateral reaction magnitudes out of the angular error bound.

## Work limit, replay and next decision

The maximum is 495 candidate comparison bases per payload, exactly 12 choose 8, plus one fixed-size exact setup and one B1 replay. Both payloads completed the budget, with 252 independent and 243 dependent bases each. The Python 3.12.10 command-line replay took 9.9 s symmetric and 11.1 s eccentric in this checkout. A shortened budget discards the partial basis envelope and keeps the B1 all-solutions ball, exercised with a one-basis cap. An initial screen of the symmetric case tested 256 positive-normal supports and left substantial uncertainty because normal and lateral forces share a reduced direction. The final proof uses sign-compatible corrections and omits numerical root iteration. [B2 regression tests](../tools/ContactVerification/test_verify_entrance.py)

Run from the permanent SDK checkout.

~~~powershell
python -B -m unittest discover -s tools/ContactFormulationResearch -v
python -B -m unittest discover -s tools/ContactVerification -v
python -B tools/ContactVerification/verify_entrance.py
python -B tools/ContactVerification/verify_entrance.py --basis-budget 1

$filter = 'FullyQualifiedName~BetaContactEntranceTests|FullyQualifiedName~LevelCReference|FullyQualifiedName~WheelRailContactTests'
foreach ($configuration in 'Debug', 'Release') {
    dotnet test QuantumDynamix.Tests/QuantumDynamix.Tests.csproj --configuration $configuration --artifacts-path artifacts/research/contact-verification/dotnet --filter $filter --logger "trx;LogFileName=focused-$($configuration.ToLowerInvariant()).trx" --results-directory artifacts/research/contact-verification/tests
}
~~~

For pose replay, point `QD_B2_POSE_DIRECTORY` at a fresh ignored directory and filter the SDK test to `FrozenEntrancePoseTests`. Each sidecar uses create-new mode. Compare the fresh SHA-256 values against the checked-in files. The capture path is independent of the original archive path.

The focused suite passed 119 tests in Debug and in Release with zero failures and skips. It includes the duplicate and stricter dependent normal cases, an interval-verified irrational sliding root, distinct yaw roots, failed witness and exhausted-work handling, and both 1 ms production entrance replays. The B1 Python suite passed four tests and the B2 Python suite passed six, including an exactly nonzero ill-conditioned tail, publication rounding at a gate, and early budget exhaustion. The SDK replay used 1,843,514 and 1,882,308 units of the existing 5,000,000-operation limit. Both replay diagnostics reject exact normal complementarity at row 1 and return no state or impulse.

The remaining decision is whether to authorize an observable-specific dual or interval refinement for the three components of total linear impulse at the same two entrances. The current proof bounds a mass ball enclosing the corrected motion. Its projection is wide because it allows combinations of normal and lateral right-hand sides and ball directions that may be incompatible with the original contact signs and momenta. The most direct next check is to optimize common-translation momentum within the verified small velocity region, retaining original slack and slip signs and their shared row errors. A distinct feasible witness or an all-solutions enclosure would resolve different questions. No smaller production step, dynamic shared-bogie or curved-course qualification was performed.
