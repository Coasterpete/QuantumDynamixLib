# QuantumDynamixLib — Independent Engineering Audit

**Audit date:** December 12, 2026\
**Branch:** `refactor/managed-performance`\
**Commit:** `d6cb8ae4f7416624421dd927cffda36238669cb1`\
**Environment:** .NET SDK 10.0.404, .NET runtime 10.0.15, Windows x64

## 1. Executive assessment

**QuantumDynamixLib is a substantial engineering SDK with a credible mathematical foundation, strong defensive programming, and unusually extensive regression coverage for a prerelease library. It requires further stabilization before production engineering qualification.**

The most important conclusion is that the remaining Level C entrance qualification problem is substantially better understood than the production solver's failure status suggests. The independent verification procedure demonstrates that both original entrance problems satisfy the frozen motion and resultant requirements. The production certificate cannot yet establish sufficiently tight bounds.

However, I also discovered independent numerical and physical problems outside that certificate which deserve attention before expanding the SDK.

### Overall assessment

| Engineering area                              | Assessment                                     | Recommendation                          |
| --------------------------------------------- | ---------------------------------------------- | --------------------------------------- |
| Architecture                                  | Good foundation                                | Continue with targeted improvements     |
| Fundamental vector and quaternion mathematics | Strong                                         | Retain                                  |
| Spline evaluation and differential geometry   | Good, with confirmed numerical defects         | Stabilize                               |
| Arc-length integration                        | Serious edge-case defect                       | Correct before wider reliance           |
| Inverse FVD                                   | Substantial and functional                     | Continue verification                   |
| Unconstrained rigid-body dynamics             | Strong within tested scope                     | Retain                                  |
| Bilateral multibody dynamics                  | Good within tested scope                       | Extend validation                       |
| Rigid wheel–rail contact                      | Research-grade                                 | Further stabilization required          |
| Level C certification                         | Incomplete                                     | Production admission blocked            |
| Level A/B vehicle mechanics                   | Useful, with identified limitations            | Proceed conditionally                   |
| Performance                                   | Mixed                                          | Prioritize measured bottlenecks         |
| Testing                                       | Extensive but incomplete                       | Strengthen independent acceptance tests |
| Public SDK readiness                          | Suitable for controlled prerelease consumption | Not ready for stable release            |

### Principal findings

| ID | Severity | Finding                                                                                         | Classification                           |
| -- | -------- | ----------------------------------------------------------------------------------------------- | ---------------------------------------- |
| H1 | High     | Valid rational spline can produce an almost zero length for a one-metre line                    | Confirmed defect                         |
| H2 | High     | Spherical-joint contact stepping can misattribute physical acceleration to numerical projection | Confirmed physical limitation            |
| H3 | High     | Representative Level C motion remains inadmissible in production                                | Confirmed qualification blocker          |
| H4 | High     | Continuous wheel–rail contact coverage remains unproven                                         | Confirmed capability gap                 |
| H5 | High     | Individual frozen certificates allocate multiple gigabytes                                      | Confirmed performance blocker            |
| M1 | Medium   | Constant spline can acquire an artificial tangent and nonzero length                            | Confirmed defect                         |
| M2 | Medium   | Simultaneous stop and path-boundary arrival can produce a false residual speed                  | Confirmed defect                         |
| M3 | Medium   | Hinge fitting rejects 23 analytically feasible benchmark inputs                                 | Confirmed numerical limitation           |
| M4 | Medium   | Incomplete engineering records can deserialize into apparently valid data                       | Confirmed validation defect              |
| M5 | Medium   | Qualification tests and diagnostic paths can conceal important distinctions                     | Confirmed testing weakness               |
| M6 | Medium   | Certificate branches use different publication checks                                           | Confirmed inconsistency, impact unproven |
| M7 | Medium   | Public XML documentation remains substantially incomplete                                       | Confirmed SDK deficiency                 |
| L1 | Low      | Logical subsystem coupling complicates long-term maintenance                                    | Architectural debt                       |
| L2 | Low      | Repeated allocation, lookup and basis construction remain optimization opportunities            | Performance debt                         |

**Critical findings:** None confirmed under the existing documented qualification restrictions. Several High findings would become critical if the corresponding results were represented as validated production engineering predictions.

---

# 2. Audit scope and verification

I inspected the current checkout, project definitions, implemented milestone documentation, numerical kernels, physics and contact implementation, qualification procedures, regression tests, and benchmark runners.

The repository contains:

- 144 C# source files compiled into the main SDK.
- 24 C# source files compiled into the Mathematics assembly.
- 70 C# test source files.
- Approximately 29,665 lines across the two production source assemblies.

I checked the actual MSBuild compile inventories against Git's tracked sources.

**There were no staged, unstaged, or untracked working-tree changes to audit.** The managed performance work is already committed on the current branch.

## Verification results

| Verification                                     | Result                      |
| ------------------------------------------------ | --------------------------- |
| Current Release regression suite                 | **823 passed**              |
| Current Debug regression suite                   | **823 passed**              |
| Failed or skipped current tests                  | **0**                       |
| Independent Python B1 verification               | **4 passed**                |
| Independent Python B2/B2.1 verification          | **7 passed**                |
| Focused production entrance and diagnosis replay | **6 passed**                |
| Precompiled Alpha 2 regression suite             | **624 passed**              |
| Precompiled Alpha 3 regression suite             | **724 passed**              |
| Public DLL-only consumer smoke                   | **Passed**                  |
| Distance-domain FVD preview and fit replay       | **Passed**                  |
| Time-domain FVD preview and fit replay           | **Passed**                  |
| Release DLL/XML generation                       | **Succeeded, 878 warnings** |
| Git diff and whitespace checks                   | **Clean**                   |

The principal regression commands were:

```
dotnet test QuantumDynamix.Tests -c Release --no-restore
dotnet test QuantumDynamix.Tests -c Debug --no-restore

python -B -m unittest discover -s tools/ContactFormulationResearch -v
python -B -m unittest discover -s tools/ContactVerification -v
```

I also used in-memory numerical probes against the compiled SDK, including independent .NET 10 F# Interactive checks. These exercised the existing public implementations without adding source files or changing the production code.

**Passing all 823 tests does not establish that all engineering behavior is correct.** Several of the following findings were reproduced with the same compiled SDK that passed those tests.

---

# 3. High-severity findings

## H1 — Arc-length integration can return a catastrophically incorrect result

**Severity: High — confirmed numerical defect**

### Source

- [ArcLengthMap.cs, lines 26–65 and 180–196 (line 26)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Geometry/ArcLengthMap.cs#L26)
- [GaussKronrod.cs, lines 77–105 (line 77)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Mathematics/GaussKronrod.cs#L77)
- [SplineDefinition.cs, lines 42–51 (line 42)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Splines/SplineDefinition.cs#L42)

### Independent reproduction

Consider a degree-one rational spline with two control points:

\\[ P_0=(0,0,0),\qquad P_1=(1,0,0) \\]

and weights:

\\[ w_0=1,\qquad w_1=10^{-12} \\]

Its geometry is a straight line exactly one metre long.

Its parameterization is

\\[ x(u)=\frac{wu}{1-u+wu} \\]

with derivative

\\[ x'(u)=\frac{w}{(1-u+wu)^2}. \\]

Therefore,

\\[ L=\int_0^1 x'(u)\\,du=1. \\]

The SDK accepts these weights.

### Actual measured results

| Second weight | Expected length | SDK length                   |
| ------------- | --------------- | ---------------------------- |
| `1e-6`        | 1 m             | 0.99999999999768 m           |
| `1e-10`       | 1 m             | Explicit convergence failure |
| `1e-12`       | 1 m             | **6.976068802e-10 m**        |
| `1e-14`       | 1 m             | **6.976068804e-12 m**        |
| `1e-16`       | 1 m             | **6.976068805e-14 m**        |

For the `1e-12` case, integration completed after only 15 evaluations.

The endpoint evaluated correctly at \\(x=1\\).

### Why it happens

The derivative becomes concentrated in an extremely narrow region near the final parameter.

Both embedded quadrature rules miss almost all of that region. Their estimates agree closely enough to satisfy the absolute error criterion, even though nearly the entire integral is missing.

This is a known class of limitation of sample-based adaptive quadrature. The SDK's use of that estimate without an independent geometric consistency check allows a seriously incorrect length to escape.

A fundamental invariant would have exposed the error immediately:

\\[ L\geq \\|P(1)-P(0)\\|. \\]

The reported length violates this by almost one metre.

### Consequences

Arc length underpins:

- Station inversion.
- Heartline geometry.
- Rail distance.
- Vehicle positioning.
- Wheel rotation.
- FVD reconstruction.
- Geometry-dependent longitudinal motion.

The affected input is extreme but valid under the current API.

### Recommendation

Prioritize geometric consistency checks, adversarial rational-weight regressions, and an owner-approved method for resolving or explicitly refusing inadequately sampled spans.

Simply increasing quadrature depth will not reliably resolve this case because the initial panel can terminate successfully before subdivision begins.

---

## H2 — Spherical-joint contact impulses can omit physically necessary acceleration

**Severity: High — confirmed physical and discretization limitation**

This is the most important physics finding from the audit.

### Source

- [ContactMultibodyIntegrator.cs, lines 253–282 (line 253)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ContactMultibodyIntegrator.cs#L253)
- [ConstraintAssembly.cs, lines 109–129 (line 109)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ConstraintAssembly.cs#L109)
- [ConstrainedMultibodyDynamics.cs, lines 55–76 (line 55)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ConstrainedMultibodyDynamics.cs#L55)
- [ContactResults.cs, lines 130–152 (line 130)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ContactResults.cs#L130)

The constraint assembly calculates the acceleration bias associated with rotating attachment points.

The ordinary acceleration-level multibody solver uses that bias.

The rigid contact integrator applies the explicit bias correction to revolute-joint rows while retaining the older spherical-joint velocity target.

That distinction is documented. Its physical consequences warrant stronger qualification restrictions.

### Independent experiment A — Freely rotating coupled bodies

I constructed two identical bodies with:

- Mass of 1 kg each.
- Identity inertia tensors.
- Centres one metre on either side of a spherical joint.
- Angular velocity of 1 rad/s.
- Consistent initial orbital velocities.
- No external force.

The expected centripetal force on each body is

\\[ F=m\omega^2r=1\ \text{N}. \\]

The acceleration-level solver returned:

\\[ F_A=0.9999999999999999\ \text{N}. \\]

The rigid contact integrator, with no active wheel contacts, returned:

| Step    | Reported joint force | Acceleration after projection |
| ------- | -------------------- | ----------------------------- |
| 1 ms    | 0 N                  | 0.999999417 m/s²              |
| 0.5 ms  | 0 N                  | 0.999999854 m/s²              |
| 0.25 ms | 0 N                  | 0.999999964 m/s²              |

The accepted motion approaches the expected acceleration. The reported physical joint impulse remains zero.

The numerical endpoint projection supplies the missing acceleration.

### Independent experiment B — Supported rotating pair

I then extended the experiment to the existing flat wheel–rail fixture.

Two 1 kg bodies are vertically aligned, with:

- A spherical joint between them.
- The lower body supported by a wheel on a horizontal rail.
- One-metre joint offsets.
- Angular velocity of 1 rad/s about the horizontal Y axis.
- Consistent opposing horizontal velocities.
- Gravity of \\(9.81\ \mathrm{m/s^2}\\).

At the initial instant, the lower body's vertical acceleration must be zero while contact remains engaged.

The upper body's vertical acceleration is \\(-2\ \mathrm{m/s^2}\\) from the rotating geometry.

For the complete system:

\\[ N-2mg=-2 \\]

so the expected initial support force is

\\[ \boxed{N=17.62\ \text{N}}. \\]

### Measured results

| Step    | Expected initial reaction | SDK first-step average reaction |
| ------- | ------------------------- | ------------------------------- |
| 1 ms    | 17.62 N                   | 19.620000 N                     |
| 0.5 ms  | 17.62 N                   | 19.620000 N                     |
| 0.25 ms | 17.62 N                   | 19.620000 N                     |

The error is approximately **11.35%** and persists as the first step is reduced.

The lower body also acquired approximately \\(+1\ \mathrm{m/s^2}\\) of upward acceleration, creating an artificial separation of approximately \\(5\times10^{-7}\\) m during the 1 ms step.

### Important distinction

I also measured the average reaction over 20 ms:

| Step    | Average support force over 20 ms |
| ------- | -------------------------------- |
| 1 ms    | 17.667970 N                      |
| 0.5 ms  | 17.642876 N                      |
| 0.25 ms | 17.630330 N                      |

The accumulated behavior improves under refinement.

This evidence supports a distinction between converging accumulated impulse and reliable instantaneous or peak reaction recovery. It does not establish that every integrated trajectory is incorrect.

### Conservation implications

The unsupported rotating pair also exhibited the following numerical projection losses:

| Step    | Kinetic energy change                    |
| ------- | ---------------------------------------- |
| 1 ms    | approximately \\(-1.0\times10^{-6}\\) J  |
| 0.5 ms  | approximately \\(-2.5\times10^{-7}\\) J  |
| 0.25 ms | approximately \\(-6.25\times10^{-8}\\) J |

The projection accounting correctly reports these changes. The concern is how much physically necessary motion is being supplied by the correction stage.

### Recommendation

Before accepting production wheel loads or joint reactions:

1. Establish independent rotating spherical-joint contact fixtures.
2. Verify acceleration compatibility alongside endpoint gap and slip.
3. Examine the physical impulse and numerical correction separately.
4. Require convergence of load observables, including peak and first-step reactions.
5. Review the existing spherical-joint discretization before changing it.

Any modification to that discretization would constitute an engineering-method decision and should receive explicit approval.

---

## H3 — Level C production admission remains blocked

**Severity: High — confirmed qualification blocker**

The distinction between the physical contact problem and its certification procedure is essential.

### Production replay

I reran the actual production certificate on the 26-body entrance fixtures, using the existing five-million-unit verification budget.

| Quantity                  | Symmetric          | Eccentric          |
| ------------------------- | ------------------ | ------------------ |
| Bodies                    | 26                 | 26                 |
| Wheel contacts            | 24                 | 24                 |
| Bilateral equations       | 123                | 123                |
| Comparison bases examined | 495                | 495                |
| Verification work         | 4,165,073          | 4,207,001          |
| Contacts proven inactive  | 16                 | 16                 |
| Result                    | `UnresolvedMotion` | `UnresolvedMotion` |

Both correctly withheld the post-impulse velocity state and contact impulse.

### Production bounds

The following are twice the reported enclosing radii, before output rounding.

| Observable               | Required limit       | Symmetric                     | Eccentric                     |
| ------------------------ | -------------------- | ----------------------------- | ----------------------------- |
| Linear velocity          | \\(10^{-8}\\) m/s    | \\(5.399\times10^{-12}\\)     | \\(5.297\times10^{-12}\\)     |
| Angular velocity         | \\(10^{-10}\\) rad/s | \\(6.954\times10^{-11}\\)     | \\(6.915\times10^{-11}\\)     |
| Linear resultant impulse | \\(10^{-10}\\) N·s   | **\\(5.970\times10^{-10}\\)** | **\\(5.946\times10^{-10}\\)** |

The linear and angular motion enclosures are already sufficiently narrow at this stage.

The whole-system linear impulse enclosure is approximately six times too wide.

### Independent verification

I generated fresh pose and equation captures from the current implementation and compared their hashes with the archived B2 inputs.

Both complete pose files matched byte for byte.

| Fixture   | Frozen equation SHA-256                                            |
| --------- | ------------------------------------------------------------------ |
| Symmetric | `9cf642c5caae3c65a41705ee3fa12d66591e1fa28b0f30dd3a4054c96d5804f3` |
| Eccentric | `fc82e85be1732c41f2148f1adccfb2546a9da0d448cc9d527f95e84e697d0388` |

I then reran the independent rational verification procedure.

| Independent result                 | Symmetric                    | Eccentric                    |
| ---------------------------------- | ---------------------------- | ---------------------------- |
| Bases examined                     | 495                          | 495                          |
| Independent bases                  | 252                          | 252                          |
| Linear velocity gate               | Pass                         | Pass                         |
| Angular velocity gate              | Pass                         | Pass                         |
| Twice-rounded linear impulse bound | \\(1.851175\times10^{-12}\\) | \\(1.850949\times10^{-12}\\) |
| Linear impulse gate                | **Pass**                     | **Pass**                     |

The independently calculated linear impulse centre was approximately

\\[ J_z=16.79472000010953\ \text{N·s}. \\]

The independently calculated eccentric roll impulse was approximately

\\[ J_x^{angular}=0.2746800000088\ \text{N·m·s}. \\]

These are consistent with the fixture's expected support and eccentric loading, subject to the distinction between ideal geometry and the captured binary64 equations.

### What the independent result establishes

The independent B2.1 procedure produces a resultant enclosure approximately **54 times smaller than the required tolerance** and approximately **322 times narrower than the current production enclosure**.

This is significant evidence that the original entrance admission problem can be solved without relaxing the requirements.

### Root-cause analysis

| Potential cause                                             | Assessment                            |
| ----------------------------------------------------------- | ------------------------------------- |
| Physically infeasible original entrance                     | Evidence contradicts this explanation |
| Singular bilateral mechanism                                | Not observed in the primary fixture   |
| Redundant wheel reactions                                   | Confirmed                             |
| Failure to find a numerical candidate                       | Independent candidates were obtained  |
| Materially nonunique representative motion                  | Not established                       |
| Insufficient production enclosure tightness                 | **Confirmed**                         |
| Insufficient five-million-unit budget on primary 1 ms cases | Not the immediate failure             |
| Excessively strict acceptance requirements                  | No demonstrated need to relax them    |
| Exact individual wheel-load identifiability                 | Still unresolved                      |

### Why the independent procedure succeeds

The production comparison refinement retains original-row errors and performs two contraction sweeps for independent tangential coordinates.

See [ExactCoulombComparisonRefinement.cs, lines 251–291 (line 251)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombComparisonRefinement.cs#L251).

The independent implementation additionally exploits verified relationships between:

- Paired axle normal impulses.
- Shared lateral-slip coordinates.
- Positivity of loaded axle groups.
- Roll and pitch momentum.
- Coupled longitudinal and lateral friction limits.

See [verify_entrance.py, lines 282–340 (line 282)]\(C:/DEV1/QuantumDynamixLib/tools/ContactVerification/verify_entrance.py#L282).

I inspected these additional restrictions. They preserve the original friction disks and account for deviations from the comparison rows. The implementation also checks fixture-specific relationships before applying them.

The remaining production challenge is extracting and verifying equivalent relationships from the actual supplied equations without assuming the archived vehicle topology or particular lever-arm coefficients.

**My conclusion is that the primary frozen entrance blocker originates principally in the production certification procedure.**

That conclusion applies to the two verified frozen systems. It does not establish full-course qualification, exact motion uniqueness, or individual reaction uniqueness.

---

## Additional Level C entrance results

I independently exercised the smaller production steps and shared-bogie inputs using the current .NET 10 SDK.

| Configuration          | Step    | Work used | Result         |
| ---------------------- | ------- | --------- | -------------- |
| Symmetric primary      | 1 ms    | 4,165,073 | Unresolved     |
| Symmetric primary      | 0.5 ms  | 4,165,073 | Unresolved     |
| Symmetric primary      | 0.25 ms | 4,165,073 | Unresolved     |
| Eccentric primary      | 1 ms    | 4,207,001 | Unresolved     |
| Eccentric primary      | 0.5 ms  | 4,207,001 | Unresolved     |
| Eccentric primary      | 0.25 ms | 4,207,159 | Unresolved     |
| Symmetric shared bogie | 1 ms    | 4,999,992 | Work exhausted |
| Eccentric shared bogie | 1 ms    | 4,969,848 | Work exhausted |

The smaller primary steps still completed all 495 comparison bases.

Their twice-radius resultant bounds remained approximately \\(5.78\\)–\\(5.87\times10^{-10}\\) N·s.

Reducing the timestep does not resolve the current production certification limitation.

### Separate shared-bogie limitation

There is an additional scalability issue in:

[ExactCoulombComparisonRefinement.cs, lines 16–21 (line 16)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombComparisonRefinement.cs#L16)

The implementation permits at most 32 comparison rows and counts three rows per retained contact.

Consequently, the comparison refinement can process at most ten potentially active contacts.

A shared-bogie fixture retaining twelve running contacts would exceed that limit even if earlier verification stages received additional work.

That particular downstream failure remains conditional because the current shared-bogie replays exhaust their budgets before completing the later proof stages.

Simply increasing the work budget is therefore unlikely to be a complete solution.

---

## H4 — Continuous wheel–rail contact remains unqualified

**Severity: High — confirmed capability gap**

### Source

- [WheelRailContactGeometry.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/WheelRailContactGeometry.cs)
- [ContactMultibodyIntegrator.cs, lines 151–198 (line 151)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ContactMultibodyIntegrator.cs#L151)
- [WheelRailDefinitions.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/WheelRailDefinitions.cs)
- [ReferenceCourseTests.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Tests/LevelCReference/ReferenceCourseTests.cs)

The current contact geometry implementation:

- Uses explicitly bound wheel and rail patches.
- Searches bounded smooth geometry.
- Rejects unresolved and ambiguous witnesses.
- Limits predicted travel.
- Samples the proposed discrete path.
- Rechecks endpoint geometry following projection.

These are sensible foundations.

The remaining problem is that finite sampling cannot establish continuous coverage between samples.

A contact may:

- Appear and disappear between probes.
- Transfer between overlapping patches.
- Cross a trimmed surface boundary.
- Change material branch.
- Engage a guide or upstop before the expected running contact releases.
- Experience multiple events in one nominal step.

The independent reference tests already exercise some reduced cases. They do not establish complete production coverage over the representative curved course.

### Qualification decision

Even if H3 were resolved immediately, H4 would remain a separate admission blocker.

**The accepted representative Level C trajectory duration remains 0 seconds.**

The full 36 m symmetric and eccentric trajectories cannot presently be regarded as qualified.

---

## H5 — Exact certification remains computationally prohibitive

**Severity: High — confirmed performance blocker**

### Actual measurements

The focused production entrance replay reported:

| Fixture   | Elapsed time | Caller-thread allocated bytes |
| --------- | ------------ | ----------------------------- |
| Symmetric | 14.68 s      | 2,255,470,272                 |
| Eccentric | 25.01 s      | 2,656,631,776                 |

These measurements were taken during other audit activity and should be treated as observed runtimes, not controlled benchmark percentiles.

The allocation figures are nevertheless substantial.

Each unresolved 1 ms entrance evaluation allocated approximately **2.26–2.66 GB cumulatively**.

This is allocation traffic, not necessarily simultaneous resident memory.

### Primary causes

Inspection identifies several expensive operations:

- Arbitrary-precision rational arithmetic.
- Repeated `BigInteger` operations and normalization.
- Exact bilateral elimination.
- Dense rational matrices.
- Comparison basis inversion.
- Repeated interval construction.
- Candidate-regime enumeration.

Relevant implementation:

- [ExactCoulombCertificate.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombCertificate.cs)
- [ExactCoulombComparison.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombComparison.cs)
- [ExactCoulombComparisonRefinement.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombComparisonRefinement.cs)

The recent rational arithmetic improvements are meaningful. They preserve exact arithmetic while reducing unnecessary growth and workspace costs.

Nevertheless, the current proof workload is unsuitable for interactive per-step execution.

### Recommendation

Prioritize reducing the amount of mathematical work required for a successful proof before further low-level arithmetic optimization.

A faster unresolved result still provides no accepted trajectory.

I find no present justification for migrating the entire SDK to C++, introducing unsafe code, or replacing authoritative CPU binary64 engineering calculations with GPU arithmetic.

---

# 4. Mathematical correctness

## M1 — Artificial derivatives on constant and translated splines

**Severity: Medium — confirmed defect**

### Source

[SplineCurves.cs, lines 119–139 (line 119)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Splines/Curves/SplineCurves.cs#L119)

Spatial spline derivatives are calculated by summing control points multiplied by derivative basis coefficients.

Mathematically, for a constant control point \\(P\\),

\\[ C'(u)=P\sum_i N'\_i(u)=0. \\]

Floating-point evaluation does not guarantee that the derivative coefficients sum to exactly zero.

### Reproduction

I created a clamped quintic spline with all six control points equal to \\((0,1,0)\\).

Expected behavior:

- Length exactly zero.
- No defined tangent.
- Rejection by the arc-length map's zero-length safeguard.

Observed behavior:

| Quantity               | SDK result                   |
| ---------------------- | ---------------------------- |
| Length                 | \\(5.1325\times10^{-17}\\) m |
| Parameter speed at 0.3 | \\(3.4694\times10^{-17}\\)   |
| Tangent at 0.3         | `(0, -1, 0)`                 |
| Arc-length map         | Accepted                     |

The code normalizes floating-point noise into a unit direction.

I also translated a straight quintic line without changing its geometry.

| Y-coordinate offset | Calculated curvature at \\(u=0.1\\)       |
| ------------------- | ----------------------------------------- |
| 0 m                 | 0                                         |
| 1,000 m             | \\(5.53\times10^{-12}\ \mathrm{m^{-1}}\\) |
| 1,000,000 m         | \\(5.66\times10^{-9}\ \mathrm{m^{-1}}\\)  |
| 1,000,000,000 m     | \\(8.24\times10^{-6}\ \mathrm{m^{-1}}\\)  |

The mathematical curvature is zero in every case.

### Recommendation

Investigate derivative evaluation relative to local control-point coordinates and explicit degeneracy detection.

Add translation-invariance tests for position differences, derivatives, curvature, and torsion.

Avoid introducing an arbitrary universal cutoff for small derivatives without a numerical justification.

---

## Quaternion mathematics — favorable assessment

The quaternion implementation uses:

- Scalar-first Hamilton multiplication.
- Consistent active rotations.
- Scale-safe normalization.
- Body-frame angular velocity.
- Normalized physical orientation views during integration.

See:

- [Quaterniond.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Math/Quaterniond.cs)
- [RigidBodyDynamics.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/RigidBodyDynamics.cs)
- [RigidBodyIntegrator.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/RigidBodyIntegrator.cs)

The rotational differential equation is consistent with the implemented body-to-world convention:

\\[ \dot q=\frac12q\otimes(0,\omega_b). \\]

I independently checked the rotation of the X axis through 90 degrees about Z.

The resulting direction was approximately

\\[ (2.22\times10^{-16}, 0.9999999999999998,0). \\]

The inverse rotation error was approximately \\(4.44\times10^{-16}\\).

Negative quaternion representations and rescaling by \\(10^{300}\\) and \\(10^{-300}\\) produced consistent rotations.

**No fundamental quaternion multiplication or frame-convention defect was identified.**

---

## Unconstrained integration — favorable assessment

I independently tested a principal-axis spin over one second.

The exact orientation is known analytically.

| RK4 steps | Orientation-vector error  |
| --------- | ------------------------- |
| 4         | \\(7.591\times10^{-7}\\)  |
| 8         | \\(4.762\times10^{-8}\\)  |
| 16        | \\(2.979\times10^{-9}\\)  |
| 32        | \\(1.863\times10^{-10}\\) |

Halving the step reduced error by approximately 16 each time, consistent with fourth-order convergence.

The kinetic energy remained 0.75 J throughout this test.

This is positive evidence for the implemented normalized RK4 formulation. It does not establish exact conservation for general asymmetric tumbling motion.

---

## Bilateral multibody dynamics

The existing implementation correctly includes the major components expected from acceleration-level constrained mechanics:

\\[ M\dot v=f+J^T\lambda \\]\\[ J\dot v+b=0 \\]

leading to

\\[ JM^{-1}J^T\lambda=-(JM^{-1}f+b). \\]

I inspected:

- Spherical attachment Jacobians.
- Centripetal acceleration contributions.
- Revolute alignment derivatives.
- Body-frame inertia inversion.
- Constraint reaction recovery.
- Position and velocity projection.
- Nonlinear midpoint iteration.

Relevant source:

- [ConstraintAssembly.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ConstraintAssembly.cs)
- [ConstrainedMultibodyDynamics.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ConstrainedMultibodyDynamics.cs)
- [ConstrainedMultibodyIntegrator.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ConstrainedMultibodyIntegrator.cs)

The underlying equations and frame transformations appear internally coherent.

The projected midpoint implementation has appropriate documented limitations regarding energy and momentum conservation. Existing analytical rotating-pair and refinement tests are valuable.

The main concern is consistency between these smooth bilateral equations and the discrete rigid-contact formulation described in H2.

---

## M2 — Simultaneous stop and boundary arrival

**Severity: Medium — confirmed numerical defect**

[PrescribedPathSimulation.cs, lines 201–275 (line 201)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Vehicles/PrescribedPathSimulation.cs#L201)

I tested a flat 10 m path with:

- Initial station: 7 m.
- Initial velocity: 6 m/s.
- Acceleration: \\(-6\ \mathrm{m/s^2}\\).
- Requested duration: 1 s.

The exact solution is

\\[ s(t)=7+6t-3t^2. \\]

At one second:

\\[ s(1)=10,\qquad v(1)=0. \\]

Actual SDK output:

| Quantity | Result                              |
| -------- | ----------------------------------- |
| Station  | 10 m                                |
| Time     | 0.9999999866845086 s                |
| Velocity | \\(7.9892948257\times10^{-8}\\) m/s |
| Status   | `PathBoundary`                      |

The rationalized arrival calculation avoids ordinary catastrophic cancellation, which is beneficial. However, the scaled discriminant near a repeated root can become slightly positive through rounding.

The boundary branch then replaces the detected stop outcome and retains a small positive velocity.

The main downstream concern is event semantics. A nonzero velocity can affect:

- Anti-rollback engagement.
- Reversal handling.
- Station holds.
- Device eligibility.
- Simultaneous event ordering.

This deserves a regression covering coincident stop, device transition, and boundary events.

---

# 5. Vehicle mechanics and contact modeling

## M3 — Hinge fitting rejects feasible configurations

**Severity: Medium — confirmed numerical limitation**

The current kinematics benchmark generated:

- 384 hinge inputs.
- 361 completed placements.
- 23 unresolved placements.

All 23 unresolved inputs were contiguous, at indices 161–183.

The target angles were generated analytically. Their intended solutions lie inside the permitted branch.

See:

- [KinematicHingePlacement.cs, lines 67–106 (line 67)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Vehicles/KinematicHingePlacement.cs#L67)
- [KinematicBenchmarks.cs]\(C:/DEV1/QuantumDynamixLib/tools/M2GeometryBenchmark/KinematicBenchmarks.cs)
- [NonlinearOptimizationContracts.cs, lines 80–89 (line 80)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Mathematics/NonlinearOptimizationContracts.cs#L80)

I independently repeated the same inputs using two optimizer stationarity tolerances. The final physical guide tolerance remained unchanged at \\(10^{-8}\\) m.

| Gradient tolerance | Unresolved placements |
| ------------------ | --------------------- |
| Existing `1e-8`    | 23                    |
| Stricter `1e-10`   | 0                     |

For benchmark input 170:

| Quantity               | Existing settings          | Stricter stationarity       |
| ---------------------- | -------------------------- | --------------------------- |
| Evaluations            | 7                          | 9                           |
| Maximum guide residual | \\(1.328\times10^{-8}\\) m | \\(1.790\times10^{-15}\\) m |
| Result                 | Unresolved                 | Complete                    |

This identifies a mismatch between the optimizer's scaled stationarity termination and the final physical position acceptance criterion.

The SDK correctly refuses the insufficiently accurate poses.

No qualification tolerance was weakened during this investigation.

---

## Wheel rolling kinematics

The existing wheel phase calculation is mathematically appropriate for the declared kinematic model:

\\[ \theta=\theta_0+\sigma\frac{\Delta s}{r}. \\]

The implementation checks:

- Rolling direction.
- Wheel mount orientation.
- Radial tread direction.
- Reference station.
- Signed travel.
- Position residual.
- Continuous authored engagement.

See [KinematicWheelPath.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Vehicles/KinematicWheelPath.cs).

My concern is primarily the distinction between authored rolling geometry and physical contact.

This implementation does not independently determine:

- Loss of contact.
- Wheel slip.
- Contact patch migration.
- Traction saturation.
- Load-dependent rolling radius.
- Passive spin during disengagement.

It is appropriate for the existing Level B scope.

---

## Coulomb friction

The implemented numerical friction iteration uses a normal solve and projected tangential updates within the admissible disk:

\\[ \\|\mathbf J_t\\|\leq\mu J_n. \\]

The implementation explicitly checks sticking, sliding and residual conditions.

See [CoulombContactIteration.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/CoulombContactIteration.cs).

The principal remaining concerns are:

- Convergence under strongly coupled contact configurations.
- Dependence of the normal active set on friction.
- Reaction uniqueness under redundant constraints.
- The distinction between candidate convergence and proof over every admissible solution.

The existing independent reference suite includes a particularly valuable demonstration that identical reduced normal constraints can admit multiple yaw rates.

That evidence supports retaining the conservative certification policy.

I would not replace the current model with an arbitrarily regularized friction law simply to obtain successful trajectories.

---

## Compliant contact

The existing power-law formulation is a reasonable conditional foundation:

\\[ F_n=K\delta^p\max(0,1+\alpha\dot\delta). \\]

The corresponding elastic potential is

\\[ U=\frac{K\delta^{p+1}}{p+1}. \\]

I inspected the force, stiffness, dissipation and clipping calculations in [PowerLawNormalContact.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/PowerLawNormalContact.cs).

The regression suite contains meaningful coverage of elastic oscillation, recontact, damping loss, frame transformations and energy accounting.

However, the repository does not establish calibrated real-wheel material behavior.

Production reaction prediction will ultimately require appropriate empirical parameters and independent validation data. Rigid-contact qualification and calibrated compliant-contact qualification should remain distinct engineering objectives.

---

# 6. Architecture and maintainability

## Strengths

### Dependency structure

The current assembly arrangement is defensible:

```
QuantumDynamix application
            │
            ▼
    QuantumDynamixLib
            │
            ▼
QuantumDynamix.Mathematics
```

The computational SDK remains independent of the future application, Avalonia and rendering engines.

The actual project definitions are:

- [QuantumDynamixLib.csproj]\(C:/DEV1/QuantumDynamixLib/QuantumDynamixLib.csproj)
- [QuantumDynamix.Mathematics.csproj]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Mathematics/QuantumDynamix.Mathematics.csproj)

I found no engineering requirement that presently justifies splitting every organizational directory into another assembly.

### Other positive design choices

- Immutable mathematical value types.
- Defensive copying of externally supplied collections.
- Explicit units on many newer APIs.
- Distinct numerical failure results.
- Separation between geometry and physical loading.
- Separation between physical impulses and numerical projection.
- Dedicated independent verification tools.
- Managed computational kernels.
- Preserved compatibility with earlier compiled consumers.

These are worth retaining.

## L1 — Logical dependency cycles

There is a conceptual dependency cycle between Track and Physics.

For example:

- [TrackDeviceForceLaws.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Track/TrackDeviceForceLaws.cs) depends on Physics.
- [WheelRailContactGeometry.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/WheelRailContactGeometry.cs) depends on Track.
- [WheelRailDefinitions.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/WheelRailDefinitions.cs) also depends on Track.

This creates no assembly-level cycle because these components share the same DLL.

It does create a long-term maintenance consideration if the library later requires stronger internal separation.

I recommend documenting logical dependency responsibilities before adding further cross-subsystem behavior. A major restructuring is unwarranted at present.

## Numerical API duplication

The public `QuantumDynamix.Math.Functions` surface and separate `QuantumDynamix.Mathematics` surface expose overlapping mathematical concepts.

Some apparent duplication is intentional compatibility adaptation.

For example, [FunctionFactory.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Math/Functions/FunctionFactory.cs) delegates to shared mathematical kernels.

Retaining compatibility wrappers is reasonable. Future mathematical features should avoid creating an additional independently maintained implementation of the same operation.

## Complexity concentration

The contact certificate is the most difficult subsystem to maintain.

Its responsibilities include:

- Exact arithmetic.
- Matrix factorization.
- Contact regime search.
- Interval bounds.
- Motion uniqueness.
- Observable publication limits.
- Reaction evidence.
- Verification work accounting.

The implementation already uses partial classes, which helps physical organization. The conceptual responsibilities still require considerable knowledge to review independently.

I recommend investing in mathematical traceability and targeted proof-level regressions before undertaking any major refactoring.

I did not find compelling evidence for deleting existing production implementations as obsolete.

---

# 7. Performance audit

I rebuilt the existing vehicle and kinematics benchmark runner against the current Release binaries and ran 30 warm samples for the principal workloads.

These results are local observations. They were not collected under the complete isolated CPU-affinity protocol used by the historical performance report.

## Current measured performance

| Workload                               | Median    | p95       |
| -------------------------------------- | --------- | --------- |
| Level A, 24 cars and 9,600 evaluations | 61.40 ms  | 62.43 ms  |
| Level B, 384 single-track placements   | 15.84 ms  | 16.13 ms  |
| Level B, 384 directed-route placements | 16.19 ms  | 16.95 ms  |
| Level B, reused caller bracket         | 15.92 ms  | 16.34 ms  |
| 384 hinge fitting attempts             | 2.49 ms   | 4.01 ms   |
| 384 wheel path samples                 | 146.98 ms | 150.15 ms |
| Reduced flat rigid-contact fixture     | 13.47 ms  | 15.14 ms  |

The directed placement maximum measured chord residual was approximately:

\\[ 5.196\times10^{-14}\ \text{m}. \\]

### Interpretation

Level A and Level B performance is promising for a future authoring application.

The wheel-path workload deserves further attention. The 384 samples take roughly nine times as long as the corresponding directed chassis placement workload.

The reduced Level C benchmark cannot be treated as representative train performance. It exercises a substantially simpler physical system.

## FVD performance

I independently replayed the existing public preview workloads.

| Preview window | Distance-domain p50 | Time-domain p50 |
| -------------- | ------------------- | --------------- |
| 0–100 m        | 35.40 ms            | 34.21 ms        |
| 300–400 m      | 39.24 ms            | 37.23 ms        |
| 500–600 m      | 45.23 ms            | 44.13 ms        |

All tested preview windows completed successfully, with zero failed consumer queries.

The verified full-fit samples still allocated approximately **44.8 MB per measured execution**.

The FVD implementation is functional and capable of interactive-style workloads, although these results do not establish an integrated application's frame-time guarantees.

## Realistic optimization priorities

| Priority | Opportunity                                    | Evidence                                             |
| -------- | ---------------------------------------------- | ---------------------------------------------------- |
| 1        | Reduce exact contact proof work                | Multiple GB allocated per representative entrance    |
| 2        | Reuse verified wheel-guide calculations        | Approximately 147 ms per 384 samples                 |
| 3        | Reduce nonlinear fit workspace traffic         | Approximately 5.9 MB per 384 hinge attempts          |
| 4        | Reduce repeated constrained-system assembly    | Repeated dense matrices and finite-difference solves |
| 5        | Improve wheel/patch binding lookup             | Repeated collection searches                         |
| 6        | Investigate FVD fit allocation                 | Approximately 44.8 MB per measured fit               |
| 7        | Improve high-subdivision quadrature scheduling | Linear search for the largest-error interval         |

### Specific implementation opportunities

**Repeated wheel and patch lookup**

[WheelRailDefinitions.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/WheelRailDefinitions.cs) uses collection searches to resolve wheel and patch identifiers during queries.

Pre-resolving immutable bindings is worth profiling.

**Repeated nonlinear Jacobian construction**

[ConstrainedMultibodyIntegrator.cs, lines 108–123 (line 108)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ConstrainedMultibodyIntegrator.cs#L108) constructs a dense Jacobian and perturbed state arrays during nonlinear iterations.

A system with \\(n\\) bodies has \\(6n\\) velocity unknowns. Central differences can consequently require approximately \\(12n\\) residual evaluations per full Jacobian.

For 26 bodies, that represents 312 perturbed residual evaluations before subsequent solve and line-search work.

This is a scaling concern for the smooth constrained integrator.

**Quadrature interval selection**

[GaussKronrod.cs, lines 106–114 (line 106)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Mathematics/GaussKronrod.cs#L106) scans the active interval list to select the largest error.

For heavily subdivided integrations, repeated selection produces quadratic scheduling work.

This is a legitimate optimization opportunity after the correctness issues in H1 are addressed.

---

# 8. Testing and verification quality

## What is already good

The test suite includes substantial engineering evidence:

- Analytical quaternion and rigid-body motion.
- Constraint consistency.
- Full inertia tensors.
- Energy and momentum behavior.
- Spline and surface analytical references.
- Independent fitting verification.
- Work-budget exhaustion.
- Cancellation and failure behavior.
- Duplicate-contact and redundant-reaction cases.
- Compatibility with earlier compiled consumers.

The independent Python verification is especially valuable because it provides arithmetic independent of the C# certificate.

I recommend retaining it.

## M5 — Passing tests can obscure qualification failures

### Representative contact regression

[BetaContactEntranceTests.cs, lines 113–137 (line 113)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Tests/BetaContactEntranceTests.cs#L113) explicitly accepts an unresolved production result provided no unproved state or impulse is published.

That is a valid failure-containment regression.

It cannot serve as the production admission test.

A green regression dashboard therefore needs separate qualification reporting.

### Archived equation verification

[FrozenEntrancePoseTests.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Tests/LevelCReference/FrozenEntrancePoseTests.cs) computes the equation digest but only writes the corresponding capture when the environment variable is supplied.

Ordinary test execution does not independently compare that digest against the archived proof input.

I performed that comparison during this audit and confirmed the match.

A future change to geometry assembly could otherwise leave the archived Python proof passing while the production equations have changed.

### Diagnostic replay discrepancy

[ProductionEntranceDiagnosisTests.cs, lines 88–91 (line 88)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Tests/LevelCReference/ProductionEntranceDiagnosisTests.cs#L88) invokes certificate recovery without passing the approximate velocity.

Meanwhile, [ExactCoulombCertificate.cs, lines 81–83 (line 81)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombCertificate.cs#L81) skips the comparison fallback when that velocity is absent.

Consequently, the optional legacy recovery diagnostic does not exercise the complete current production recovery path.

This affects interpretation of diagnostic evidence.

## Missing or insufficiently covered cases

I would prioritize additional independent tests for:

1. Rational splines with extreme but representable weight ratios.
2. Constant nonzero control polygons.
3. Translation invariance of higher derivatives.
4. Simultaneous longitudinal stop and boundary events.
5. Rotating supported spherical joints.
6. Physical impulse convergence separately from state convergence.
7. Hinge fitting near optimizer termination thresholds.
8. Missing required JSON fields.
9. Exact correspondence between archived verification equations and production assembly.
10. Shared-bogie certification and comparison-row capacity.
11. Contact switching across overlapping curved patches.
12. Independently verified sustained trajectories.

---

# 9. SDK readiness

## M4 — Engineering record deserialization accepts incomplete records

**Severity: Medium — confirmed validation defect**

See:

- [EngineeringRecordJson.cs, lines 39–58 (line 39)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.IO/EngineeringRecordJson.cs#L39)
- [EngineeringRecords.cs]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Telemetry/EngineeringRecords.cs)

I supplied this incomplete header:

```
{
  "schemaVersion": 1,
  "runId": "r",
  "modelRevision": "m",
  "solverConfigurationId": "s"
}
```

The SDK accepted it and silently supplied:

```
"worldDatumMetres": [0, 0, 0]
```

I then supplied this step:

```
{
  "snapshot": {
    "timeSeconds": 0.01
  }
}
```

The SDK accepted it and generated default values including:

- Sequence zero.
- Start time zero.
- Topology revision zero.
- Level A fidelity.
- Empty engineering channels.

This matters because a missing datum can materially change angular impulse interpretation. Missing fidelity and revision information can also affect replay provenance.

The SDK should distinguish omitted mandatory data from deliberately supplied zero-valued data.

## Additional checkpoint validation concern

[EngineeringSimulationClock.cs, lines 44–57 (line 44)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Operations/EngineeringSimulationClock.cs#L44) validates that the next nominal boundary is in the future.

I confirmed that a checkpoint with epoch zero, accepted time zero, a 1 ms nominal step and `NextNominalTick = 1000` is accepted.

Such a checkpoint permits the next numerical boundary to be one second away.

This is a robustness risk when accepting externally reconstructed checkpoints. The existing capture-and-restart workflow behaves correctly under its tested assumptions.

## M6 — Different certificate publication policies

The comparison fallback validates the rounding-inclusive enclosure explicitly:

[ExactCoulombComparison.cs, lines 204–216 (line 204)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombComparison.cs#L204)

The working-set and sliding branches use different calculations:

- [ExactCoulombCertificate.cs, lines 217–268 (line 217)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombCertificate.cs#L217)
- [ExactCoulombCertificate.cs, lines 441–469 (line 441)]\(C:/DEV1/QuantumDynamixLib/QuantumDynamix.Physics/ExactCoulombCertificate.cs#L441)

The precise roles of radius, diameter, component rounding and vector rounding differ between these paths.

I have confirmed this inconsistency in the implementation. I have **not** demonstrated a production input that receives an invalid certificate as a result.

Before stable qualification, the acceptance contract should explicitly specify which quantity each branch must bound and include adversarial tests around those boundaries.

## M7 — XML documentation coverage

The Release documentation build successfully produced:

- `QuantumDynamixLib.dll`
- `QuantumDynamixLib.xml`
- `QuantumDynamix.Mathematics.dll`
- `QuantumDynamix.Mathematics.xml`

The build produced **878 distinct CS1591 missing XML documentation warnings**.

This matters for the intended development model because the future application owner will use compiled DLLs, XML documentation, and IntelliSense to discover and understand the SDK.

The highest-priority documentation should cover:

- Coordinate frames.
- SI units.
- Valid input ranges.
- Numerical limitations.
- Failure statuses.
- Contact-result interpretation.
- Ownership and mutability.
- Cancellation.
- Sampled versus continuously verified results.

There is no need to document every trivial member before continuing exploratory development. The engineering-facing public contracts should be completed before stable distribution.

---

# 10. Milestone completion assessment

I assessed milestone completion according to the implemented capabilities and independently observed behavior.

| Milestone                                           | Independent assessment                                                    |
| --------------------------------------------------- | ------------------------------------------------------------------------- |
| **M1 — Computational Performance Foundation**       | Substantially complete within its historical scope                        |
| **M2 — Advanced Computational Geometry**            | Substantially implemented, requires numerical stabilization               |
| **M3 — Inverse FVD**                                | Substantially implemented                                                 |
| **M3.1–M3.3 — Reconstruction and refinement**       | Functional within tested domains, broader numerical qualification remains |
| **Alpha 3 — Consolidated engineering capabilities** | Credible prerelease implementation                                        |
| **Beta checkpoint**                                 | Valuable integration checkpoint, incomplete qualification                 |
| **B1 — Contact formulation research**               | Complete for the original archived research scope                         |
| **B2 — Frozen entrance verification**               | Complete for the original research scope                                  |
| **B2.1 — Resultant refinement**                     | Independently reproduced for both archived inputs                         |
| **A1 — Architecture review**                        | Completed review, implementation remains separate                         |
| **Managed performance refinement**                  | Meaningful improvement with substantial remaining bottlenecks             |
| **M4 — Physics and vehicle mechanics**              | **Partially complete**                                                    |
| **M5 — High-level SDK**                             | Suitable for limited commencement after stabilization                     |
| **M6 — Production computation**                     | Incomplete                                                                |
| **M7 — Beta qualification**                         | Blocked                                                                   |
| **M8 — Stable release**                             | Not ready                                                                 |

## M4 detailed assessment

| Phase                                   | Status                                         |
| --------------------------------------- | ---------------------------------------------- |
| M4.1 — Independent entrance research    | Complete for archived inputs                   |
| M4.2 — Production contact certification | Blocked                                        |
| M4.3 — Continuous contact and events    | Partial                                        |
| M4.4 — Curved-course qualification      | Blocked                                        |
| M4.5 — Route-aware kinematic placement  | Implemented within restricted domain           |
| M4.6 — Hierarchical vehicle mechanics   | Partial                                        |
| M4.7 — Independent wheel rolling        | Implemented for declared continuous engagement |
| M4.8 — Compliant contact and traction   | Foundation only                                |

I would not assign a percentage to overall completion. The remaining tasks have substantially different mathematical difficulty and engineering significance.

---

# 11. Prioritized remediation roadmap

The following is my recommended order of work for owner review. No changes have been implemented.

## Priority 1 — Correct independently reproduced numerical failures

Address:

- Rational arc-length integration failure.
- Constant spline degeneracy.
- Translation sensitivity of derivatives.
- Coincident stop and boundary handling.
- Missing mandatory engineering record data.

These problems are independently reproducible and have relatively clear acceptance criteria.

They should be addressed before making the affected functionality easier to consume throughout the application.

## Priority 2 — Stabilize physical impulse accounting

Investigate the rotating spherical-joint cases discovered during this audit.

Establish qualification evidence for:

- Correct acceleration compatibility.
- Physical joint impulses.
- Wheel–rail reaction convergence.
- Numerical correction magnitude.
- Angular momentum.
- Kinetic energy.
- Artificial contact separation.

This should be resolved before trusting representative load predictions.

## Priority 3 — Complete production entrance admission

Preserve:

- The existing rigid Coulomb model.
- Original contact rows.
- Exact arithmetic.
- Outward interval arithmetic.
- Existing publication limits.
- Existing work limits.

Investigate production applicability of the independently verified paired-load and lateral-slip restrictions.

Require successful admission for both original fixtures before extending the claim to smaller steps and shared bogies.

Explicitly address the comparison-row capacity limitation.

## Priority 4 — Establish continuous contact coverage

Complete independent validation of:

- Contact branch identity.
- Overlapping patch ownership.
- Event localization.
- Guide and upstop transfers.
- Simultaneous engagement and release.
- Geometry uncertainty.
- Contact exclusion over complete time intervals.

Then proceed to representative curved-course trajectories.

## Priority 5 — Continue the restricted high-level SDK work

A limited M5 Level A/B implementation remains reasonable once the directly relevant numerical defects have been stabilized.

The first application-facing workflow should remain within the previously established fixed-route scope.

It should expose failure and qualification status clearly and avoid representing kinematic results as validated physical wheel loads.

## Priority 6 — Production performance and release preparation

Once the admitted computations are correct:

- Profile accepted representative workloads.
- Optimize proof and geometry costs.
- Reduce repeated fitting and assembly allocations.
- Complete high-value XML documentation.
- Strengthen API compatibility verification.
- Establish reproducible end-to-end performance profiles.
- Repeat qualification against the exact intended release binaries.

---

# 12. Final recommendation

## Should development proceed?

**Yes, with targeted stabilization before broader expansion.**

I would retain the current architecture, C# implementation, managed numerical strategy, and independent verification work.

I would also retain the existing Level C qualification requirements.

The library has reached a stage where the greatest engineering value comes from resolving specific discrepancies between mathematical intent, implementation behavior, and published results.

### Recommended development decisions

| Activity                                                     | Recommendation                |
| ------------------------------------------------------------ | ----------------------------- |
| Continue developing QuantumDynamixLib                        | **Proceed**                   |
| Begin learning and consuming the compiled SDK                | **Proceed**                   |
| Continue Level A/B application experiments                   | **Proceed with restrictions** |
| Expand the high-level SDK                                    | After targeted stabilization  |
| Continue Level C research                                    | **Proceed**                   |
| Claim Level C production qualification                       | **Do not proceed**            |
| Rely on representative wheel loads for engineering decisions | **Do not proceed**            |
| Rewrite the SDK in another language                          | Unjustified                   |
| Weaken numerical tolerances                                  | Unjustified                   |
| Publish a stable 1.0.0 SDK                                   | Premature                     |

The strongest finding is that the original Level C entrance problem appears mathematically tractable under the existing acceptance criteria. The independent proof provides concrete evidence for that conclusion.

The most urgent newly discovered issues are the rational arc-length failure and the spherical-joint physical impulse discrepancy.

**My recommendation is a focused stabilization effort addressing those findings, followed by continued M4 qualification and a carefully restricted M5 implementation.**

---

## Audit integrity and limitations

- No production source files were modified.
- No tests were edited.
- No qualification requirements were weakened.
- No dependencies or project settings were changed.
- No commits, branches or worktrees were created.
- Build, benchmark and verification outputs were generated within the authorized repository directory, including isolated `artifacts/audit-d6cb8ae-*` directories.
- The working tree remained clean at completion.

This was a repository-wide engineering audit with targeted source inspection, independent analytical experiments and executable verification. It was not a formal proof of every production code path or an exhaustive external engineering validation. I did not complete representative Level C trajectories, validate against measured physical coaster data, or establish cross-platform performance equivalence. Those remain outstanding.