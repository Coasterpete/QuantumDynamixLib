# M4.S.1 — Computational geometry stabilization

December 12, 2026 · [Roadmap](DevelopmentRoadmap.md) · [Independent audit, H1 and M1](QuantumDynamixLib-Independent-Engineering-Audit-2026-12-12.md)

**M4.S.1 complete for the tested scope.** Both length APIs now return 1 m for the audit lines, 2 m within 1e−9 m for the doubled-back quadratic and π/2 m within 1e−9 m for the projectively scaled circles. The constant quintic has zero length, no defined tangent and no invertible station map. The translated straight quintic has exactly zero computed curvature at the tested offsets. M4.S.2–6 remain pending.

## Reproduction before production edits

The baseline was `d6cb8ae4f7416624421dd927cffda36238669cb1` on Windows x64, .NET 10.0.15. Release tests against the original implementation used public calls and analytical references. The initial 12 cases and then the expanded 17 cases failed. The 823 pre-existing Release regressions passed. The additional 1e−6 line case failed a tighter analytical partial-station comparison, although its original full length was within the default tolerance.

| Input | Original observation | Mathematical reference |
| --- | --- | --- |
| Unit line, weights (1, 1e−10) | Map exhausted quadrature after 615 evaluations | 1 m |
| Same line, second weight 1e−12, 1e−14, 1e−16 | Both APIs accepted 6.97607e−10, 6.97607e−12, 6.97607e−14 m respectively in 15 samples | 1 m each |
| Quintic, six copies of (0,1,0) | Speed 3.46945e−17 m per parameter unit at 0.3, integrated length 5.13254e−17 m | Both zero, tangent undefined |
| Quintic with controls (i/5, 1e9, 0) | Curvature 3.21865e−6 m⁻¹ at 0.1 | Zero |
| Quadratic X controls (0,1,0), weights (1,1e16,1) | 6.97846e−14 m | 2w/(1+w) m, rounding to 2 m |
| Unit quarter circle with projective scale 1e±30 | About 1.39521e−27 m in either direction | π/2 m |

The embedded 7- and 15-point rules can agree because neither sees a narrow endpoint layer. The doubled-back example passes even a perfect endpoint chord check. Its X velocity changes sign at the midpoint, so its length is twice the maximum X displacement.

## Implementation and mathematical basis

**Local coordinates.** For positive rational basis functions Rᵢ, ΣRᵢ = 1 and ΣRᵢ⁽ʳ⁾ = 0 for r > 0. [Scalar and spatial jets](../QuantumDynamix.Splines/Curves/SplineCurves.cs) sum (Pᵢ − O)Rᵢ⁽ʳ⁾ with O taken from the largest active basis value. Its own coefficient then multiplies zero, reducing sensitivity to cancellation in the dominant quotient derivative. Restore O for position only. Linear spatial positions retain their established two-term interpolation rounding for frame transport. Identical global controls bypass the derivative basis after parameter and side validation. Sided continuity still determines which rows are available. There is no minimum speed threshold.

**Degree one.** In local parameter t on [0,1], let D(t) = (1−t)w₀ + tw₁. The fraction along the segment is x(t) = tw₁/D(t). Its derivative w₀w₁/D(t)² is strictly positive. The full length is therefore the Euclidean control distance, regardless of weight ratio. For a partial interval [a,b] multiply that distance by (b−a)w₀w₁/(D(a)D(b)), evaluating normalized factors separately. This avoids subtracting two positions near the same endpoint. [Inversion](../QuantumDynamix.Geometry/ArcLengthMap.cs) starts with t = xw₀/(xw₀ + (1−x)w₁) and still checks the achieved station residual and error. A representable total length can have an unrepresentable requested inverse.

**Higher degrees.** [Shared integration](../QuantumDynamix.Geometry/CurveLengthIntegration.cs) operates separately on each sided knot interval. The positive denominator is a convex combination of the active weights. When their ratio exceeds two, or the outer quadrature nodes round onto an endpoint, restrict the local homogeneous spline by knot insertion. Repeated midpoint de Casteljau subdivision bounds the largest denominator by twice the smallest on each resulting panel. This one-binary-exponent conditioning target controls variation independently of sampled speed. It changes neither input admission nor the quadrature tolerance. A new [0,1] parameter on every panel retains layers narrower than one original-domain ulp. Integrating the derivative with respect to that local parameter already includes the change of variable. Global split coordinates serve only as optional inversion seeds.

The original Gauss–Kronrod depth applies within each panel. Each conditioned panel requires at least 15 speed samples, so the evaluation limit bounds the number of leaves and hence the number of binary splits. The implementation divides the absolute allowance across leaves and retains the relative allowance because lengths add without cancellation. Measurements also charge a shared sample count and observe cancellation. A full knot jump contributes no connecting segment. The map continues to reject possible jumps and nonadvancing stations.

**Independent geometric checks.** The two chords through the midpoint give a lower bound by the triangle inequality. The positive-weight control polygon gives an upper bound because knot insertion replaces edges by convex corner cuts, and refinement approaches the curve. The comparison includes the requested length budget and the existing quadrature roundoff scale of 50 machine epsilons applied to the local polygon. This allowance only affects the auxiliary comparison of rounded positions, especially on short partial spans. The integration and inversion tolerances are unchanged. Neither bound certifies the quadrature error.

**Failure and limits.** [CurveLength](../QuantumDynamix.Geometry/SplineMeasurements.cs) returns a non-complete status and no value on exhaustion, cancellation or numerical failure. Maps report convergence or arithmetic failures and reject zero-length spans. Zero speed still has no tangent. Analytic spans use no quadrature samples. Reported errors estimate integration only. Binary64 cannot recover coordinate differences lost when controls were authored, ensure representability of all higher derivatives or certify every high-degree oscillation. Conditioned panels require additional storage and work. No contact law, public signature, dependency or existing test tolerance changed.

## Verification

Final unfiltered runs of `dotnet test QuantumDynamixLib.sln -c Debug --no-restore` and the Release equivalent passed **846/846 each**, zero skipped, including 23 new cases. Debug took 2.063 minutes and Release 1.124 minutes. Both final pose file pairs were byte-identical to the fresh pair used in the independent checks below. Local logs and benchmark CSVs are in `artifacts/m4s1` with the `Verified` or `-verified` suffix.

The [adversarial tests](../QuantumDynamix.Tests/SplineStabilityTests.cs) use exact zero assertions for constants, retain a 1e−100 m line and exercise rational lines through 1e±200 and full spans with the smallest positive binary64 weight. The curved reference substitutes t = ku/(1−u+ku) into the rational quadratic unit circle, multiplying weight i by kⁱ without changing its image. The 1e−9 m curved comparisons are inside the default 1e−8 m absolute budget. Translated integer controls preserve the input differences exactly. The 3e−7 m position comparison allows rounding in three components near 1e9 m, while derivative and differential quantities are compared exactly. Coverage includes scalar and batch jets, repeated knots, periodic seams, cancellation, insufficient work, an adjacent-float domain and inverse refusal.

An intermediate run exposed a periodic rail query just beyond a knot. Restricting a very short prefix rounded its controls together even though the original speed was well resolved. The node-resolution test now uses the **authored knot span**. A short prefix of an ordinary span still integrates the original speed. A separate test requires the length 4 × (nextFloat(0.5) − 0.5) m even though the translated positions round together.

The existing [SDK inventory function](../tools/Alpha3Qualification/Compare-PublishedSdk.ps1) returned 7,333 entries for each local assembly pair with zero case-sensitive differences. Release SHA-256 values follow.

| File | SHA-256 |
| --- | --- |
| Baseline QuantumDynamixLib.dll | `59e20c920c9d78103f283328646a86a719ff8d69b5144e64215d0be314efa65d` |
| Candidate QuantumDynamixLib.dll | `625699816cd0cf4cd6acb1234ed7c5dc06785f869660de74b1088476604b8283` |
| QuantumDynamix.Mathematics.dll, both | `b4ee75a5e4e6aa43319df4667fd4c3d8253a6b9f317b718518d30fb01dd6c516` |

### Downstream evidence

Local-coordinate rounding changes the last bits of wheel-point coordinates and the assembled equation hashes. Preserve the original [B2.1 archives](B2FrozenEntranceContactVerification.md) and their scope. Fresh 1 ms captures from `FrozenEntrancePoseTests` and `ProductionEntranceDiagnosisTests` went to a new ignored directory using `QD_B2_POSE_DIRECTORY` and `QD_FROZEN_DIAGNOSTIC_DIRECTORY`. The independent [Python verifier](../tools/ContactVerification/verify_entrance.py) checked the matching pose and row digest before each solve. Both fresh inputs completed all 495 bases and passed the linear velocity, angular velocity and linear impulse research checks under the frozen limits.

| Payload | Fresh equation SHA-256 | Twice-rounded linear impulse radius (N·s) |
| --- | --- | ---: |
| Symmetric | `f4cd45eebc6fd8221f36cdfe318b34dab9e87047a350e3e95191cc5ef4de754a` | 1.851175e−12 |
| Eccentric | `91cb468405dbbc96191b00a44da38c4bb2f58d4c5b8997c4c700ad524e424f34` | 1.850950e−12 |

To reproduce the fresh-input comparison, run the two capture tests once with both variables pointing to the same fresh checkout-local directory. From the repository root run the following with Python 3.12, setting the directory to the new capture path. The ordinary archive command continues to verify its own manifest.

```python
import json, pathlib, sys
sys.path.insert(0, "tools/ContactVerification")
import verify_entrance as v
v.POSES = pathlib.Path("artifacts/m4s1/poses-capture")
for name in ("symmetric", "eccentric"):
    data = (v.POSES / (name + ".json")).read_bytes()
    rows = json.loads(data, parse_int=lambda x: -0.0 if x == "-0" else int(x))
    result = v.verify(rows, v.load_pose(name, rows), v.BASIS_BUDGET)
    print(name, result["tested_bases"], result["research_threshold_checks"])
    print(float(result["linear_impulse_refinement"]["twice_rounded_radius_N_s"]))
```

The diagnostic recovery path has the limitation identified in audit M5. Only its assembled inputs were used here. These checks do not qualify production admission, reaction attribution or continuous trajectories.

## Release performance and allocations

Rebuilt [M2GeometryBenchmark](../tools/M2GeometryBenchmark/Program.cs) with `Alpha3Api=true`, `M4Api=true` and `SdkBinaries` pointing first at the retained baseline and then at the candidate. Verified the copied SDK hashes. Both runs used the same Windows x64 host, .NET 10.0.15 and the benchmark's disabled tiered compilation. Run `current 30` and `kinematics 15` after each build. Exclude warmups. Pool 30 observations per nominal length (500, 1000, 2000, 3000 and 5000 m) for geometry and use 15 per kinematic operation. Times are median / nearest-rank p95 in milliseconds. Median allocated bytes per operation matched across builds.

| Operation | Baseline ms | Candidate ms | Bytes each |
| --- | ---: | ---: | ---: |
| 4,096 individual quintic jets | 2.607 / 2.883 | 2.444 / 2.867 | 0 |
| 4,096 batched quintic jets | 2.584 / 4.086 | 2.424 / 2.891 | 0 |
| Two knot insertions | 0.100 / 0.151 | 0.097 / 0.149 | 153,088 |
| Directed placement, 384 items | 15.866 / 19.515 | 11.860 / 12.847 | 132,096 |
| Reused bracket, 384 items | 15.826 / 16.696 | 11.923 / 13.037 | 116,736 |
| Wheel samples, 384 items | 144.731 / 146.586 | 103.359 / 105.891 | 38,664 |

Geometry peak working set changed from 52,125,696 to 52,195,328 bytes and kinematics from 51,429,376 to 51,650,560 bytes. Both placement operations and wheel sampling reported zero collections across all generations. The largest aggregate geometry checksum change was 9.32e−10 or less. The checksum combines different quantities and is only a workload fingerprint. Placement work stayed at 2,346 and maximum reported error changed from 5.20e−14 to 3.51e−14. Wheel work stayed at 384 with the same 2.13e−14 maximum error. Both hinge runs completed 361 and left 23 unresolved, indices 161–183, as recorded under M4.S.2.

This comparison covers existing workloads on one host. Tail latency varied between runs. It does not measure worst-case storage or latency of the additional rational conditioning path.
