# Editable spline geometry and tensor-product surfaces

Spatial positions are in metres in a right-handed coordinate system. Derivatives use the original spline parameters. They become station derivatives only when the corresponding parameter is station. Curves, grids, and edit results own their data. An application can keep the original definition and replace its reference when an edit succeeds.

## Edit a rational curve

`SplineCurveEditing` accepts both `SplineCurve3d` and `ScalarSpline`. This example constructs a 3 m quarter circle, inserts an interior knot, and gets both pieces of the circle. Knot values use the parameter domain [0, 1].

~~~csharp
using System;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;

var arc = SplineCurve3d.Clamped(
    [new Vector3d(3, 0, 0), new Vector3d(3, 3, 0), new Vector3d(0, 3, 0)],
    degree: 2, weights: [1, Math.Sqrt(0.5), 1]);

var refined = SplineCurveEditing.InsertKnot(arc, 0.25);
var (left, right) = SplineCurveEditing.Split(refined, 0.5);
Console.WriteLine(left.Evaluate(left.Maximum).Position.Length); // 3 m

var result = SplineCurveEditing.TryRemoveKnot(refined, 0.25, new(1e-9));
var selected = result.Curve ?? refined;
Console.WriteLine($"{result.Diagnostics.Status}, bound {result.Diagnostics.ConservativeUpperBound}");
~~~

### Exact edits

The SDK refines homogeneous controls `(w * P, w)` with Boehm's recurrence. A common weight scale preserves geometry. The SDK uses a local origin when supplied controls round-trip exactly under the shift. Insertions may raise multiplicity through degree plus one. Bézier extraction, splitting, and trimming preserve inward limits, including different values on the two sides of a full break. Split and trim yield clamped open curves over the selected original parameter intervals.

Open degree elevation extracts each nonempty span, elevates its homogeneous Bernstein coefficients, and reassembles by inverse insertion. Raising the degree by `r` increases original interior multiplicities by `r`. The SDK checks each inverse step by reinsertion. Extremely narrow domains, disparate weights, and coordinates near the range or resolution of FP64 can cause an edit to fail. Interior refinement, reversal, and remapping work for periodic curves. A direct control or weight edit must still satisfy the existing seam check.

An affine map changes spatial controls. Translation affects positions, and reflection reverses handedness. Reversing a curve exchanges sided limits and changes the sign of odd derivatives. A parameter remap multiplies each derivative by the corresponding power of the inverse scale. Remaps that collapse distinct knots fail.

### Approximate edits

Knot removal solves inverse insertion equations. Degree reduction fits one lower degree using pivoted QR on homogeneous Bernstein coefficients. Degree one is the lowest supported degree. Both operations require a candidate with positive finite weights before verification.

On common Bézier spans, write the curves as `A/W` and `B/V`. Their same-parameter difference is `(A*V − B*W)/(W*V)`. Outward-rounded interval arithmetic encloses the numerator's Bernstein coefficients and a positive lower bound for the denominator product. The maximum coefficient norm bounds the numerator on the whole span. Dyadic subdivision tightens inconclusive span bounds. Every span must pass before the result exposes a candidate.

The tolerance is in metres for spatial curves and value units for scalar curves. The reported observed deviation is a sampled estimate with a sided parameter witness. An unresolved result can also provide a bound over its reported interval. The SDK checks cancellation and budget between bounded stages and during verification. A QR factorization already in progress completes before the next cancellation check.

### Continuity and endpoint operations

`CurveContinuity.Measure` compares supplied jets. Use `MeasureJoin` for the end of one curve and start of another. Position gap is in metres, tangent angle is in radians, and curvature vector is in inverse metres. C1–C3 use the caller's common parameter scale. G1 and G2 remain unresolved at a stationary tangent. A regular straight segment has a valid zero curvature vector.

`MatchEndpoint` keeps weights and solves for up to three controls of a clamped curve. On a short curve these controls can affect the opposite endpoint. Supply exact parameter derivatives or build the target from a tangent, curvature vector, parameter speed, and speed rate. `Join` requires equal degree, adjacent domains, and a common FP64 endpoint. At the welded knot use explicit sides to inspect continuity beyond the knot vector's guaranteed C0. `Extend` continues the terminal homogeneous Bézier polynomial when the new span has finite positive Bernstein weights. Frame alignment requires two poses. Their rotations determine roll.

## Evaluate a rational surface

Each axis owns its degree, knots, and interval. Grid index is `v * uCount + u`. This rational quarter-cylinder has radius 3 m and height 2 m.

~~~csharp
using System;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Surfaces;

double w = Math.Sqrt(0.5);
var cylinder = new SplineSurface3d(
    SplineSurfaceAxis.Clamped(3, 2),
    SplineSurfaceAxis.Clamped(2, 1),
    [new Vector3d(3, 0, 0), new Vector3d(3, 3, 0), new Vector3d(0, 3, 0),
     new Vector3d(3, 0, 2), new Vector3d(3, 3, 2), new Vector3d(0, 3, 2)],
    [1, w, 1, 1, w, 1]);

SurfaceJet3d jet = cylinder.Evaluate(0.5, 0.5);
var geometry = SurfaceGeometry.Evaluate(jet, new(1e-10, 1e-10, 1e-10));
Console.WriteLine(geometry.Curvatures?.MinimumPrincipal); // approximately -1/3 per metre

var ring = cylinder.ExtractIsoCurve(SurfaceDirection.V, 0.5);
Console.WriteLine(ring.Evaluate(0.5).Position.Z); // 1 m
~~~

`EvaluatePosition` omits derivatives. `Evaluate` computes available partials through total order two. Choose the U and V sides independently at repeated knots. Use `HasDerivative(1, 1)` to check whether the mixed partial is available.

The evaluator accumulates homogeneous numerator and denominator derivatives with the local polynomial U and V bases, then differentiates `w*S=A`. For example, `Suv = (Auv − wuv*S − wu*Sv − wv*Su)/w`. `SurfaceGeometry` orients the normal along `Su × Sv`. It builds the first form from first-partial dot products and the second form from normal projections of the second partials. A symmetric eigenproblem in an orthonormal tangent frame gives the signed principal curvatures. Reversing one axis reverses the normal and the signs of mean and principal curvatures. A degenerate frame or unavailable curvature leaves the original jet available.

Periodic axes use cyclic knots with simple seam knots and repeat the leading degree control lines and weights exactly. Call `WrapParameter` explicitly when needed. Knot insertion and subdivision operate along open axes. An isoparametric curve retains the other axis, including periodicity where applicable.

## Complexity and batches

An insertion blends at most a degree-sized neighborhood and copies an immutable net. Multi-knot refinement repeats the operation. Degree elevation and extraction scale with span count and refinement work. Dense QR reduction suits bounded jobs and costs more as the target control count grows. Verification charges fitting, Bernstein products, and subdivision against the work budget.

Caller-owned `EvaluateBatch` buffers avoid per-sample allocations at common degrees. Surface evaluation uses the `(p+1)(q+1)` active controls and two local basis evaluations. If a sample fails, preceding destination entries have already been written. Use independent destination buffers for concurrent batches.

The [benchmark consumer](../tools/M2GeometryBenchmark/Program.cs) exercises five non-straight weighted quintic fixtures with synthetic X extents of 500–5,000 m and a weighted 32 × 24 surface. It measures two-copy insertion and checks fingerprints for equivalent single and batch paths.

From the checkout root, build and run the DLL-reference consumer with:

~~~powershell
dotnet build QuantumDynamixLib.csproj -c Release
$sdk = (Resolve-Path './bin/Release/net10.0').Path
dotnet build tools/M2GeometryBenchmark/M2GeometryBenchmark.csproj -c Release --artifacts-path artifacts/m2/benchmark/current "-p:SdkBinaries=$sdk"
dotnet ./artifacts/m2/benchmark/current/bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll geometry 30
~~~

The CSV reports milliseconds and allocated bytes per invocation. The runner also reports peak process working set separately. To compile the same legacy curve workload against the published Alpha 1 DLLs, pass `-p:Alpha2Api=false` with the published DLL directory in `SdkBinaries` and run the compiled consumer with `legacy 30`. Reuse that executable with paired SDK DLLs to test binary compatibility.
