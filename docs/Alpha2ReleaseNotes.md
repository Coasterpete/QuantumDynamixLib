# QuantumDynamixLib 1.0.0 Alpha 2 — Advanced Computational Geometry

`v1.0.0-alpha.2` is a pre-release of the standalone MIT-licensed C#/.NET 10 engineering SDK. It adds FP64 tools for building, editing, tessellating, and analyzing coaster geometry. Deploy the matching engineering and mathematics DLLs together.

## Editable computational geometry

- Immutable scalar and spatial B-spline and NURBS editing, including shape-preserving knot insertion and refinement, Bézier extraction, splitting, trimming, and open-curve degree elevation.
- Approximate knot removal and degree reduction with conservative positional error bounds, sided witnesses, and unresolved-interval diagnostics.
- Affine transformations, endpoint matching and joining, and C0–C3 and G0–G2 continuity diagnostics.

## Tensor-product surfaces

- B-spline and NURBS surfaces with independent parameter axes, analytical partials through second order, oriented normals, fundamental forms, and principal, Gaussian, and mean curvature.
- Isoparametric curve extraction and supported knot insertion and subdivision along open axes.
- Sided evaluation at repeated knots, periodic evaluation, and explicit diagnostics for degenerate tangent frames. Periodic degree changes, seam-knot edits, and periodic-axis surface edits remain restricted.

## Procedural geometry

- Conservative adaptive curve and surface tessellation, indexed FP64 triangle meshes, and chunk-local FP32 conversion with rounding-error bounds.
- Configurable rail and spine sweeps, section transitions, and repeated ties and connection geometry with reusable placement transforms.
- Revision-aware incremental publication, stable chunks, reuse of unaffected geometry, and rejection of superseded results.

## Spatial analysis

- Interval curve length and surface area with numerical integration error estimates.
- Conservative span and patch bounds, deterministic BVH construction and refitting, and batched overlap queries.
- Globally bracketed distance queries, sided closest-point witnesses, supported exact intersection classifications, and toleranced candidates for general spline intersections.
- Static geometric clearance with configurable uncertainty, explicit pair exclusions, and reported coverage and witnesses.

## Qualification

Windows x64 Debug and Release each passed **624** release-scope tests, including all **583** published Alpha 1 cases. The exact DLL pair shipped with the SDK passed all **624** again. Full-checkout runs passed **637** tests, including 13 pending vehicle cases outside the release scope. All **2,642** reflected Alpha 1 public API entries and both assembly identities were retained. Ten legacy geometry fingerprints matched using an Alpha 1-compiled consumer, and all three independent developer examples compiled and ran with the distributed DLLs. XML generation reports **772 existing warnings** and **zero new public API documentation warnings**. Alpha 2 adds zero production dependencies.

On the 5,000 m synthetic fixture, full generation produced **47,920 vertices**, **65,824 triangles**, and **3,177 repeated instances**. Full generation took **157.58 ms median / 164.84 ms p95** and allocated at most **74.30 MB**. The incremental spine edit reused **268 chunks**, took **21.62 ms median / 37.47 ms p95**, and allocated at most **23.95 MB**. It was about **7.29× as fast at the median** and allocated **67.8% fewer managed bytes** at the measured maximum. Peak working set for the benchmark process was **121.9 MiB**.

The measurements used a Core i7-14700KF on Windows x64, Release .NET 10, one logical processor, defined varying-curvature and banking fixtures, and 12 measured runs per track operation. The comparison applies to the defined spine edit with eligible chunk reuse. The separate varied-curvature FVD replay measured **156–356 ms p95**, above its 50 ms objective.

## Known limitations

- Physical track sweeps report sampled deviation unless the caller supplies a conservative sweep bound. Independently authored surfaces require an explicit stitching policy.
- General exact spline intersection topology remains incomplete. Some queries return toleranced candidates and unresolved coverage.
- Periodic editing follows the restrictions documented for curve seams and surface axes.
- Static clearance covers geometric screening. Dynamic articulated-train clearance, pending advanced vehicle mechanics, and production GPU integration are outside Alpha 2.
- Windows x64 is the qualified platform. Linux, macOS, and other architectures are unqualified. Existing XML documentation warnings remain.
- The SDK is an engineering library without a GUI or desktop application. It has no safety certification or real-world ride-control qualification.

## Developer resources

[Editable spline and surface methods](M2SplineGeometry.md) · [Geometry and clearance guide](Alpha2Geometry.md) · [C# developer reference](Alpha2DeveloperReference.md) · [Benchmarks](Alpha2Benchmarks.md) · [Qualification record](Alpha2Qualification.md) · [SDK distribution](SDKDistribution.md)
