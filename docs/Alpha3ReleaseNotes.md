# QuantumDynamixLib 1.0.0 Alpha 3

Consolidated Rapid Engineering Development

Alpha 3 is a standalone MIT-licensed C# and .NET 10 engineering SDK. The release contains the matching engineering and mathematics DLLs, their XML documentation and dependency manifests, the developer handbook, and independent C# examples. The separately developed QUANTUM DYNAMIX desktop application is intended to consume the SDK through its public API. [GitHub pre-release](https://github.com/Coasterpete/QuantumDynamixLib/releases/tag/v1.0.0-alpha.3)

## Engineering additions

- Reusable deterministic dense and sparse numerical solvers, rank and residual diagnostics, bounded nonlinear least squares, and constrained optimization with a separate feasibility result.
- Time- and distance-authored inverse specific-force reconstruction, independently sampled spline fit verification, hybrid region states and revisions, and bounded endpoint and circuit optimization.
- Vehicle assembly with explicit world-state precision failures, prescribed-path motion and track devices, branch-constrained articulated placement, stationary-rail Coulomb impulses, axial suspension, and accepted-state point telemetry.
- Continuous interval-based dynamic clearance for supported envelope motion, deterministic ride operations and moving-track carriage, section sweeps and terrain-relative supports, and preliminary linear-elastic truss and frame analysis.
- Opt-in analytic trajectory primitives and tools-only DirectX 12 and Vulkan feasibility experiments evaluated against authoritative FP64 CPU results.

## Qualification boundaries

The qualification record states the tested fixtures, runtime, regression counts, numerical limits, and missed performance objectives. Use the matching DLL pair and the per-feature acceptance contract. General nonlinear search outcomes do not certify global infeasibility, sampled fit verification covers its stated probes, and physical sweep clearance requires a conservative geometric and motion enclosure.

The release reuses contact geometry and matrix factors within a step and validated integration state in the prepared FVD preview. The qualified eight-chassis pull and varied 100 m previews run faster and still exceed their real-time and 50 ms p95 objectives, respectively. [Matched performance measurements](Alpha3PerformanceRefinement.md) · [Optional GPU integration recommendation](Alpha3GpuIntegrationRecommendation.md)

Level B uses caller-supplied wheelbase branches and prescribed axle geometry. Level C covers explicitly declared smooth stationary rail patches and a single Coulomb coefficient for the stick disk and sliding limit. Articulated contact remains slower than real time and wider multi-wheel train assemblies remain unqualified. Closed-loop and moving-rail contact dynamics remain outside the qualified scope.

Prepared varied-curvature FVD remains above the 50 ms p95 objective. Structural analysis is preliminary. Windows x64 is the qualified platform. The SDK is not safety-certified engineering or real-world ride-control software.

GPU measurements apply to the tested kernels, devices, inputs, and precisions. The production DLLs use the CPU path. Production GPU integration requires separate approval. Tested FP32 curve derivatives exceeded the qualification limit. Device-loss recovery and asynchronous revision handling remain unqualified. [Feasibility results](Alpha3ZenithComputeFeasibility.md) · [Integration recommendation](Alpha3GpuIntegrationRecommendation.md)

[Programming handbook](Alpha3DeveloperHandbook.md) · [Vehicle simulation and clearance](Alpha3VehicleSimulationAndClearance.md) · [Qualification and measurements](Alpha3Qualification.md) · [SDK distribution](SDKDistribution.md)
