# ProjectPD mathematics handoff

The local package is `QuantumDynamix.Mathematics 0.1.1-functions.1`, targeting `net10.0`. The assembly identity is `QuantumDynamix.Mathematics, Version=0.1.0.0, Culture=neutral, PublicKeyToken=null`. A mathematics-only consumer needs the companion DLL and the .NET 10 runtime. A consumer that also uses engineering types needs the SDK DLL from the same candidate. The existing Phase B artifact remains the package for the current ProjectPD pin.

## Package and source

Within the SDK checkout, the package is at `artifacts/function-expansion/feed/QuantumDynamix.Mathematics.0.1.1-functions.1.nupkg`. Its `.sha256` sidecar identifies the exact NuGet payload. The completed qualification record also lists the DLL, XML and source-manifest hashes, the base Git revision, the toolchain, and the results of compatibility and package-only smoke tests. The manifest records exact source bytes for an uncommitted working tree build. The base Git revision alone identifies the published Alpha 3 source.

Use an isolated NuGet cache to evaluate the new package. When integration is approved, use a single selected version of the assembly in a process and restore the matching SDK pair for any consumer of the engineering assembly. Previously compiled SDK consumers are qualified in the recorded fixtures. ProjectPD's application build and runtime behavior are part of its subsequent integration.

## Verified local build

- Package SHA-256 `0d20fd780f8312d77fb14ef786ea900f23f0d2a27ea50ca32515583faedbf292`.
- Packaged DLL SHA-256 `502f15682fd029171cc9df4f464bee2f34bac3eccb9c400a469899d1800466b0`.
- Production source manifest SHA-256 `e246d914b57cee31d79220b1fb547b2ca44b2611f0e415b0eae1f613d3e60bb0`.
- Base Git revision `b967c754c35e13d960a9de9995ef26e89d2e6f6a` and .NET SDK `10.0.404`.
- Debug and Release each passed 759 cases. The precompiled Alpha 2 and Alpha 3 suites passed 624 and 724 cases with the new pair.
- The original Alpha 3 SDK with the new companion passed the same 724 precompiled cases.
- The 17 precompiled consumers matched, including 10 legacy geometry fingerprint rows. Existing reflected Alpha 1, 2, and 3 entries were retained.
- The updated API has zero new XML documentation warnings. Fourteen handbook examples and two standalone mathematics package examples ran.

## Function selection

Both `MathEasingKind` and SDK `EasingKind` use the following persisted values.

| Values | Presets |
| --- | --- |
| 0 to 4 | Linear, Quadratic, Cubic, Quartic, Quintic |
| 5 to 8 | Sine, Cosine, Plateau, Custom |
| 9 to 13 | Exponential, Circular, Back, Elastic, Bounce |
| 14 to 16 | CubicSmoothstep, QuinticSmootherstep, SmoothShoulder |

`In`, `Out`, and `InOut` remain 0, 1, and 2. The three endpoint-flat presets use their symmetric full curves for each direction. Sine and Cosine retain separate identifiers with the same legacy curve.

| Shape | Authoring parameters and defaults |
| --- | --- |
| Exponential | Rate `10*ln(2)`, range [0, 64]. Zero gives a line. |
| Circular | Direction only. One endpoint or the InOut midpoint has a singular derivative. |
| Back | Coefficient 1.70158, range [0, 64]. InOut applies a branch multiplier of 1.525. |
| Elastic | Damping `10*ln(2)` and branch period 0.3. Each is in [1/64, 64]. The tuning factory defaults to Out. |
| Bounce | Direction only. Four prescribed parabolas with slope jumps. |
| Plateau | Hold start 0.25, hold end 0.75, and value 0.5. Require 0 < start < end < 1 and 0 < value < 1. |
| Rise-Hold-Fall | Rise end 0.25 and fall start 0.75. Require 0 < rise end ≤ fall start < 1. |
| Polynomial | Ordered list of coefficients for powers of argument minus domain minimum. |
| Cubic and quintic Hermite | Endpoint values and slopes. Quintic also takes endpoint second derivatives. Supply derivatives in the domain's units. |
| Constant and Step | Domain and value, or an interior jump with before and after values. |
| Custom, piecewise, composition | Caller evaluator, contiguous pieces, or outer and inner functions with contact certificates when needed. |

The mathematical reference gives formulas, differences from the conventional animation easing formulas, analytical derivatives, and C# engineering examples. [Mathematical functions](MathematicalFunctions.md)

## API and evaluation contracts

`MathFunction` is the public facade for package-only consumers. Its methods construct transitions, envelopes, constant and step functions, polynomial and Hermite functions, custom functions, and piecewise or composed functions. `Remap` adapts a function to another domain and applies amplitude, offset, and optional reversal. `Evaluate` returns a `MathJet`. `Minimum`, `Maximum`, `Category`, and `Breakpoints` expose the domain, mathematical purpose, and interior join coordinates.

The SDK keeps `IScalarFunction`, `ScalarJet`, `EasingFunction`, `FunctionSegment`, and `ScalarTimeline`. It adds the parameterized easing factories, `ScalarFunctions` algebraic factories, and `FunctionDiagnostics`. Time and distance are still the engineering timeline domains. Scalar functions can use arbitrary finite domains.

The assembly retains its existing friend-assembly model for `QuantumDynamixLib` and `PD.Geometry`. Existing named kernels and constructor signatures are retained. The same `IKernelFunction` and `KernelJet` contracts support extended easing kernels, algebraic functions, composition, and value enclosures. Application integration can call the public facade directly. A custom callback supplies analytic derivatives and sided limits. For a composition with an opaque inner function, the author certifies where it crosses, touches, or stays on each outer breakpoint.

Check `DerivativeOrder` before reading derivatives. A jump or singular point may produce a value without derivatives. After remapping, derivatives are per new argument unit. `DiagnoseContinuity` returns sided agreement and available orders at each breakpoint. `Enclose` returns a conservative range when the implementation can establish one. `DiagnoseRange` distinguishes verified containment, a concrete violation, and an unresolved result. Enclosures can be wider than the actual extrema. User-defined functions may require a separately supplied conservative range for engineering proofs.

### C# example

~~~csharp
using QuantumDynamix.Mathematics;

MathFunction easing = MathFunction.Back(2, MathEasingDirection.Out);
MathFunction curve = easing.Remap(0, 4, scale: 3, offset: 1);
MathJet sample = curve.Evaluate(2);
Console.WriteLine($"Value {sample.Value:F3}");
if (sample.DerivativeOrder >= 1) Console.WriteLine($"Slope {sample.FirstDerivative:F3}");
Console.WriteLine(curve.DiagnoseRange(1, 4).Status);
~~~

## Guidance for proposed application editors

Store the stable numeric kind, direction, explicit parameter values, domain, scale, offset, and reversal with the authored profile. Label the domain and derivative units in the editor. Keep the preset category visible so a rise-hold-fall envelope, a normalized transition, and a step can be selected deliberately. Validate parameter ranges by constructing the selected math function.

Sample the package at arbitrary points for preview and diagnostics. Include exact breakpoint coordinates and draw separate sided samples. Draw a jump as a discontinuity in the plotted curve. Omit unavailable derivatives from the corresponding derivative trace. Auto-fit the value axis to allow overshoot. Show the requested acceleration as a profile value. A separate achieved-acceleration trace can use the physical model results when those results are available.

For a parameter editor, expose the supported bounds and defaults above. Display analytic continuity and containment results separately from the sampled preview. A sampled trace can help inspect a shape. It cannot certify an engineering range, continuity requirement, or solver constraint. Keep preview layout, visual controls, and application persistence in ProjectPD.
