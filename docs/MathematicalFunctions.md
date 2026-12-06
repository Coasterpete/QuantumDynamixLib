## Mathematical functions and engineering profiles

The mathematics assembly owns FP64 evaluation, analytic derivatives, and conservative enclosures. Use `MathFunction` with only QuantumDynamix.Mathematics.dll. Use `EasingFunction`, `RiseHoldFallEnvelope`, `CustomFunction`, and `ScalarFunctions` when binding the same mathematics to engineering profiles in QuantumDynamixLib.dll.

### Function families

A normalized transition runs from zero to one on [0, 1]. Its interior values can leave that interval. An envelope rises from zero and returns to zero. General scalar functions use the caller's finite domain. A Step takes its after-value at its breakpoint. The two sided limits are available separately. A jump has no two-sided derivative.

The stable easing identifiers in both assemblies are Linear 0, Quadratic 1, Cubic 2, Quartic 3, Quintic 4, Sine 5, Cosine 6, Plateau 7, Custom 8, Exponential 9, Circular 10, Back 11, Elastic 12, Bounce 13, CubicSmoothstep 14, QuinticSmootherstep 15, and SmoothShoulder 16.

For a base incoming branch f(u), Out is 1 - f(1 - u). InOut is f(2u)/2 through the midpoint and 1 - f(2 - 2u)/2 afterward. Sine and Cosine keep their separate legacy identifiers and share 1 - cos(pi*u/2). The powers use u to the first through fifth powers. The three independently selectable endpoint-flat presets use the same full-interval curve for each direction.

    S3(u) = u^2 * (3 - 2u)
    S5(u) = u^3 * (10 - 15u + 6u^2)
    S7(u) = u^4 * (35 - 84u + 70u^2 - 20u^3)

Respectively one, two, and three derivatives vanish at both ends. Plateau uses S7 shoulders to connect zero to an intermediate hold value and then to one. Its defaults are hold start 0.25, hold end 0.75, and hold value 0.5. Rise-Hold-Fall uses S7 to reach one at the rise end and return to zero after the fall start. Its defaults are 0.25 and 0.75.

### Exponential, Circular, Back, Elastic, and Bounce

Exponential In is (exp(k*u) - 1)/(exp(k) - 1). At k = 0 it is linear. The default k = 10 ln(2), approximately 6.931471805599453. The supported range is [0, 64]. The derivative of order n from one through three is k^n exp(k*u)/(exp(k) - 1) on the In branch. The evaluator uses a stable exponential difference near zero. Both endpoint values follow continuously from the formula.

Circular In is 1 - sqrt((1 - u)*(1 + u)). It is evaluated as u^2/(1 + r) with r = sqrt((1 - u)*(1 + u)). Its first three derivatives are u/r, 1/r^3, and 3u/r^5. At r = 0 the value remains finite and the derivative order is zero. Close to that endpoint, overflow can shorten the finite derivative prefix.

Back In is u^2*((1 + b)*u - b). The default b is 1.70158 and its supported range is [0, 64]. InOut multiplies b by 1.525 inside its two branches. For b > 0 the In branch has an undershoot at u = 2b/(3*(1 + b)). The Out branch reflects that undershoot into overshoot.

    ElasticOut(u) = (1 - exp(-d*u)*cos(w*u)) / D
    w = 2*pi/p
    D = 1 - exp(-d)*cos(w)

Elastic defaults to damping d = 10 ln(2) and period p = 0.3. Each ranges from 1/64 to 64. Period is measured within the normalized branch. InOut evaluates each branch over half the caller's interval, so a branch period p corresponds to p/2 of the whole interval. The parameterized Elastic factory defaults to Out. The generic preset constructor retains its In default. The derivatives are obtained by differentiating the damped cosine. For example, Out slope is exp(-d*u)*(d*cos(w*u) + w*sin(w*u))/D. Elastic may overshoot and has a finite nonzero slope at some joins with a hold.

Bounce is defined from the Out branch. In each panel, value is (121/16)*(u - center)^2 + floor. The panel boundaries are 0, 4/11, 8/11, 10/11, 1. The centers are 0, 6/11, 9/11, 21/22. The floors are 0, 3/4, 15/16, 63/64. The local slope is (121/8)*(u - center), the second derivative is 121/8, and the third derivative is zero. The intermediate joins share a value of one and have different sided slopes. Bounce has fixed coefficients.

Easings.net supplies the conventional shape reference. Its Exponential and Elastic presets use special endpoint cases with different interior normalization. The SDK's continuous normalization changes interior values and endpoint limits. Elastic also uses the same configurable branch period in every direction. Use the SDK formulas above when reproducing stored engineering profiles. The reference is available at https://easings.net/.

### Polynomials, Hermite constraints, and composition

Polynomial coefficients are supplied in ascending powers of x - minimum. Cubic Hermite constrains endpoint values and slopes. Quintic Hermite additionally constrains both endpoint second derivatives. Derivatives supplied to the Hermite factories use the caller's argument units. If h is the domain width, normalized endpoint slopes are h*v and normalized second derivatives are h^2*a.

For cubic Hermite let y0 and y1 be endpoint values, s0 and s1 the normalized slopes, and delta = y1 - y0. Its coefficients are y0, s0, 3*delta - 2*s0 - s1, and -2*delta + s0 + s1. For quintic use coefficient a0/2 in degree two. Let P, V and A be the residual endpoint value, slope, and second derivative after the degree-two part. The remaining three coefficients are 10P - 4V + A/2, -15P + 7V - A, and 6P - 3V + A/2. Inputs that cannot yield finite coefficients are rejected.

For y = offset + scale*f(u) and a linear map u(x), derivative order n multiplies f's derivative by scale*(du/dx)^n. Reversal exchanges Left and Right and changes the sign of odd orders. The point value follows the source point under reversal. Numeric remapping rejects intervals that merge published source breakpoints. Use the explicit sides to inspect a join or step.

    (f(g))'   = f' g'
    (f(g))''  = f'' (g')^2 + f' g''
    (f(g))''' = f''' (g')^3 + 3 f'' g' g'' + f' g'''

Composition preserves the outer domain. It resolves breakpoint crossings on supported monotone partitions, including separate crossings of nonmonotone inner functions. A touch approaches the same side from both directions. A plateau at the outer breakpoint uses the outer point value throughout the plateau. For a caller-defined inner function or unsupported partition, provide complete CompositionContact certificates. They state which side the inner function approaches or whether it remains on the breakpoint. The resolver checks coordinate consistency. The caller certifies every contact and interval approach. Missing or unresolved contacts require explicit data.

### Reading derivatives and engineering bounds

ScalarJet and MathJet report a finite value plus the available prefix of analytic derivatives through order three. Read DerivativeOrder before using an optional derivative. A singularity, a discontinuity, an unrepresentable derivative, or an unavailable derivative from a callback can shorten that prefix. Composition only uses derivative information supported by the available analytic inputs and known local behavior.

FunctionDiagnostics.Continuity compares the point value and sided limits at interior breakpoints. Use absolute tolerances in the units of each order. Minus one denotes a value discontinuity. A lower reported order can also mean that a derivative needed for comparison is unavailable. Enclose yields a conservative value range for supported shapes. A range diagnostic can establish containment, report a violating coordinate and side, or report Unresolved. The latter includes opaque callbacks and enclosures too wide to prove containment.

Time-authored profiles use seconds and distance-authored profiles use metres. Use ProfileKinematics.ToTimeDerivatives with the solved station rate, acceleration, and jerk for a time jet derived from a spatial profile. A bounded value does not establish acceptable acceleration, jerk, braking limits, or speed. Validate the continuity and derivative orders needed by the selected solver and supply conservative range data for opaque acceleration functions. An achieved track-device acceleration follows the force limits and other loads. It can differ from the requested profile that drives a prescribed trajectory.

## Compilable mathematical function examples

### Prescribe a launch ramp and inspect onset

~~~csharp
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

var shape = new EasingFunction(EasingKind.SmoothShoulder);
var ramp = FunctionSegment.Transition(0, 2, 0, 4, shape);
var profile = new ScalarTimeline(ProfileDomain.Time, [ramp]);
ScalarJet a = profile.EvaluateAtTime(21, 20);
Console.WriteLine($"Request {a.Value:F3} m/s²");
Console.WriteLine($"Onset {a.FirstDerivative:F3} m/s³");
~~~

The ramp requests 2 m/s² at one second into its local interval. Its first derivative is 4.375 m/s³. A force-limited device can achieve a different acceleration.

### Inspect both sides of a composed breakpoint

~~~csharp
using QuantumDynamix.Mathematics;

MathFunction step = MathFunction.Step(0, 1, 0.5, 2, 5);
MathFunction input = MathFunction.Polynomial(0, 1, [0.6875, -1, 1]);
MathFunction curve = MathFunction.Compose(step, input);
foreach (double x in curve.Breakpoints)
{
    double left = curve.Evaluate(x, MathEvaluationSide.Left).Value;
    double right = curve.Evaluate(x, MathEvaluationSide.Right).Value;
    Console.WriteLine($"{x:F2}  left {left:F1}  right {right:F1}");
}
~~~

The first crossing at 0.25 goes from 5 to 2. The second crossing at 0.75 goes from 2 to 5. This example needs only QuantumDynamix.Mathematics.dll.
