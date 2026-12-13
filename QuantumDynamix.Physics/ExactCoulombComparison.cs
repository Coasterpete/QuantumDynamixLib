using System;
using System.Linq;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

internal sealed partial class ExactCoulombCertificate
{
    // The B1 comparison proves existence and encloses all solutions of the original
    // frozen equations, including mixtures of sticking and sliding. A trial velocity
    // or reaction is only a proposal for centering the bound.
    private CertifiedImpulseData? VerifyComparison(FrozenRows problem, MultibodySystem system,
        double[] trialVelocity, double[] trialImpulses, double coefficient, ContactSolverSettings settings)
    {
        if (problem.NormalCount == problem.Equalities || !problem.JointsCloseExactly(verifyTranslation: true))
        { return null; }

        Rational mu = Rational.FromDouble(coefficient);
        Rational[] center = problem.CloseBilateralVelocity(trialVelocity);
        for (int row = 0; row < problem.Equalities; row++)
        {
            if (!(problem.At(row, center) - problem.Target[row]).IsZero) { return null; }
        }

        int count = problem.NormalCount - problem.Equalities;
        var slacks = new Rational[count];
        var margins = new Rational[count];
        Rational deficit = default;
        Rational centerNormalWork = default;
        Rational[] residualVelocity = Difference(center, problem.BilateralVelocity);
        for (int i = 0; i < count; i++)
        {
            int row = problem.Equalities + i;
            slacks[i] = problem.At(row, center) - problem.Target[row];
            margins[i] = slacks[i] - mu * SlipUpper(problem, i, center);
            deficit = Rational.Max(deficit, -margins[i]);
            Rational impulse = Rational.FromDouble(trialImpulses[row]);
            if (impulse.Sign < 0) { return null; }
            centerNormalWork += impulse * slacks[i];
            if (!impulse.IsZero) { Add(residualVelocity, problem.ReducedResponse(row), -impulse); }
        }

        Rational? impulseCap = null;
        Rational margin = margins.Aggregate(Minimum);
        Rational[] freeOffset = Difference(center, problem.Free);
        if (margin.Sign > 0) { impulseCap = MassSquared(freeOffset, system) / (Four * margin); }
        // Probe the six signed common translations. The triangle inequality gives a
        // lower affine margin on each ray, even where guides or upstops face the ray.
        var direction = new Rational[center.Length];
        Rational preferredScale = Rational.Max(Rational.FromDouble(settings.VelocityTolerance),
            freeOffset.Select(value => value.Abs()).Aggregate(Rational.Max));
        for (int axis = 0; axis < 3; axis++)
        {
            foreach (Rational sign in new[] { Rational.One, -Rational.One })
            {
                for (int j = axis; j < direction.Length; j += 6) { direction[j] = sign; }
                Rational? scale = StrictScale(problem, mu, margins, direction, preferredScale);
                if (scale is not { } distance) { continue; }

                Rational[] strict = (Rational[])center.Clone();
                Add(strict, direction, distance);
                Rational? strictMargin = null;
                for (int i = 0; i < count; i++)
                {
                    int row = problem.Equalities + i;
                    Rational actual = problem.At(row, strict) - problem.Target[row] - mu * SlipUpper(problem, i, strict);
                    strictMargin = strictMargin is { } prior ? Minimum(prior, actual) : actual;
                }
                if (strictMargin is { Sign: > 0 } gamma)
                {
                    Rational cap = MassSquared(Difference(strict, problem.Free), system) / (Four * gamma);
                    impulseCap = impulseCap is { } prior ? Minimum(prior, cap) : cap;
                }
            }
            for (int j = axis; j < direction.Length; j += 6) { direction[j] = default; }
        }
        if (impulseCap is not { } normalCap) { return null; }

        // Testing momentum with u - center gives r² <= residual*r + constant.
        // Reduced responses remove the bilateral work exactly.
        Rational residual = MassSquared(residualVelocity, system).SqrtUpper();
        Rational constant = Rational.Max(default, deficit * normalCap + centerNormalWork);
        Rational radius = (residual + (residual * residual + Four * constant).SqrtUpper()) / Two;
        var potentiallyActive = new System.Collections.Generic.List<int>(count);
        for (int i = 0; i < count; i++)
        {
            int row = problem.Equalities + i;
            if (slacks[i].Sign > 0)
            {
                Rational norm = problem.At(row, ApplyInverse(problem.Rows[row], problem.InverseInertias, problem.InverseMasses)).SqrtUpper();
                if ((slacks[i] - norm * radius).Sign > 0) { continue; }
            }
            potentiallyActive.Add(i);
        }

        Rational linearRadius = default, angularRadius = default, totalMass = default;
        for (int i = 0; i < problem.InverseMasses.Length; i++)
        {
            Rational[] inverse = problem.InverseInertias[i];
            Rational inverseMass = problem.InverseMasses[i];
            totalMass += Rational.One / inverseMass;
            linearRadius = Rational.Max(linearRadius, radius * inverseMass.SqrtUpper());
            angularRadius = Rational.Max(angularRadius, radius * (inverse[0] + inverse[3] + inverse[5]).SqrtUpper());
        }
        Rational impulseRadius = radius * totalMass.SqrtUpper();
        Diagnostic = FormattableString.Invariant($"Strict comparison proves frozen feasibility and zero impulse on {count - potentiallyActive.Count} of {count} contacts. Upper radii before publication rounding: linear {linearRadius.UpperDouble():R} m/s, angular {angularRadius.UpperDouble():R} rad/s, linear impulse {impulseRadius.UpperDouble():R} N·s.");
        Rational[]? velocityShift = null;
        var exactImpulse = new Rational[3];
        if (potentiallyActive.Count > 0 && (Two * impulseRadius - Rational.FromDouble(settings.ImpulseTolerance)).Sign > 0)
        {
            try
            {
                var refinement = RefineComparison(problem, center, potentiallyActive, trialImpulses, mu, normalCap, radius, residual);
                if (refinement is { } refined)
                {
                    if (refined.VelocityShift is null)
                    {
                        linearRadius = Minimum(linearRadius, refined.Linear);
                        angularRadius = Minimum(angularRadius, refined.Angular);
                    }
                    else if ((refined.Linear - linearRadius).Sign <= 0 && (refined.Angular - angularRadius).Sign <= 0)
                    {
                        velocityShift = refined.VelocityShift;
                        linearRadius = refined.Linear;
                        angularRadius = refined.Angular;
                    }
                    if ((refined.Impulse - impulseRadius).Sign < 0)
                    {
                        impulseRadius = refined.Impulse;
                        exactImpulse = refined.Shift;
                    }
                    Diagnostic += FormattableString.Invariant($" Sign-compatible bounds across {refined.Bases} comparison bases: linear {linearRadius.UpperDouble():R} m/s, angular {angularRadius.UpperDouble():R} rad/s, linear impulse {impulseRadius.UpperDouble():R} N·s.");
                }
            }
            catch (Exception error) when (error is ArithmeticException or CertificateWorkException)
            { Diagnostic += $" Comparison refinement unresolved: {error.Message}"; }
        }
        if (velocityShift is not null) { Add(center, velocityShift, Rational.One); }
        var velocity = new double[center.Length];
        var publishedImpulse = new double[3];
        for (int i = 0; i < problem.InverseMasses.Length; i++)
        {
            for (int axis = 0; axis < 3; axis++) { exactImpulse[axis] += freeOffset[6 * i + axis] / problem.InverseMasses[i]; }
        }

        double publishedLinear = 0, publishedAngular = 0;
        for (int i = 0; i < center.Length; i += 6)
        {
            if (!TryPublish(center.AsSpan(i, 3), velocity.AsSpan(i, 3), linearRadius, settings.VelocityTolerance, out double linear)
                || !TryPublish(center.AsSpan(i + 3, 3), velocity.AsSpan(i + 3, 3), angularRadius,
                    settings.Joints.AngularConstraints.AngularVelocityTolerance, out double angular))
            { return null; }
            publishedLinear = System.Math.Max(publishedLinear, linear);
            publishedAngular = System.Math.Max(publishedAngular, angular);
        }
        if (!TryPublish(exactImpulse, publishedImpulse, impulseRadius, settings.ImpulseTolerance, out double roundedImpulseRadius)) { return null; }
        Diagnostic = null;
        return new(velocity, new Vector3d(publishedImpulse[0], publishedImpulse[1], publishedImpulse[2]), CoulombReactionEvidence.Unresolved,
            false, publishedLinear, publishedAngular, roundedImpulseRadius);
    }

    private Rational? StrictScale(FrozenRows problem, Rational mu, Rational[] margins, Rational[] axis, Rational preferred)
    {
        Rational lower = default;
        Rational? upper = null;
        for (int i = 0; i < margins.Length; i++)
        {
            Rational slope = problem.At(problem.Equalities + i, axis) - mu * SlipUpper(problem, i, axis);
            if (slope.Sign > 0) { lower = Rational.Max(lower, -margins[i] / slope); }
            else if (slope.Sign < 0)
            {
                Rational limit = -margins[i] / slope;
                upper = upper is { } prior ? Minimum(prior, limit) : limit;
            }
            else if (margins[i].Sign <= 0) { return null; }
        }
        if (upper is { } end)
        {
            if ((end - lower).Sign <= 0) { return null; }
            return (preferred - lower).Sign > 0 && (end - preferred).Sign > 0 ? preferred : (end + lower) / Two;
        }
        Rational scale = Rational.Max(preferred, Two * lower);
        return scale.Sign > 0 ? scale : null;
    }

    private static Rational SlipUpper(FrozenRows problem, int contact, Rational[] v)
    {
        int row = problem.NormalCount + 2 * contact;
        Rational a = problem.At(row, v), b = problem.At(row + 1, v);
        return (a * a + b * b).SqrtUpper();
    }

    private Rational[] Difference(Rational[] a, Rational[] b)
    {
        Charge(a.Length);
        var result = new Rational[a.Length];
        for (int i = 0; i < a.Length; i++) { result[i] = a[i] - b[i]; }
        return result;
    }

    private Rational MassSquared(Rational[] v, MultibodySystem system)
    {
        Charge((long)12 * system.Bodies.Count);
        Rational squared = default;
        for (int i = 0; i < system.Bodies.Count; i++)
        {
            int j = 6 * i;
            var body = system.Bodies[i];
            var inertia = body.BodyInertia;
            Rational x = v[j], y = v[j + 1], z = v[j + 2];
            Rational a = v[j + 3], b = v[j + 4], c = v[j + 5];
            squared += Rational.FromDouble(body.Mass) * (x * x + y * y + z * z);
            squared += Rational.FromDouble(inertia.M11) * a * a + Rational.FromDouble(inertia.M22) * b * b + Rational.FromDouble(inertia.M33) * c * c
                + Two * (Rational.FromDouble(inertia.M12) * a * b + Rational.FromDouble(inertia.M13) * a * c + Rational.FromDouble(inertia.M23) * b * c);
        }
        return squared;
    }

    internal static bool TryPublish(ReadOnlySpan<Rational> exact, Span<double> rounded, Rational radius,
        double tolerance, out double publishedRadius)
    {
        publishedRadius = 0;
        if (exact.Length != 3 || rounded.Length < 3 || radius.Sign < 0) { return false; }
        Rational budget = Rational.FromDouble(tolerance);
        if ((Two * radius - budget).Sign > 0) { return false; }
        Span<double> candidate = stackalloc double[3];
        Rational squared = default;
        for (int i = 0; i < candidate.Length; i++)
        {
            candidate[i] = exact[i].ToDouble();
            if (!double.IsFinite(candidate[i])) { return false; }
            Rational error = (exact[i] - Rational.FromDouble(candidate[i])).Abs();
            if ((Four * error - budget).Sign > 0) { return false; }
            squared += error * error;
        }
        Rational enclosure = radius + squared.SqrtUpper();
        if ((Two * enclosure - budget).Sign > 0) { return false; }
        double outward = enclosure.UpperDouble();
        // Dividing a subnormal budget by two can round it up. Compare the
        // diameter of the actual binary64 output in exact arithmetic.
        if ((Two * Rational.FromDouble(outward) - budget).Sign > 0) { return false; }
        candidate.CopyTo(rounded);
        publishedRadius = outward;
        return true;
    }

    private static Rational Minimum(Rational a, Rational b) => (a - b).Sign <= 0 ? a : b;
    private static Rational Two => Rational.FromDouble(2);
    private static Rational Four => Rational.FromDouble(4);
}
