using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Track;

/// <summary>Outward-rounded integral of a built-in affine acceleration piece, in local station coordinates.</summary>
internal readonly record struct AffineAccelerationPrimitive(double Start, Interval TwiceInitial, Interval Slope)
{
    internal bool IsConstant => Slope == Interval.Point(0);

    internal static AffineAccelerationPrimitive? Prepare(ForwardPanel forward)
    {
        TrajectoryPanel panel = forward.Panel;
        if (forward.ProvidedRange is not null || !panel.Binding.UsesRejectBoundary) { return null; }
        if (panel.Segment is ScalarFunction { Kernel: KernelConstant constant }) { return Constant(constant.Value); }
        if (panel.Segment is not FunctionSegment segment) { return null; }

        Interval offset = Interval.Point(segment.Offset);
        if (segment.Scale == 0)
        {
            return Constant(segment.Offset);
        }
        if (segment.Function is ScalarFunction { Kernel: KernelConstant })
        {
            // Read the same rounded constant used by authored queries, including the
            // segment scale and offset. Reuse the existing outward-bounded primitive.
            return Constant(segment.Evaluate(panel.Start, EvaluationSide.Right).Value);
        }
        if (segment.Function is not EasingFunction { Kind: EasingKind.Linear }) { return null; }

        Interval origin = Interval.Point(segment.Minimum);
        Interval length = Interval.Point(segment.Maximum) - origin;
        if (!length.IsFinite || !(length.Low > 0)) { return null; }
        Interval slope = Interval.Point(segment.Scale).DividePositive(length);
        Interval twiceInitial = Interval.Two * (offset + slope * (Interval.Point(panel.Start) - origin));
        return twiceInitial.IsFinite && slope.IsFinite ? new(panel.Start, twiceInitial, slope) : null;

        AffineAccelerationPrimitive? Constant(double value)
        {
            Interval doubled = Interval.Two * Interval.Point(value);
            return doubled.IsFinite ? new(panel.Start, doubled, Interval.Point(0)) : null;
        }
    }

    internal bool TrySquaredSpeedChange(double end, double tolerance, out QuadratureResult change)
    {
        // v²(s+h) - v²(s) = 2∫a ds = h (2 a(s) + a' h).
        Interval span = Span(end);
        Interval integral = MultiplyByNonnegative(TwiceInitial + MultiplyByNonnegative(Slope, span), span);
        return TryReport(integral, tolerance, out change);
    }

    internal bool TryElapsedTime(double end, double startSquaredSpeed, double endSquaredSpeed,
        double tolerance, out QuadratureResult time)
    {
        time = default;
        if (!IsConstant || !(startSquaredSpeed > 0 && endSquaredSpeed > 0)) { return false; }
        Interval startSpeed = Interval.Point(startSquaredSpeed).SquareRoot();
        Interval span = Span(end);
        if (TwiceInitial == Interval.Point(0))
        { return startSpeed.Low > 0 && TryReport(span.DividePositive(startSpeed), tolerance, out time); }

        // Rationalized constant-acceleration time avoids subtracting two nearly equal speeds.
        Interval sum = startSpeed + Interval.Point(endSquaredSpeed).SquareRoot();
        if (!sum.IsFinite || sum.Low <= 0) { return false; }
        return TryReport((Interval.Two * span).DividePositive(sum), tolerance, out time);
    }

    private Interval Span(double end)
    {
        if (Start == 0) { return Interval.Point(end); }
        double width = end - Start;
        return new(System.Math.Max(0, System.Math.BitDecrement(width)), System.Math.BitIncrement(width));
    }

    private static Interval MultiplyByNonnegative(Interval value, Interval nonnegative)
    {
        if (value == Interval.Point(0)) { return value; }
        double low = value.Low * (value.Low < 0 ? nonnegative.High : nonnegative.Low);
        double high = value.High * (value.High < 0 ? nonnegative.Low : nonnegative.High);
        return new(System.Math.BitDecrement(low), System.Math.BitIncrement(high));
    }

    private static bool TryReport(Interval enclosure, double budget, out QuadratureResult result)
    {
        result = default;
        if (!enclosure.IsFinite) { return false; }
        bool exact = enclosure.Low == enclosure.High;
        double midpoint = exact ? enclosure.Low : enclosure.Low * 0.5 + enclosure.High * 0.5;
        double error = exact ? 0
            : System.Math.BitIncrement(System.Math.Max(midpoint - enclosure.Low, enclosure.High - midpoint));
        if (!(error <= budget)) { return false; }
        result = new(midpoint, error, 1, 1);
        return true;
    }
}
