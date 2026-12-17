using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Math.Functions;

/// <summary>An immutable function created by the shared mathematics assembly and exposed as an SDK scalar function.</summary>
public sealed class ScalarFunction : IScalarFunction
{
    internal IKernelFunction Kernel { get; }
    /// <summary>The authored mathematical category.</summary>
    public MathFunctionCategory Category { get; }
    /// <inheritdoc/>
    public double Minimum => Kernel.Minimum;
    /// <inheritdoc/>
    public double Maximum => Kernel.Maximum;
    /// <inheritdoc/>
    public IReadOnlyList<double> Breakpoints => Kernel.Breakpoints;
    internal bool RetainsExternalFunction { get; }
    internal ScalarFunction(MathFunction function, bool retainsExternalFunction = false)
    { Kernel = function.Kernel; Category = function.Category; RetainsExternalFunction = retainsExternalFunction; }

    /// <inheritdoc/>
    public ScalarJet Evaluate(double argument, EvaluationSide side = EvaluationSide.Automatic) =>
        ScalarJet.FromKernel(Kernel.Evaluate(argument, (KernelSide)side));
}

/// <summary>Factory methods for algebraic, discontinuous and composed SDK scalar functions.</summary>
public static class ScalarFunctions
{
    /// <summary>Creates a constant on the specified finite domain.</summary>
    public static ScalarFunction Constant(double minimum, double maximum, double value) =>
        new(MathFunction.Constant(minimum, maximum, value));

    /// <summary>Creates a step with right-continuous point value and sided limits.</summary>
    public static ScalarFunction Step(double minimum, double maximum, double at, double before, double after) =>
        new(MathFunction.Step(minimum, maximum, at, before, after));

    /// <summary>Creates a polynomial with coefficients in ascending powers of argument minus minimum.</summary>
    public static ScalarFunction Polynomial(double minimum, double maximum, IEnumerable<double> coefficients) =>
        new(MathFunction.Polynomial(minimum, maximum, coefficients));

    /// <summary>Interpolates endpoint values and slopes with a cubic. Slopes are per argument unit.</summary>
    public static ScalarFunction CubicHermite(double minimum, double maximum, double startValue, double endValue, double startSlope, double endSlope) =>
        new(MathFunction.CubicHermite(minimum, maximum, startValue, endValue, startSlope, endSlope));

    /// <summary>Interpolates endpoint values, slopes and curvatures with a quintic, in caller argument units.</summary>
    public static ScalarFunction QuinticHermite(double minimum, double maximum, double startValue, double endValue, double startSlope, double endSlope,
        double startSecondDerivative, double endSecondDerivative) =>
        new(MathFunction.QuinticHermite(minimum, maximum, startValue, endValue, startSlope, endSlope, startSecondDerivative, endSecondDerivative));

    /// <summary>Maps a new finite interval to the source interval. A reversal also reverses sided evaluation.</summary>
    public static ScalarFunction Remap(IScalarFunction function, double minimum, double maximum, double scale = 1, double offset = 0, bool reverse = false) =>
        new(Wrap(function).Remap(minimum, maximum, scale, offset, reverse), External(function));

    /// <summary>Joins exactly contiguous pieces on an arbitrary parameter domain.</summary>
    public static ScalarFunction Piecewise(IEnumerable<IScalarFunction> pieces, bool allowDiscontinuities = false)
    {
        ArgumentNullException.ThrowIfNull(pieces);
        bool external = false;
        MathFunction WrapPiece(IScalarFunction piece)
        {
            external |= External(piece);
            return Wrap(piece);
        }
        var result = MathFunction.Piecewise(pieces.Select(WrapPiece), allowDiscontinuities);
        return new(result, external);
    }

    /// <summary>Composes outer(inner(x)). Supply a complete approach certificate when breakpoints cannot be discovered.</summary>
    public static ScalarFunction Compose(IScalarFunction outer, IScalarFunction inner, IEnumerable<CompositionContact>? contacts = null) =>
        new(MathFunction.Compose(Wrap(outer), Wrap(inner), contacts), External(outer) || External(inner));

    internal static bool External(IScalarFunction function) => function switch
    {
        ScalarFunction scalar => scalar.RetainsExternalFunction,
        FunctionSegment segment => External(segment.Function),
        ScalarTimeline timeline => timeline.Segments.Any(External),
        EasingFunction => false,
        _ => true
    };

    internal static MathFunction Wrap(IScalarFunction function)
    {
        ArgumentNullException.ThrowIfNull(function);
        MathFunctionCategory category = function switch
        {
            ScalarFunction scalar => scalar.Category,
            EasingFunction => MathFunctionCategory.Transition,
            RiseHoldFallEnvelope => MathFunctionCategory.Envelope,
            ScalarTimeline { AllowsDiscontinuities: true } => MathFunctionCategory.Discontinuous,
            _ => MathFunctionCategory.Scalar
        };
        return new(ScalarFunctionBridge.Wrap(function), category);
    }
}

/// <summary>Analyses mathematical continuity and output ranges for SDK scalar functions.</summary>
public static class FunctionDiagnostics
{
    /// <summary>Compares sided limits at every interior breakpoint with optional absolute tolerances by derivative order.</summary>
    public static IReadOnlyList<MathContinuity> Continuity(IScalarFunction function, IReadOnlyList<double>? tolerances = null) =>
        ScalarFunctions.Wrap(function).DiagnoseContinuity(tolerances);

    /// <summary>Returns a conservative enclosure on the specified subinterval, when supported.</summary>
    public static MathRange? Enclose(IScalarFunction function, double minimum, double maximum) =>
        ScalarFunctions.Wrap(function).Enclose(minimum, maximum);

    /// <summary>Reports verified containment, an overshoot witness, or an inconclusive result.</summary>
    public static MathRangeDiagnostic Range(IScalarFunction function, double lower, double upper) =>
        ScalarFunctions.Wrap(function).DiagnoseRange(lower, upper);
}
