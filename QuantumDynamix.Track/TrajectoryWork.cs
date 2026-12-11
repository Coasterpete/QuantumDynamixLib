using System;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Track;

internal sealed class TrajectoryWork(ProfileDomain domain, int maximumDepth, int maximumWork, PreviewWorkBudget? preview = null)
{
    internal int MaximumDepth => maximumDepth;
    internal int Used { get; private set; }
    private int Remaining => maximumWork - Used;

    internal void Charge(double start, double end, int regionIndex, bool checkingPositivity = false)
    {
        if (Remaining == 0)
        {
            TrajectoryFailureCode code = checkingPositivity ? TrajectoryFailureCode.SpeedPositivityUnresolved
                : TrajectoryFailureCode.NumericalBudgetExceeded;
            throw Failure(code, start, end, regionIndex, "The trajectory work limit was exhausted.");
        }
        preview?.Charge();
        Used++;
    }

    internal ScalarJet Evaluate(double coordinate, int regionIndex, Func<ScalarJet> evaluate, bool checkingPositivity = false)
    {
        Charge(coordinate, coordinate, regionIndex, checkingPositivity);
        return EvaluateCharged(coordinate, regionIndex, evaluate);
    }

    internal ScalarJet EvaluateCharged(double coordinate, int regionIndex, Func<ScalarJet> evaluate)
    {
        try { return evaluate(); }
        catch (Exception exception) when (exception is not OutOfMemoryException)
        {
            throw EvaluationFailure(coordinate, regionIndex, exception);
        }
    }

    internal ScalarJet EvaluateCharged(double coordinate, in TrajectoryPanel panel)
    {
        try { return panel.Evaluate(coordinate); }
        catch (Exception exception) when (exception is not OutOfMemoryException)
        {
            throw EvaluationFailure(coordinate, panel.RegionIndex, exception);
        }
    }

    internal ScalarJet EvaluateProfile(LongitudinalAccelerationProfile profile, double coordinate, EvaluationSide side)
    {
        int regionIndex = profile.RegionIndexAt(coordinate, side);
        Charge(coordinate, coordinate, regionIndex);
        try { return profile.Evaluate(coordinate, side); }
        catch (Exception exception) when (exception is not OutOfMemoryException)
        {
            throw EvaluationFailure(coordinate, regionIndex, exception);
        }
    }

    private TrajectoryException EvaluationFailure(double coordinate, int regionIndex, Exception exception) =>
        Failure(TrajectoryFailureCode.EvaluationFailed, coordinate, coordinate, regionIndex,
            "The authored acceleration failed to evaluate.", inner: exception);

    internal QuadratureResult Integrate(TrajectoryPanel panel, double end, double absoluteTolerance,
        Func<double, double> integrand)
    {
        RequireQuadratureBudget(panel, end, absoluteTolerance);

        try
        {
            return AdaptiveGaussKronrod.Integrate(coordinate =>
            {
                Charge(panel.Start, end, panel.RegionIndex);
                return integrand(coordinate);
            }, panel.Start, end, new QuadratureSettings(absoluteTolerance, 0, maximumDepth, Remaining));
        }
        catch (NumericalConvergenceException exception)
        {
            throw Failure(TrajectoryFailureCode.NumericalBudgetExceeded, panel.Start, end, panel.RegionIndex,
                "Quadrature exhausted its subdivision or evaluation budget before meeting the allocated accuracy.", inner: exception);
        }
        catch (ArithmeticException exception)
        {
            throw Failure(TrajectoryFailureCode.NumericalRangeExceeded, panel.Start, end, panel.RegionIndex,
                "Quadrature arithmetic exceeded finite double range.", inner: exception);
        }
    }

    internal void ChargeZeroIntegral(TrajectoryPanel panel, double end, double absoluteTolerance)
    {
        // For an identically zero integrand the first 7/15 panel returns exactly zero with zero error.
        // Keep its work charge and failure site so existing trajectory budgets behave the same.
        RequireQuadratureBudget(panel, end, absoluteTolerance);
        Check.Interval(panel.Start, end);
        preview?.Charge(0);
        Used += 15;
    }

    internal bool TryZeroTimePreviewPanels(in TrajectoryPanel panel, double end, double velocityTolerance, double stationTolerance,
        out QuadratureResult zero)
    {
        zero = default;
        const int charge = 2 * GaussKronrod.PanelSize;
        if (preview is not { Remaining: >= charge } || Remaining < charge || !panel.Binding.UsesRejectBoundary
            || panel.Segment is not ScalarFunction { Kernel: KernelConstant constant }
            || BitConverter.DoubleToInt64Bits(constant.Value) != 0 || !(end > panel.Start)
            || !double.IsFinite(velocityTolerance) || !(velocityTolerance > 0)
            || !double.IsFinite(stationTolerance) || !(stationTolerance > 0))
        { return false; }

        Span<double> nodes = stackalloc double[GaussKronrod.PanelSize];
        GaussKronrod.PanelNodes(panel.Start, end, nodes);
        foreach (double node in nodes)
        {
            if (!(node > panel.Start && node < end)) { return false; }
        }
        // Both original first panels sample only +0. Preserve their result and work charge.
        // No authored callback or nontrivial quadrature is skipped by this preview-only path.
        preview.Charge(charge);
        Used += charge;
        zero = new(0, 0, GaussKronrod.PanelSize, 1);
        return true;
    }

    internal bool TryIntegrateZeroAccelerationClock(TrajectoryPanel panel, double end, double timeTolerance,
        double squaredSpeedTolerance, double inverseSpeed, out QuadratureResult result)
    {
        result = default;
        const int nodesPerPanel = GaussKronrod.PanelSize;
        // Each elapsed-time node uses the same constant speed and has an outer charge
        // plus the accounted work of an exactly-zero inner panel.
        if (preview is not { Remaining: >= nodesPerPanel } || Remaining < nodesPerPanel * (nodesPerPanel + 1)
            || !(squaredSpeedTolerance > 0) || !(timeTolerance > 0) || !double.IsFinite(inverseSpeed))
        { return false; }
        Span<double> nodes = stackalloc double[nodesPerPanel];
        GaussKronrod.PanelNodes(panel.Start, end, nodes);
        foreach (double node in nodes)
        {
            if (!(node > panel.Start && node < end)) { return false; }
        }
        nodes.Fill(inverseSpeed);
        Integral estimate;
        try { estimate = GaussKronrod.FirstPanel(panel.Start, end, nodes); }
        catch (ArithmeticException) { return false; }
        if (estimate.EstimatedAbsoluteError > timeTolerance) { return false; }
        preview.Charge(nodesPerPanel);
        Used += nodesPerPanel * (nodesPerPanel + 1);
        result = new(estimate.Value, estimate.EstimatedAbsoluteError, estimate.Evaluations, estimate.Subintervals);
        return true;
    }

    private void RequireQuadratureBudget(TrajectoryPanel panel, double end, double absoluteTolerance)
    {
        if (Remaining < 15 || !(absoluteTolerance > 0) || !double.IsFinite(absoluteTolerance))
        {
            throw Failure(TrajectoryFailureCode.NumericalBudgetExceeded, panel.Start, end, panel.RegionIndex,
                "The remaining work or allocated absolute tolerance cannot support quadrature on this interval.");
        }
    }

    internal TrajectoryException Failure(TrajectoryFailureCode code, TrajectoryPanel panel, string message,
        (double Lower, double Upper)? enclosure = null, Exception? inner = null) =>
        Failure(code, panel.Start, panel.End, panel.RegionIndex, message, enclosure, inner: inner);

    internal TrajectoryException Failure(TrajectoryFailureCode code, double start, double end, int regionIndex, string message,
        (double Lower, double Upper)? enclosure = null, TrajectoryErrorEstimate? error = null, Exception? inner = null) =>
        new(code, message, domain, start, end, Used, regionIndex, enclosure, error, innerException: inner);
}
