using System;
using System.Threading;
using QuantumDynamix.Math.Functions;

namespace QuantumDynamix.FVD;

/// <summary>A preview interval measured in local heartline arc-length metres from the reconstruction start.</summary>
public readonly record struct FvdPreviewWindow(double StartMetres, double EndMetres);

/// <summary>The sampleable window and the availability of its exterior endpoint limits.</summary>
public readonly record struct FvdPreviewCoverage(FvdPreviewWindow Window, bool LeftAtStart, bool RightAtEnd);

/// <summary>Termination of a windowed reconstruction.</summary>
public enum FvdPreviewStatus
{
    Complete,
    BudgetExhausted,
    Cancelled,
    Superseded,
    InvalidInput,
    NumericalFailure
}

/// <summary>Outcome of evaluating an accepted preview.</summary>
public enum FvdPreviewQueryStatus
{
    Sampled,
    NoCoverage,
    OutsideCoverage,
    SideUnavailable,
    InvalidInput,
    NumericalFailure
}

/// <summary>An immutable, revisioned request for numerical heartline samples before spline fitting.</summary>
public sealed class FvdPreviewRequest
{
    internal HeartlinePreviewRequest Submission { get; }

    /// <param name="revision">Nonnegative revision, strictly increasing within the preview session.</param>
    /// <param name="reconstruction">Frozen reconstruction inputs. The longitudinal trajectory retains its authored datum.</param>
    /// <param name="settings">Reconstruction and individual sample-query limits.</param>
    /// <param name="window">Finite, strictly increasing interval in local heartline metres.</param>
    /// <param name="workLimit">Maximum charged preview operations, including nested numerical work.</param>
    /// <param name="callbacksAreImmutable">Assert that custom functions and callbacks are deterministic and their inputs
    /// stay immutable for as long as the request or its results can be used, including across revisions that share them.</param>
    public FvdPreviewRequest(long revision, HeartlineReconstructionRequest reconstruction,
        HeartlineReconstructionSettings settings, FvdPreviewWindow window, int workLimit,
        bool callbacksAreImmutable = false)
    {
        Submission = new(revision, reconstruction, settings, new(window.StartMetres, window.EndMetres),
            workLimit, callbacksAreImmutable);
    }

    public long Revision => Submission.Revision;
    public HeartlineReconstructionRequest Reconstruction => Submission.Reconstruction;
    public HeartlineReconstructionSettings Settings => Submission.Settings;
    public FvdPreviewWindow Window => new(Submission.Interval.Start, Submission.Interval.End);
    public int WorkLimit => Submission.WorkLimit;
    public bool CallbacksAreImmutable => Submission.FrozenCallbacks;
}

/// <summary>An immutable result for one submitted revision.</summary>
public sealed class FvdPreviewResult
{
    private readonly HeartlinePreviewResult result;

    internal FvdPreviewResult(HeartlinePreviewResult result) => this.result = result;

    public long Revision => result.Revision;
    public FvdPreviewWindow RequestedWindow => new(result.Requested.Start, result.Requested.End);
    public FvdPreviewStatus Status => result.Stop switch
    {
        PreviewStop.Complete => FvdPreviewStatus.Complete,
        PreviewStop.BudgetExhausted => FvdPreviewStatus.BudgetExhausted,
        PreviewStop.Cancelled => FvdPreviewStatus.Cancelled,
        PreviewStop.Superseded => FvdPreviewStatus.Superseded,
        PreviewStop.InvalidInput => FvdPreviewStatus.InvalidInput,
        _ => FvdPreviewStatus.NumericalFailure
    };
    public int WorkUsed => result.WorkUsed;
    /// <summary>Local station through which the reconstruction reused accepted history, in metres.</summary>
    public double ReusedThroughMetres => result.ReusedThrough;
    public FvdPreviewCoverage? Coverage => result.Coverage is PreviewCoverage coverage
        ? new(new(coverage.Interval.Start, coverage.Interval.End), coverage.LeftAtStart, coverage.RightAtEnd)
        : null;
    public HeartlineFailure? Failure => result.Failure;
    public HeartlineReconstructionDiagnostics? Diagnostics => result.Diagnostics;

    /// <summary>Samples accepted reconstruction using the requested sided limit and the sample-query work limit.</summary>
    /// <remarks>Automatic follows the underlying reconstruction convention, including inward evaluation at the end
    /// of accepted integration. Custom inputs may be evaluated again. A failed query leaves the result unchanged.</remarks>
    public FvdPreviewQueryStatus TryEvaluate(double stationMetres, EvaluationSide side, out ReconstructedHeartlineSample sample)
    {
        sample = default;
        if (!double.IsFinite(stationMetres) || side is not (EvaluationSide.Automatic or EvaluationSide.Left or EvaluationSide.Right))
        { return FvdPreviewQueryStatus.InvalidInput; }
        if (result.Coverage is not PreviewCoverage coverage) { return FvdPreviewQueryStatus.NoCoverage; }
        if (stationMetres < coverage.Interval.Start || stationMetres > coverage.Interval.End)
        { return FvdPreviewQueryStatus.OutsideCoverage; }
        if (stationMetres == coverage.Interval.Start && side == EvaluationSide.Left && !coverage.LeftAtStart
            || stationMetres == coverage.Interval.End && side == EvaluationSide.Right && !coverage.RightAtEnd)
        { return FvdPreviewQueryStatus.SideUnavailable; }

        try
        {
            sample = result.Evaluate(stationMetres, side);
            return FvdPreviewQueryStatus.Sampled;
        }
        catch (HeartlineReconstructionException)
        {
            return FvdPreviewQueryStatus.NumericalFailure;
        }
    }
}

/// <summary>Produces windowed, revision-aware FVD reconstruction for an SDK consumer.</summary>
/// <remarks>A newer submission supersedes in-flight older work. Checkpoints stay private to this session.
/// Callbacks on concurrent requests and results may run concurrently and must be safe for that use.</remarks>
public sealed class FvdPreviewSession
{
    private readonly HeartlinePreviewSession engine = new();

    /// <summary>The latest complete or sampleable budget-limited publication, with its original revision.</summary>
    public FvdPreviewResult? Current => engine.Latest?.AsPublicResult();

    /// <summary>Runs numerical reconstruction and publishes coverage only while its revision is current.</summary>
    /// <remarks>Cancellation is cooperative. A caller callback must return before the SDK can stop that call.</remarks>
    public FvdPreviewResult Submit(FvdPreviewRequest request, CancellationToken cancellation = default)
    {
        ArgumentNullException.ThrowIfNull(request);
        return engine.Submit(request.Submission, cancellation).AsPublicResult();
    }
}
