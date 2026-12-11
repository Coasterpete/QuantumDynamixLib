using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Splines.Curves;

namespace QuantumDynamix.FVD;

internal enum PreviewStop { Complete, BudgetExhausted, Cancelled, Superseded, InvalidInput, NumericalFailure }

internal readonly record struct PreviewInterval(double Start, double End);

internal readonly record struct PreviewCoverage(PreviewInterval Interval, bool LeftAtStart, bool RightAtEnd);

internal enum CheckpointRejection { None, ForeignSession, BeyondUnchangedPrefix, MissingHistory, InvalidState }

internal sealed class HeartlinePreviewRequest
{
    internal HeartlinePreviewRequest(long revision, HeartlineReconstructionRequest reconstruction,
        HeartlineReconstructionSettings settings, PreviewInterval interval, int workLimit,
        bool frozenCallbacks = false, HeartlineCheckpoint? checkpoint = null)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(revision);
        ArgumentNullException.ThrowIfNull(reconstruction);
        ArgumentNullException.ThrowIfNull(settings);
        if (!double.IsFinite(interval.Start) || !double.IsFinite(interval.End)
            || interval.Start < 0 || interval.End <= interval.Start)
        { throw new ArgumentOutOfRangeException(nameof(interval)); }
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(workLimit);
        Revision = revision;
        Reconstruction = reconstruction;
        Settings = settings;
        Interval = interval;
        WorkLimit = workLimit;
        FrozenCallbacks = frozenCallbacks;
        Checkpoint = checkpoint;
    }

    internal long Revision { get; }
    internal HeartlineReconstructionRequest Reconstruction { get; }
    internal HeartlineReconstructionSettings Settings { get; }
    internal PreviewInterval Interval { get; }
    internal int WorkLimit { get; }
    // Asserts that all opaque callbacks use immutable captures for the snapshot's lifetime.
    internal bool FrozenCallbacks { get; }
    internal HeartlineCheckpoint? Checkpoint { get; }
}

internal sealed class HeartlineCheckpoint(object owner, CheckpointState state,
    Vector3d origin, ReconstructionTarget incoming, ReconstructionTarget? outgoing)
{
    internal object Owner { get; } = owner;
    internal CheckpointState State { get; } = state;
    internal Vector3d Origin { get; } = origin;
    internal ReconstructionTarget Incoming { get; } = incoming;
    internal ReconstructionTarget? Outgoing { get; } = outgoing;
}

internal sealed class HeartlinePreviewResult(long revision, PreviewInterval requested, PreviewStop stop,
    int workUsed, double reusedThrough, CheckpointRejection rejection, HeartlineCheckpoint? checkpoint,
    PreviewCoverage? coverage = null, ReconstructedHeartline? source = null, HeartlineFailure? failure = null)
{
    private FvdPreviewResult? publicResult;

    internal long Revision { get; } = revision;
    internal PreviewInterval Requested { get; } = requested;
    internal PreviewCoverage? Coverage { get; } = coverage;
    internal PreviewStop Stop { get; } = stop;
    internal int WorkUsed { get; } = workUsed;
    internal double ReusedThrough { get; } = reusedThrough;
    internal CheckpointRejection Rejection { get; } = rejection;
    internal HeartlineCheckpoint? Checkpoint { get; } = checkpoint;
    internal HeartlineFailure? Failure { get; } = failure;
    internal HeartlineReconstructionDiagnostics? Diagnostics => source?.Diagnostics;

    internal FvdPreviewResult AsPublicResult()
    {
        var existing = Volatile.Read(ref publicResult);
        if (existing is not null) { return existing; }
        var created = new FvdPreviewResult(this);
        return Interlocked.CompareExchange(ref publicResult, created, null) ?? created;
    }

    internal ReconstructedHeartlineSample Evaluate(double station, EvaluationSide side = EvaluationSide.Automatic)
    {
        if (Coverage is not PreviewCoverage covered) { throw new InvalidOperationException("The preview has no sampleable coverage."); }
        Check.Argument(station, covered.Interval.Start, covered.Interval.End, side);
        if ((station == covered.Interval.Start && !covered.LeftAtStart && side == EvaluationSide.Left)
            || (station == covered.Interval.End && !covered.RightAtEnd && side == EvaluationSide.Right))
        { throw new ArgumentOutOfRangeException(nameof(side), "The requested side is outside the accepted preview."); }
        return source!.Evaluate(station, side);
    }
}

internal sealed class HeartlinePreviewSession
{
    private readonly object gate = new();
    private readonly object checkpointOwner = new();
    private long latestRevision = -1;
    private Cache? cache;
    private HeartlinePreviewResult? latest;

    internal HeartlinePreviewResult? Latest
    {
        get { lock (gate) { return latest; } }
    }

    internal HeartlinePreviewResult Submit(HeartlinePreviewRequest submission, CancellationToken cancellation = default)
    {
        ArgumentNullException.ThrowIfNull(submission);
        Cache? previous;
        lock (gate)
        {
            if (submission.Revision <= latestRevision)
            { return Result(PreviewStop.Superseded, 0); }
            Volatile.Write(ref latestRevision, submission.Revision);
            previous = cache;
        }

        var budget = new PreviewWorkBudget(submission.WorkLimit, cancellation,
            () => Volatile.Read(ref latestRevision) == submission.Revision);
        var work = new ReconstructionWork(int.MaxValue, budget);
        HeartlineReconstructionRequest request = submission.Reconstruction;
        HeartlineReconstructionSettings settings = submission.Settings;
        HeartlineReconstructionInputs? inputs = null;
        HeartlineReconstructionIntegrator? integrator = null;
        var accepted = new List<HeartlineCheckpoint>();
        double reusedThrough = 0;
        CheckpointRejection rejection = CheckpointRejection.None;
        PreviewStop stop = PreviewStop.Complete;
        HeartlineFailure? failure = null;
        try
        {
            budget.Charge(0);
            settings.Validate();
            if (!submission.FrozenCallbacks && HasOpaqueCallbacks(request, budget))
            { throw work.Fail(HeartlineFailureCode.InvalidInput, "Incremental callbacks must have immutable captures."); }
            inputs = new(request, settings, work);
            if (submission.Interval.End > inputs.Motion.Length)
            { throw work.Fail(HeartlineFailureCode.InvalidInput, "The requested preview exceeds the traversal length."); }

            HeartlineCheckpoint? resume = SelectCheckpoint(submission, previous, inputs, work, accepted, out rejection);
            integrator = new(inputs, settings, work);
            HeartlinePieceBuffer prefix = default;
            if (resume is not null)
            {
                prefix = previous!.Source.Prefix(resume.State.PieceCount);
                reusedThrough = resume.State.Station;
            }
            integrator.Advance(request.InitialUnbankedPose, submission.Interval.End, resume?.State, prefix, Save);
        }
        catch (WorkStoppedException ex)
        {
            stop = ex.Reason switch
            {
                WorkStop.Cancelled => PreviewStop.Cancelled,
                WorkStop.Superseded => PreviewStop.Superseded,
                _ => PreviewStop.BudgetExhausted
            };
        }
        catch (HeartlineReconstructionException ex)
        {
            failure = ex.Failure;
            stop = failure.Code == HeartlineFailureCode.InvalidInput ? PreviewStop.InvalidInput : PreviewStop.NumericalFailure;
        }
        catch (ArgumentException ex)
        {
            failure = work.Fail(HeartlineFailureCode.InvalidInput, ex.Message, inner: ex).Failure;
            stop = PreviewStop.InvalidInput;
        }

        ReconstructedHeartline? source = null;
        PreviewCoverage? coverage = null;
        if (integrator is not null && stop is PreviewStop.Complete or PreviewStop.BudgetExhausted)
        {
            double end = System.Math.Min(integrator.AcceptedStation, submission.Interval.End);
            if (end > submission.Interval.Start)
            {
                source = integrator.Snapshot(request.InitialUnbankedPose.Position, preview: true);
                coverage = new(new(submission.Interval.Start, end), submission.Interval.Start > 0, end < source.LengthMetres);
            }
        }

        lock (gate)
        {
            // Registration and publication share this lock. A revision that lost the race cannot write either cache.
            if (submission.Revision != latestRevision) { return Result(PreviewStop.Superseded, budget.Used, reusedThrough, rejection); }
            if (cancellation.IsCancellationRequested) { return Result(PreviewStop.Cancelled, budget.Used, reusedThrough, rejection); }
            var result = new HeartlinePreviewResult(submission.Revision, submission.Interval, stop, budget.Used,
                reusedThrough, rejection, source is null || accepted.Count == 0 ? null : accepted[^1], coverage, source, failure);
            if (source is not null)
            {
                latest = result;
                cache = new(submission, inputs!, source, accepted.ToArray());
            }
            return result;
        }

        void Save(CheckpointState state)
        {
            ReconstructionTarget incoming = inputs!.Target(state.Station, EvaluationSide.Left, work);
            ReconstructionTarget? outgoing = state.Station < inputs.Motion.Length
                ? inputs.Target(state.Station, EvaluationSide.Right, work) : null;
            accepted.Add(new(checkpointOwner, state, request.InitialUnbankedPose.Position, incoming, outgoing));
        }

        HeartlinePreviewResult Result(PreviewStop reason, int used, double reused = 0,
            CheckpointRejection rejected = CheckpointRejection.None) =>
            new(submission.Revision, submission.Interval, reason, used, reused, rejected, null);
    }

    private HeartlineCheckpoint? SelectCheckpoint(HeartlinePreviewRequest submission, Cache? previous,
        HeartlineReconstructionInputs inputs, ReconstructionWork work, List<HeartlineCheckpoint> accepted,
        out CheckpointRejection rejection)
    {
        HeartlineCheckpoint? preferred = submission.Checkpoint;
        rejection = preferred is null ? CheckpointRejection.None
            : ReferenceEquals(preferred.Owner, checkpointOwner) ? CheckpointRejection.MissingHistory : CheckpointRejection.ForeignSession;
        if (previous is null || previous.Checkpoints.Length == 0) { return null; }

        double changed = FirstChangedStation(previous, submission, inputs, work, out bool canResumeAtChangedSeam);
        int preferredIndex = preferred is null ? -1 : Array.IndexOf(previous.Checkpoints, preferred);
        if (preferredIndex >= 0 && previous.Checkpoints[preferredIndex].State.Station >= changed)
        { rejection = CheckpointRejection.BeyondUnchangedPrefix; }

        for (int i = previous.Checkpoints.Length - 1; i >= 0; i--)
        {
            work.Charge();
            HeartlineCheckpoint candidate = previous.Checkpoints[i];
            if (preferredIndex >= 0 && rejection == CheckpointRejection.MissingHistory && i > preferredIndex) { continue; }
            // At a validated implicit region seam, the accepted
            // incoming piece belongs entirely to the unchanged side. Refresh its outgoing
            // target, rather than integrating the previous region a second time.
            bool resumeAtSeam = preferred is null && canResumeAtChangedSeam && candidate.State.Station == changed;
            if (candidate.State.Station >= changed && !resumeAtSeam)
            {
                if (rejection == CheckpointRejection.None) { rejection = CheckpointRejection.BeyondUnchangedPrefix; }
                continue;
            }
            if (!Valid(candidate, previous, submission, inputs, work, resumeAtSeam, out var outgoing))
            {
                rejection = CheckpointRejection.InvalidState;
                continue;
            }
            if (ReferenceEquals(candidate, preferred)) { rejection = CheckpointRejection.None; }
            accepted.AddRange(previous.Checkpoints.AsSpan(0, i + 1));
            if (resumeAtSeam)
            {
                candidate = new(candidate.Owner, candidate.State, candidate.Origin, candidate.Incoming, outgoing);
                accepted[^1] = candidate;
            }
            return candidate;
        }
        return null;
    }

    private static bool Valid(HeartlineCheckpoint checkpoint, Cache previous, HeartlinePreviewRequest submission,
        HeartlineReconstructionInputs inputs, ReconstructionWork work, bool refreshOutgoing, out ReconstructionTarget? outgoing)
    {
        outgoing = null;
        CheckpointState s = checkpoint.State;
        HeartlineReconstructionSettings settings = submission.Settings;
        ReadOnlySpan<HeartlineIntegratedPiece> pieces = previous.Source.Pieces;
        if (s.PieceCount <= 0 || s.PieceCount > pieces.Length || s.Station <= 0
            || checkpoint.Origin != submission.Reconstruction.InitialUnbankedPose.Position
            || !inputs.HasMatchingBoundary(previous.Inputs, s.Station)
            || !(s.NextStep > 0 && s.NextStep <= settings.MaximumStepMetres)
            || !Within(s.PositionError, settings.PositionToleranceMetres)
            || !Within(s.OutputRounding, settings.PositionToleranceMetres - s.PositionError)
            || !Within(s.AngularError, settings.FrameAngleToleranceRadians)
            || !Within(s.CurvatureResidual, settings.CurvatureTolerancePerMetre)
            || !Within(s.RollResidual, settings.UnbankedRollRateToleranceRadiansPerMetre)
            || !Within(s.StationError, settings.StationMappingToleranceMetres)
            || !Within(s.TimeError, settings.TimeMappingToleranceSeconds))
        { return false; }
        HeartlineIntegratedPiece end = pieces[s.PieceCount - 1];
        if (end.Rotation.End != s.Station || end.EndOffset != s.Offset || end.Rotation.EndRotation != s.Rotation)
        { return false; }
        ReconstructionTarget incoming = inputs.Target(s.Station, EvaluationSide.Left, work);
        outgoing = s.Station < inputs.Motion.Length
            ? inputs.Target(s.Station, EvaluationSide.Right, work) : null;
        return incoming == checkpoint.Incoming && (refreshOutgoing || outgoing == checkpoint.Outgoing)
            && Within(settings.MinimumForwardSpeedMetresPerSecond, incoming.Motion.HeartlineVelocityMetresPerSecond);

        static bool Within(double value, double limit) => double.IsFinite(value) && value >= 0 && value <= limit;
    }

    private static double FirstChangedStation(Cache previous, HeartlinePreviewRequest current,
        HeartlineReconstructionInputs inputs, ReconstructionWork work, out bool canResumeAtChangedSeam)
    {
        canResumeAtChangedSeam = false;
        HeartlineReconstructionRequest old = previous.Request.Reconstruction;
        HeartlineReconstructionRequest next = current.Reconstruction;
        if (!SameSettings(previous.Request.Settings, current.Settings)
            || !ReferenceEquals(old.LongitudinalTrajectory, next.LongitudinalTrajectory)
            || !ReferenceEquals(old.TimeAccelerationBounds, next.TimeAccelerationBounds)
            || !Same(old.InitialUnbankedPose.Position, next.InitialUnbankedPose.Position)
            || !Same(old.InitialUnbankedPose.Orientation, next.InitialUnbankedPose.Orientation)
            || !Same(old.AuthoringTimeAtStartSeconds, next.AuthoringTimeAtStartSeconds)
            || old.LateralChannelId != next.LateralChannelId || old.VerticalChannelId != next.VerticalChannelId
            || inputs.Motion.Length != previous.Inputs.Motion.Length || inputs.TransverseDomain != previous.Inputs.TransverseDomain)
        { return 0; }

        double changed = double.PositiveInfinity;
        for (int i = 0; i < System.Math.Min(old.Regions.Count, next.Regions.Count); i++)
        {
            work.Charge();
            Region a = old.Regions[i], b = next.Regions[i];
            if (Same(a.Start, b.Start) && Same(a.End, b.End)
                && ReferenceEquals(a.Channels[old.LateralChannelId], b.Channels[next.LateralChannelId])
                && ReferenceEquals(a.Channels[old.VerticalChannelId], b.Channels[next.VerticalChannelId]))
            { continue; }
            double nextStation = inputs.StationAtTransverseBoundary(b.Start);
            double previousStation = previous.Inputs.StationAtTransverseBoundary(a.Start);
            changed = System.Math.Min(nextStation, previousStation);
            // A mapped time seam has the same incoming semantics when both revisions
            // contain only SDK-authored functions. Keep the callback opt-in path unchanged.
            bool supportsSeam = inputs.TransverseDomain == ProfileDomain.Distance
                || !previous.Request.FrozenCallbacks && !current.FrozenCallbacks;
            canResumeAtChangedSeam = supportsSeam && i > 0
                && Same(a.Start, b.Start) && Same(nextStation, previousStation)
                && ReferenceEquals(old.Banking, next.Banking) && old.Regions.Count == next.Regions.Count;
            break;
        }
        if (old.Regions.Count != next.Regions.Count)
        {
            int common = System.Math.Min(old.Regions.Count, next.Regions.Count);
            double endOfCommon = common < old.Regions.Count
                ? previous.Inputs.StationAtTransverseBoundary(old.Regions[common].Start)
                : inputs.StationAtTransverseBoundary(next.Regions[common].Start);
            changed = System.Math.Min(changed, endOfCommon);
        }

        changed = System.Math.Min(changed, FirstChangedBank(old.Banking, next.Banking, inputs.Motion.OriginStation, work));
        int shared = System.Math.Min(previous.Inputs.Boundaries.Length, inputs.Boundaries.Length);
        for (int i = 0; i < shared; i++)
        {
            work.Charge();
            double a = previous.Inputs.Boundaries[i], b = inputs.Boundaries[i];
            if (a >= changed || b >= changed) { break; }
            if (a != b || !inputs.HasMatchingBoundary(previous.Inputs, a))
            {
                canResumeAtChangedSeam = false;
                return System.Math.Min(a, b);
            }
        }
        return changed;
    }

    private static bool SameSettings(HeartlineReconstructionSettings a, HeartlineReconstructionSettings b) =>
        ReferenceEquals(a, b) || (Same(a.PositionToleranceMetres, b.PositionToleranceMetres)
            && Same(a.FrameAngleToleranceRadians, b.FrameAngleToleranceRadians)
            && Same(a.CurvatureTolerancePerMetre, b.CurvatureTolerancePerMetre)
            && Same(a.UnbankedRollRateToleranceRadiansPerMetre, b.UnbankedRollRateToleranceRadiansPerMetre)
            && Same(a.BankJoinToleranceRadians, b.BankJoinToleranceRadians)
            && Same(a.StationMappingToleranceMetres, b.StationMappingToleranceMetres)
            && Same(a.TimeMappingToleranceSeconds, b.TimeMappingToleranceSeconds)
            && Same(a.MinimumForwardSpeedMetresPerSecond, b.MinimumForwardSpeedMetresPerSecond)
            && Same(a.MaximumStepMetres, b.MaximumStepMetres) && a.MaximumWork == b.MaximumWork
            && Same(a.AccelerationJoinTolerances, b.AccelerationJoinTolerances)
            && Same(a.PermittedCurvatureStepCoordinates, b.PermittedCurvatureStepCoordinates));

    private static bool Same(IReadOnlyList<double> a, IReadOnlyList<double> b)
    {
        if (a.Count != b.Count) { return false; }
        for (int i = 0; i < a.Count; i++) { if (!Same(a[i], b[i])) { return false; } }
        return true;
    }

    private static bool Same(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    private static bool Same(double? a, double? b) => a is double value ? b is double other && Same(value, other) : !b.HasValue;
    private static bool Same(Vector3d a, Vector3d b) => Same(a.X, b.X) && Same(a.Y, b.Y) && Same(a.Z, b.Z);
    private static bool Same(Quaterniond a, Quaterniond b) => Same(a.X, b.X) && Same(a.Y, b.Y) && Same(a.Z, b.Z) && Same(a.W, b.W);

    private static double FirstChangedBank(ScalarTimeline? old, ScalarTimeline? next, double origin, ReconstructionWork work)
    {
        if (ReferenceEquals(old, next)) { return double.PositiveInfinity; }
        if (old is null || next is null || old.Boundary != next.Boundary || old.Boundary == BoundaryPolicy.Repeat)
        { return 0; }
        int common = System.Math.Min(old.Segments.Count, next.Segments.Count);
        for (int i = 0; i < common; i++)
        {
            work.Charge();
            if (!ReferenceEquals(old.Segments[i], next.Segments[i]))
            { return System.Math.Max(0, System.Math.Min(old.Segments[i].Minimum, next.Segments[i].Minimum) - origin); }
        }
        if (old.Segments.Count == next.Segments.Count) { return double.PositiveInfinity; }
        var more = old.Segments.Count > common ? old.Segments : next.Segments;
        return System.Math.Max(0, more[common].Minimum - origin);
    }

    private static bool HasOpaqueCallbacks(HeartlineReconstructionRequest request, PreviewWorkBudget budget)
    {
        if (request.TimeAccelerationBounds is not null || request.Banking is not null && Opaque(request.Banking)) { return true; }
        foreach (var region in request.Regions)
        {
            budget.Charge();
            if ((region.Channels.TryGetValue(request.LateralChannelId, out var lateral) && Opaque(lateral))
                || (region.Channels.TryGetValue(request.VerticalChannelId, out var vertical) && Opaque(vertical)))
            { return true; }
        }
        foreach (var binding in request.LongitudinalTrajectory.Profile.Regions)
        {
            budget.Charge();
            if (Opaque(binding.Region.Channels[binding.ChannelId])) { return true; }
        }
        return false;

        bool Opaque(IScalarFunction function)
        {
            budget.Charge();
            switch (function)
            {
                case EasingFunction easing: return easing.Kind == EasingKind.Custom;
                case RiseHoldFallEnvelope or ScalarSpline: return false;
                case ScalarFunction scalar: return OpaqueKernel(scalar.Kernel);
                case FunctionSegment segment: return segment.Scale != 0 && Opaque(segment.Function);
                case ScalarTimeline timeline:
                    foreach (var segment in timeline.Segments) { if (Opaque(segment)) { return true; } }
                    return false;
                default: return true;
            }
        }

        bool OpaqueKernel(IKernelFunction function)
        {
            budget.Charge();
            switch (function)
            {
                case KernelConstant or KernelStep or KernelPolynomial or KernelHermite or KernelEnvelope: return false;
                case KernelEasing easing: return easing.Kind == KernelEasingKind.Custom;
                case KernelAffineFunction affine: return affine.Scale != 0 && OpaqueKernel(affine.Source);
                case KernelSegment segment: return segment.Scale != 0 && OpaqueKernel(segment.Function);
                case KernelComposition composition: return OpaqueKernel(composition.Outer) || OpaqueKernel(composition.Inner);
                case KernelTimeline timeline:
                    foreach (IKernelFunction piece in timeline.Segments) { if (OpaqueKernel(piece)) { return true; } }
                    return false;
                case ScalarFunctionBridge bridge: return Opaque(bridge.Source);
                default: return true;
            }
        }
    }

    private sealed record Cache(HeartlinePreviewRequest Request, HeartlineReconstructionInputs Inputs,
        ReconstructedHeartline Source, HeartlineCheckpoint[] Checkpoints);
}
