using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Telemetry;

namespace QuantumDynamix.Operations;

/// <summary>Snapshot of the accepted clock and frozen model state. Include pending inputs in the model state for replay.</summary>
public readonly record struct EngineeringClockCheckpoint<TState>(double EpochSeconds, double NominalStepSeconds,
    double AcceptedTimeSeconds, long NextNominalTick, long NextSequence, TState State);

/// <summary>One trial interval. The model may shorten it to an event or an approved adaptive boundary.</summary>
public readonly record struct EngineeringStepContext<TState>(double StartTimeSeconds, double EndLimitSeconds,
    long Sequence, int RemainingWork, TState State);

/// <summary>Trial result. A null record retains the previous accepted state and reports an unresolved interval.</summary>
public readonly record struct EngineeringStepAttempt<TState>(TState State, AcceptedStepRecord? Record, int WorkUsed,
    string? Diagnostic = null);

/// <summary>Reason advancement stopped at the last accepted state.</summary>
public enum EngineeringAdvanceStatus
{
    /// <summary>Accepted time reached the requested target.</summary>
    ReachedTarget,
    /// <summary>Clock advancement is suspended.</summary>
    Paused,
    /// <summary>Advancement stopped at its work budget.</summary>
    WorkLimit,
    /// <summary>The recorder could not accept another step.</summary>
    RecordingBackpressure,
    /// <summary>Evidence is insufficient to determine the requested quantity.</summary>
    Unresolved,
    /// <summary>Cooperative cancellation stopped the operation.</summary>
    Cancelled,
    /// <summary>Further advancement would exceed the current pacing allowance.</summary>
    PacingBoundary
}

/// <summary>Accepted clock time and termination. Remaining time is simulated time, in seconds.</summary>
public readonly record struct EngineeringAdvanceResult(EngineeringAdvanceStatus Status, double AcceptedTimeSeconds,
    double RemainingTimeSeconds, int WorkUsed, string? Diagnostic = null);

/// <summary>Model-independent binary64 simulation clock with accepted-step publication.</summary>
/// <remarks>Advancement is single-writer. Model state used in current and trial checkpoints must be immutable.
/// Models localize physical and scheduled events and return the accepted event batch in the declared phase order.
/// Use the lossless reader for engineering recording, or <see cref="Latest"/> for best-effort presentation.</remarks>
public sealed class EngineeringSimulationClock<TState>
{
    private readonly object gate = new();
    private readonly Queue<AcceptedStepRecord>? recording;
    private readonly int recordingCapacity;
    private EngineeringClockCheckpoint<TState> checkpoint;
    private AcceptedStepRecord? latest;
    private int advancing;
    private int paused;

    /// <summary>Initializes a fixed-step simulation with an accepted state and pacing controls.</summary>
    public EngineeringSimulationClock(double epochSeconds, double nominalStepSeconds, TState initialState, int recordingCapacity = 0)
        : this(new(epochSeconds, nominalStepSeconds, epochSeconds, 1, 0, initialState), recordingCapacity) { }

    /// <summary>Restarts numerical advancement from an accepted checkpoint with a new output buffer.</summary>
    public EngineeringSimulationClock(EngineeringClockCheckpoint<TState> checkpoint, int recordingCapacity = 0)
    {
        EngineeringSnapshot.ValidateTime(checkpoint.EpochSeconds, nameof(checkpoint));
        EngineeringSnapshot.ValidateTime(checkpoint.AcceptedTimeSeconds, nameof(checkpoint));
        double boundary = NominalBoundary(checkpoint);
        if (!double.IsFinite(checkpoint.NominalStepSeconds) || checkpoint.NominalStepSeconds <= 0
            || checkpoint.NextNominalTick <= 0 || checkpoint.NextSequence < 0
            || checkpoint.AcceptedTimeSeconds < checkpoint.EpochSeconds || !(boundary > checkpoint.AcceptedTimeSeconds)
            || !double.IsFinite(boundary)
            || Boundary(checkpoint, checkpoint.NextNominalTick - 1) > checkpoint.AcceptedTimeSeconds)
        { throw new ArgumentException("The accepted time must lie within its nominal tick interval.", nameof(checkpoint)); }
        ArgumentOutOfRangeException.ThrowIfNegative(recordingCapacity);
        this.checkpoint = checkpoint;
        this.recordingCapacity = recordingCapacity;
        if (recordingCapacity > 0) { recording = new(); }
    }

    /// <summary>Captures the current accepted clock state for restart.</summary>
    public EngineeringClockCheckpoint<TState> Capture() { lock (gate) { return checkpoint; } }
    /// <summary>Most recent accepted state.</summary>
    public AcceptedStepRecord? Latest => Volatile.Read(ref latest);
    /// <summary>Suspends advancement while retaining the accepted state.</summary>
    public void Pause() => Volatile.Write(ref paused, 1);
    /// <summary>Allows subsequent advancement from the retained state.</summary>
    public void Resume() => Volatile.Write(ref paused, 0);

    /// <summary>Reads and releases the next lossless recording batch. A capacity of zero disables this queue.</summary>
    public bool TryRead(out AcceptedStepRecord? record)
    {
        lock (gate)
        {
            record = null;
            return recording is not null && recording.TryDequeue(out record);
        }
    }

    /// <summary>Advances on the simulation time axis under a deterministic model work limit.</summary>
    /// <remarks>Use this for an explicit simulated stop time. Use <see cref="AdvancePacedThrough"/> for a
    /// wall-clock-derived horizon, which never introduces a numerical boundary.</remarks>
    public EngineeringAdvanceResult AdvanceTo(double targetTimeSeconds, int workLimit,
        Func<EngineeringStepContext<TState>, CancellationToken, EngineeringStepAttempt<TState>> advanceModel,
        CancellationToken cancellation = default) => Advance(targetTimeSeconds, workLimit, advanceModel, false, cancellation);

    /// <summary>Advances complete nominal intervals up to a horizon, without splitting at the horizon.</summary>
    /// <remarks>Map elapsed wall time to the horizon using the desired playback scale and a pause-adjusted origin.
    /// Different call cadences use the same numerical subdivisions when the simulated inputs and terminal time agree.</remarks>
    public EngineeringAdvanceResult AdvancePacedThrough(double targetTimeSeconds, int workLimit,
        Func<EngineeringStepContext<TState>, CancellationToken, EngineeringStepAttempt<TState>> advanceModel,
        CancellationToken cancellation = default) => Advance(targetTimeSeconds, workLimit, advanceModel, true, cancellation);

    private EngineeringAdvanceResult Advance(double targetTimeSeconds, int workLimit,
        Func<EngineeringStepContext<TState>, CancellationToken, EngineeringStepAttempt<TState>> advanceModel,
        bool paced, CancellationToken cancellation)
    {
        EngineeringSnapshot.ValidateTime(targetTimeSeconds, nameof(targetTimeSeconds));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(workLimit);
        ArgumentNullException.ThrowIfNull(advanceModel);
        if (Interlocked.Exchange(ref advancing, 1) != 0) { throw new InvalidOperationException("The clock already has a writer."); }
        try
        {
            var before = Capture();
            if (targetTimeSeconds < before.AcceptedTimeSeconds) { throw new ArgumentOutOfRangeException(nameof(targetTimeSeconds)); }
            int work = 0;
            while (before.AcceptedTimeSeconds < targetTimeSeconds)
            {
                if (cancellation.IsCancellationRequested) { return Stop(EngineeringAdvanceStatus.Cancelled); }
                if (Volatile.Read(ref paused) != 0) { return Stop(EngineeringAdvanceStatus.Paused); }
                if (work == workLimit) { return Stop(EngineeringAdvanceStatus.WorkLimit); }
                lock (gate)
                {
                    if (recording?.Count == recordingCapacity) { return Stop(EngineeringAdvanceStatus.RecordingBackpressure); }
                }

                double nominal = NominalBoundary(before);
                if (!double.IsFinite(nominal) || !(nominal > before.AcceptedTimeSeconds) || before.NextSequence == long.MaxValue)
                { return Stop(EngineeringAdvanceStatus.Unresolved, "The next nominal time or record sequence is unrepresentable."); }
                if (paced && nominal > targetTimeSeconds) { return Stop(EngineeringAdvanceStatus.PacingBoundary); }
                double end = System.Math.Min(nominal, targetTimeSeconds);
                EngineeringStepAttempt<TState> trial;
                try
                {
                    trial = advanceModel(new(before.AcceptedTimeSeconds, end, before.NextSequence,
                        workLimit - work, before.State), cancellation);
                }
                catch (OperationCanceledException) when (cancellation.IsCancellationRequested)
                { return Stop(EngineeringAdvanceStatus.Cancelled); }
                if (trial.WorkUsed <= 0 || trial.WorkUsed > workLimit - work)
                { throw new InvalidOperationException("A trial must charge positive work within its allowance."); }
                work += trial.WorkUsed;
                if (cancellation.IsCancellationRequested) { return Stop(EngineeringAdvanceStatus.Cancelled); }
                if (trial.Record is not AcceptedStepRecord accepted) { return Stop(EngineeringAdvanceStatus.Unresolved, trial.Diagnostic); }
                double time = accepted.Snapshot.TimeSeconds;
                if (accepted.Sequence != before.NextSequence || accepted.StartTimeSeconds != before.AcceptedTimeSeconds || time > end)
                { throw new InvalidOperationException("The accepted record does not belong to the trial interval."); }
                if (time == nominal && before.NextNominalTick == long.MaxValue)
                { return Stop(EngineeringAdvanceStatus.Unresolved, "Nominal tick index exceeds integer range."); }

                var next = before with { AcceptedTimeSeconds = time, NextSequence = before.NextSequence + 1,
                    NextNominalTick = before.NextNominalTick + (time == nominal ? 1 : 0), State = trial.State };
                if (time == nominal)
                {
                    double successor = NominalBoundary(next);
                    if (!(successor > time) || !double.IsFinite(successor))
                    { return Stop(EngineeringAdvanceStatus.Unresolved, "The next checkpoint boundary is unrepresentable."); }
                }
                before = next;
                lock (gate)
                {
                    recording?.Enqueue(accepted);
                    checkpoint = before;
                    Volatile.Write(ref latest, accepted);
                }
            }
            return Stop(EngineeringAdvanceStatus.ReachedTarget);

            EngineeringAdvanceResult Stop(EngineeringAdvanceStatus status, string? detail = null) =>
                new(status, before.AcceptedTimeSeconds, targetTimeSeconds - before.AcceptedTimeSeconds, work, detail);
        }
        finally { Volatile.Write(ref advancing, 0); }
    }

    private static double NominalBoundary(EngineeringClockCheckpoint<TState> at) =>
        Boundary(at, at.NextNominalTick);

    private static double Boundary(EngineeringClockCheckpoint<TState> at, long tick) =>
        System.Math.FusedMultiplyAdd(tick, at.NominalStepSeconds, at.EpochSeconds);
}
