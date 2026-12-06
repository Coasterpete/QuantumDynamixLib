using System;
using System.Threading;

namespace QuantumDynamix.Math.Numerics;

internal enum WorkStop { Cancelled, Superseded, BudgetExhausted }

internal sealed class WorkStoppedException(WorkStop reason) : Exception
{
    internal WorkStop Reason { get; } = reason;
}

// Shared by the reconstruction and every nested trajectory query for one preview.
internal sealed class PreviewWorkBudget(int limit, CancellationToken cancellation, Func<bool> isCurrent)
{
    internal int Used { get; private set; }
    internal int Remaining => limit - Used;

    internal void Charge(int count = 1)
    {
        if (!isCurrent()) { throw new WorkStoppedException(WorkStop.Superseded); }
        if (cancellation.IsCancellationRequested) { throw new WorkStoppedException(WorkStop.Cancelled); }
        if (count > limit - Used) { throw new WorkStoppedException(WorkStop.BudgetExhausted); }
        Used += count;
    }
}
