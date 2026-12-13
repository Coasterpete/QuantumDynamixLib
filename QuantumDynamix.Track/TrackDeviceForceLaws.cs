using System;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Physics;

namespace QuantumDynamix.Track;

/// <summary>Holding effort at a localized stop, in N signed toward increasing station.</summary>
public readonly record struct AntiRollbackReaction(double AppliedForceNewtons, bool Engaged, bool Overloaded);

/// <summary>Opt-in effort laws for route models that already own device engagement and event timing.</summary>
public static class TrackDeviceForceLaws
{
    /// <summary>Passive magnetic brake force (N) from a supplied magnitude curve versus speed (m/s).</summary>
    /// <remarks>Force opposes signed station velocity. At rest it is zero. Existing direct-request device profiles retain their semantics.</remarks>
    public static double MagneticBrake(double signedSpeed, IScalarFunction forceMagnitude) =>
        ParameterizedLoads.OpposingCurveValue(signedSpeed, forceMagnitude);

    /// <summary>Clamps a signed force request to the negative and positive available force magnitudes (N).</summary>
    public static double ForceLimitedPropulsion(double requestedNewtons, double reverseLimitNewtons, double forwardLimitNewtons)
    {
        Check.Finite(requestedNewtons, nameof(requestedNewtons));
        ParameterizedLoads.NonnegativeFinite(reverseLimitNewtons, nameof(reverseLimitNewtons));
        ParameterizedLoads.NonnegativeFinite(forwardLimitNewtons, nameof(forwardLimitNewtons));
        return System.Math.Clamp(requestedNewtons, -reverseLimitNewtons, forwardLimitNewtons);
    }

    /// <summary>Computes ideal one-way holding effort after a zero-speed event has been localized.</summary>
    /// <remarks>The allowed direction releases the device. An overload reports the finite available effort and leaves
    /// the remaining force for the model to integrate. The law supplies no impact or sliding response after rollback starts.</remarks>
    public static AntiRollbackReaction AntiRollback(bool armed, TrackTravelDirection allowedDirection,
        double signedSpeed, double freeForceNewtons, double holdingLimitNewtons)
    {
        if (!Enum.IsDefined(allowedDirection)) { throw new ArgumentOutOfRangeException(nameof(allowedDirection)); }
        Check.Finite(signedSpeed, nameof(signedSpeed));
        Check.Finite(freeForceNewtons, nameof(freeForceNewtons));
        ParameterizedLoads.NonnegativeFinite(holdingLimitNewtons, nameof(holdingLimitNewtons));
        if (!armed || signedSpeed != 0) { return default; }
        int direction = (int)allowedDirection;
        double requested = -direction * freeForceNewtons;
        if (requested <= 0) { return default; }
        return new(direction * System.Math.Min(requested, holdingLimitNewtons), true, requested > holdingLimitNewtons);
    }
}
