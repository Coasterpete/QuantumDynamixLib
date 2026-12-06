using System;
using System.Collections.Generic;
using System.Linq;

namespace QuantumDynamix.Operations;

/// <summary>A positive-length occupied interval on one physical edge, in rear-to-front order.</summary>
/// <param name="Traversal">Directed edge containing the interval.</param>
/// <param name="StartStationMetres">Rearward end of the interval in edge-local metres.</param>
/// <param name="EndStationMetres">Forward end of the interval in edge-local metres.</param>
public readonly record struct RideEdgeSpan(RideTraversal Traversal, double StartStationMetres, double EndStationMetres);

/// <summary>An immutable train localization snapshot on one or several connected physical edges.</summary>
public sealed class RideTrainLocation
{
    /// <summary>Positive-length occupied spans in rear-to-front order. Empty means known off the modeled route graph.</summary>
    public IReadOnlyList<RideEdgeSpan> Spans { get; }
    /// <summary>Caller-assigned pass index used to distinguish repeated visits.</summary>
    public int Pass { get; }

    /// <summary>Copies spans in physical traversal order.</summary>
    /// <param name="spans">Consecutive occupied intervals. The replay checks edge geometry and active connectivity.</param>
    /// <param name="pass">Nonnegative logical pass index.</param>
    public RideTrainLocation(IEnumerable<RideEdgeSpan> spans, int pass = 0)
    {
        ArgumentNullException.ThrowIfNull(spans);
        ArgumentOutOfRangeException.ThrowIfNegative(pass);
        Spans = Array.AsReadOnly(spans.ToArray());
        Pass = pass;
    }
}

/// <summary>Input for deterministic replay. Times sort first, then the caller's unique order at that time.</summary>
/// <param name="TimeSeconds">Finite nonnegative simulation clock time in seconds.</param>
/// <param name="Order">Caller-selected tie breaker for simultaneous events.</param>
public abstract record RideOperationalEvent(double TimeSeconds, int Order);

/// <summary>Updates the physical localization of one train.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
/// <param name="TrainId">Train identifier.</param>
/// <param name="Location">Accepted physical extent. Null means unknown localization.</param>
public sealed record RideLocalizationEvent(double TimeSeconds, int Order, string TrainId, RideTrainLocation? Location)
    : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Requests the atomic reservation or explicit release of a directed route.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
/// <param name="TrainId">Reservation owner.</param>
/// <param name="RouteId">Route and all of its physical blocks.</param>
/// <param name="Release">True to release an owned reservation.</param>
public sealed record RideReservationEvent(double TimeSeconds, int Order, string TrainId, string RouteId, bool Release = false)
    : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Requests or releases one block independently of a whole-route reservation.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
/// <param name="TrainId">Reservation owner.</param>
/// <param name="BlockId">Physical block to reserve.</param>
/// <param name="Release">True to release an owned individual block reservation.</param>
public sealed record RideBlockReservationEvent(double TimeSeconds, int Order, string TrainId, string BlockId, bool Release = false)
    : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Dispatches a train after station dwell and an atomic outbound reservation.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
/// <param name="TrainId">Train fully within the station block.</param>
/// <param name="StationId">Departure station.</param>
/// <param name="RouteId">Outbound route starting with the occupied station edge.</param>
public sealed record RideDispatchEvent(double TimeSeconds, int Order, string TrainId, string StationId, string RouteId)
    : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Updates a moving assembly pose and its simulated interlock.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
/// <param name="MovingEdgeId">Carried physical edge identifier.</param>
/// <param name="Pose">New assembly pose and dock state.</param>
public sealed record RideTrackPoseEvent(double TimeSeconds, int Order, string MovingEdgeId, RideTrackPose Pose)
    : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Enters the operational fault state.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
/// <param name="Reason">Caller-supplied simulation fault description.</param>
public sealed record RideFaultEvent(double TimeSeconds, int Order, string Reason) : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Clears a fault once all locations are known and physical blocks have no conflicting train occupants.</summary>
/// <param name="TimeSeconds">Simulation time in seconds.</param>
/// <param name="Order">Same-time event order.</param>
public sealed record RideResetEvent(double TimeSeconds, int Order) : RideOperationalEvent(TimeSeconds, Order);

/// <summary>Disposition of an operational simulation event.</summary>
public enum RideEventStatus
{
    /// <summary>The state transition completed.</summary>
    Applied,
    /// <summary>Required locations are unknown.</summary>
    UnknownOccupancy,
    /// <summary>A physical block or edge belongs to a competing train.</summary>
    OccupancyConflict,
    /// <summary>A competing route reservation conflicts with the requested path.</summary>
    ReservationConflict,
    /// <summary>The caller does not hold the requested reservation.</summary>
    NoOwnedReservation,
    /// <summary>The route or moving edge fails its alignment or interlock checks.</summary>
    ConnectionUnavailable,
    /// <summary>The train is outside the station, has insufficient dwell, or has already departed.</summary>
    StationNotReady,
    /// <summary>Operational commands are blocked while the replay is faulted.</summary>
    Faulted,
    /// <summary>Data cannot localize the train on a connected physical path.</summary>
    InvalidLocalization,
    /// <summary>An event refers to an unknown definition or invalid parameter.</summary>
    InvalidInput
}

/// <summary>Journal entry from deterministic operational replay.</summary>
/// <param name="Event">Original input event.</param>
/// <param name="Status">Outcome at its ordered processing time.</param>
public readonly record struct RideEventResult(RideOperationalEvent Event, RideEventStatus Status);

/// <summary>Physical block occupancy at the final accepted replay state.</summary>
/// <param name="BlockId">Block ID.</param>
/// <param name="Occupancy">Known occupied, known unoccupied, or unknown.</param>
/// <param name="OccupyingTrainIds">Known occupying trains in roster order.</param>
/// <param name="ReservedTrainId">Reservation owner when the block is reserved.</param>
public readonly record struct RideBlockState(string BlockId, BlockOccupancy Occupancy,
    IReadOnlyList<string> OccupyingTrainIds, string? ReservedTrainId);

/// <summary>A successful station dispatch in the operational event replay.</summary>
/// <param name="TimeSeconds">Departure time in seconds.</param>
/// <param name="StationId">Departure station.</param>
/// <param name="TrainId">Dispatched train.</param>
/// <param name="Seats">Theoretical seat count.</param>
public readonly record struct RideDispatch(double TimeSeconds, string StationId, string TrainId, int Seats);

/// <summary>Termination of the deterministic replay.</summary>
public enum RideReplayStatus
{
    /// <summary>Every input event was processed.</summary>
    Complete,
    /// <summary>The event work limit was reached.</summary>
    WorkBudgetExhausted,
    /// <summary>Cancellation was observed before the remaining events.</summary>
    Cancelled
}

/// <summary>Theoretical capacity measured by successful modeled dispatches in a half-open time window.</summary>
/// <param name="Dispatches">Successful departures in the window.</param>
/// <param name="Seats">Sum of dispatched passenger places.</param>
/// <param name="SeatsPerHour">Dispatched places divided by elapsed hours in the window.</param>
public readonly record struct RideCapacity(int Dispatches, long Seats, double SeatsPerHour);
