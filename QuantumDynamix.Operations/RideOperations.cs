using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using System.Threading;
using QuantumDynamix.Track;

namespace QuantumDynamix.Operations;

/// <summary>Immutable final state, journal, and dispatch ledger from an operational replay.</summary>
public sealed class RideReplayResult
{
    /// <summary>Whether all supplied events were processed.</summary>
    public RideReplayStatus Status { get; }
    /// <summary>Disposition of each processed event, in chronological order.</summary>
    public IReadOnlyList<RideEventResult> Events { get; }
    /// <summary>Final physical block state in graph definition order.</summary>
    public IReadOnlyList<RideBlockState> Blocks { get; }
    /// <summary>Accepted train locations by ID. Null values represent unknown occupancy.</summary>
    public IReadOnlyDictionary<string, RideTrainLocation?> Locations { get; }
    /// <summary>Route ID to reservation owner.</summary>
    public IReadOnlyDictionary<string, string> Reservations { get; }
    /// <summary>Final assembly pose and interlock by moving edge ID.</summary>
    public IReadOnlyDictionary<string, RideTrackPose> MovingTrackPoses { get; }
    /// <summary>Successful modeled dispatches in chronological order.</summary>
    public IReadOnlyList<RideDispatch> Dispatches { get; }
    /// <summary>Active fault description, or null while operational.</summary>
    public string? FaultReason { get; }

    internal RideReplayResult(RideReplayStatus status, IReadOnlyList<RideEventResult> events,
        IReadOnlyList<RideBlockState> blocks, Dictionary<string, RideTrainLocation?> locations,
        Dictionary<string, string> reservations, Dictionary<string, RideTrackPose> poses,
        IReadOnlyList<RideDispatch> dispatches, string? faultReason)
    {
        Status = status;
        Events = events;
        Blocks = blocks;
        Locations = new ReadOnlyDictionary<string, RideTrainLocation?>(locations);
        Reservations = new ReadOnlyDictionary<string, string>(reservations);
        MovingTrackPoses = new ReadOnlyDictionary<string, RideTrackPose>(poses);
        Dispatches = dispatches;
        FaultReason = faultReason;
    }

    /// <summary>Computes theoretical dispatch capacity from the processed ledger over an observation window.</summary>
    /// <param name="startSeconds">Inclusive time in seconds.</param>
    /// <param name="endSeconds">Exclusive time in seconds.</param>
    /// <param name="stationId">Optional station filter.</param>
    /// <remarks>The caller chooses the observation window. In a partial replay, only windows ending at or before the last processed time have complete coverage.</remarks>
    public RideCapacity MeasureCapacity(double startSeconds, double endSeconds, string? stationId = null)
    {
        if (!double.IsFinite(startSeconds) || !double.IsFinite(endSeconds) || startSeconds < 0 || endSeconds <= startSeconds)
        { throw new ArgumentOutOfRangeException(nameof(endSeconds), "Supply a positive, finite observation window."); }
        if (Status != RideReplayStatus.Complete && (Events.Count == 0 || endSeconds > Events[^1].Event.TimeSeconds))
        { throw new InvalidOperationException("The partial replay does not cover this observation window."); }
        int count = 0;
        long seats = 0;
        foreach (RideDispatch dispatch in Dispatches)
        {
            if (dispatch.TimeSeconds >= endSeconds) { break; }
            if (dispatch.TimeSeconds >= startSeconds && (stationId is null || stationId == dispatch.StationId))
            { count++; seats += dispatch.Seats; }
        }
        double hourly = seats / (endSeconds - startSeconds) * 3600;
        if (!double.IsFinite(hourly)) { throw new ArithmeticException("The hourly capacity exceeds finite range."); }
        return new(count, seats, hourly);
    }
}

/// <summary>Deterministic operational simulation over caller-supplied times and accepted train locations.</summary>
/// <remarks>Each call uses independent state. Equal-time events are processed in ascending caller-supplied order.</remarks>
public static class RideOperations
{
    /// <summary>Replays events into a fresh operational state and returns an immutable snapshot.</summary>
    /// <param name="graph">Physical topology and operational definitions.</param>
    /// <param name="events">Finite list of events. Each (time, order) pair must be unique.</param>
    /// <param name="maximumEvents">Maximum number of ordered state transitions to attempt, including rejections.</param>
    /// <param name="cancellationToken">Cancellation checked before copying input, before processing, and between events.</param>
    /// <returns>The accepted event prefix, current simulator state, and replay termination reason.</returns>
    public static RideReplayResult Replay(RideRouteGraph graph, IReadOnlyList<RideOperationalEvent> events,
        int maximumEvents = int.MaxValue, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(graph);
        ArgumentNullException.ThrowIfNull(events);
        ArgumentOutOfRangeException.ThrowIfNegative(maximumEvents);
        var state = new ReplayState(graph);
        if (cancellationToken.IsCancellationRequested)
        { return state.Finish(RideReplayStatus.Cancelled, []); }

        var queue = new RideOperationalEvent[events.Count];
        for (int i = 0; i < events.Count; i++)
        {
            if (cancellationToken.IsCancellationRequested) { return state.Finish(RideReplayStatus.Cancelled, []); }
            RideOperationalEvent item = events[i];
            if (item is null || !double.IsFinite(item.TimeSeconds) || item.TimeSeconds < 0)
            { throw new ArgumentException("Event times must be finite and nonnegative.", nameof(events)); }
            queue[i] = item;
        }

        Array.Sort(queue, static (a, b) =>
        {
            int byTime = a.TimeSeconds.CompareTo(b.TimeSeconds);
            return byTime == 0 ? a.Order.CompareTo(b.Order) : byTime;
        });
        for (int i = 1; i < queue.Length; i++)
        {
            if (queue[i - 1].TimeSeconds == queue[i].TimeSeconds && queue[i - 1].Order == queue[i].Order)
            { throw new ArgumentException("Same-time events must have distinct order values.", nameof(events)); }
        }

        var journal = new List<RideEventResult>(System.Math.Min(queue.Length, maximumEvents));
        foreach (RideOperationalEvent item in queue)
        {
            if (cancellationToken.IsCancellationRequested)
            { return state.Finish(RideReplayStatus.Cancelled, journal); }
            if (journal.Count == maximumEvents)
            { return state.Finish(RideReplayStatus.WorkBudgetExhausted, journal); }
            journal.Add(new(item, state.Apply(item)));
        }
        return state.Finish(RideReplayStatus.Complete, journal);
    }

    // Frozen operations state for the accepted-step runner. Trials fork before applying an equal-time batch.
    // The established Replay entry point retains its caller-ordered semantics.
    internal sealed class PhasedState
    {
        private readonly ReplayState state;
        internal double? TimeSeconds { get; }
        internal RideReplayResult Snapshot { get; }

        internal PhasedState(RideRouteGraph graph) : this(new ReplayState(graph), null, []) { }

        private PhasedState(ReplayState state, double? time, List<RideEventResult> journal)
        {
            this.state = state;
            TimeSeconds = time;
            Snapshot = state.Finish(RideReplayStatus.Complete, journal);
        }

        internal PhasedState Advance(double time, IReadOnlyList<RideOperationalEvent> batch,
            IReadOnlySet<string>? stoppedTrains = null)
        {
            ArgumentNullException.ThrowIfNull(batch);
            if (!double.IsFinite(time) || time < 0 || TimeSeconds is double previous && time <= previous)
            { throw new ArgumentOutOfRangeException(nameof(time), "Submit strictly increasing, resolved event times."); }
            var order = new HashSet<int>();
            var observedTrains = new HashSet<string>(StringComparer.Ordinal);
            foreach (RideOperationalEvent item in batch)
            {
                if (item is null || item.TimeSeconds != time || item.Order < 0 || !order.Add(item.Order))
                { throw new ArgumentException("Each event must have the batch time and a distinct nonnegative order.", nameof(batch)); }
                if (item is RideLocalizationEvent { TrainId: string trainId } && !observedTrains.Add(trainId))
                { throw new ArgumentException("Submit one accepted footprint per train at the batch time.", nameof(batch)); }
            }

            var candidate = new ReplayState(state);
            var journal = new List<RideEventResult>(batch.Count);
            var observations = new List<(int Index, string Train)>();
            var queue = batch.OrderBy(Phase).ThenBy(item => item.Order).ToArray();
            int index = 0;
            while (index < queue.Length && Phase(queue[index]) <= 1)
            {
                RideOperationalEvent item = queue[index++];
                if (item is RideLocalizationEvent observation)
                {
                    var result = candidate.SetLocation(observation);
                    if (result == RideEventStatus.Applied && observation.Location is not null)
                    { observations.Add((journal.Count, observation.TrainId)); }
                    journal.Add(new(item, result));
                }
                else { journal.Add(new(item, candidate.Apply(item))); }
            }
            // Test observed footprints against the complete accepted set, never intermediate updates.
            var detected = new HashSet<int>();
            foreach (var (entry, train) in observations)
            {
                if (candidate.ObservedConflict(train, includeReservations: false)) { MarkConflict(entry); }
            }
            while (index < queue.Length && Phase(queue[index]) == 2)
            {
                RideOperationalEvent item = queue[index++];
                journal.Add(new(item, candidate.ApplyProtectedRelease(item)));
            }
            foreach (var (entry, train) in observations)
            {
                if (!detected.Contains(entry) && candidate.ObservedConflict(train, includeReservations: true)) { MarkConflict(entry); }
            }
            while (index < queue.Length)
            {
                RideOperationalEvent item = queue[index++];
                RideEventStatus status = item is RideTrackPoseEvent move
                    ? candidate.ApplyProtectedMove(move, stoppedTrains) : candidate.Apply(item);
                journal.Add(new(item, status));
            }
            return new(candidate, time, journal);

            void MarkConflict(int entry)
            {
                detected.Add(entry);
                journal[entry] = journal[entry] with { Status = RideEventStatus.OccupancyConflict };
            }
        }

        private static int Phase(RideOperationalEvent item) => item switch
        {
            RideFaultEvent => 0,
            RideLocalizationEvent => 1,
            RideReservationEvent { Release: true } or RideBlockReservationEvent { Release: true } => 2,
            RideTrackPoseEvent => 3,
            _ => 4
        };
    }

    // Model admission sorts and validates commands. Each accepted time starts with
    // one localization (order -1). A failed trial can only mutate its private copy.
    internal sealed class SessionState
    {
        private readonly ReplayState state;
        internal RideReplayResult Result { get; }

        internal SessionState(RideRouteGraph graph, SessionState? previous, RideLocalizationEvent location,
            IReadOnlyList<RideOperationalEvent> commands, int start, int end, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            state = previous == null ? new ReplayState(graph) : new ReplayState(previous.state);
            var batch = new List<RideEventResult>(1 + (end - start)) { new(location, state.Apply(location)) };
            for (int i = start; i < end; i++)
            {
                token.ThrowIfCancellationRequested();
                var item = commands[i];
                batch.Add(new(item, state.Apply(item)));
            }
            Result = state.Finish(RideReplayStatus.Complete, batch);
        }
    }

    private sealed class ReplayState
    {
        private readonly RideRouteGraph graph;
        private readonly Dictionary<string, RideTrainLocation?> locations;
        private readonly Dictionary<string, RideTrackPose> poses;
        private readonly Dictionary<string, string> reservations = new(StringComparer.Ordinal);
        private readonly Dictionary<string, string> blockReservations = new(StringComparer.Ordinal);
        private readonly Dictionary<string, HashSet<string>> occupants = new(StringComparer.Ordinal);
        private readonly Dictionary<string, HashSet<string>> trainBlocks = new(StringComparer.Ordinal);
        private readonly Dictionary<(string Train, string Station), double> arrivalTimes = [];
        private readonly HashSet<(string Train, string Station)> departed = [];
        private readonly List<RideDispatch> dispatches = [];
        private string? fault;
        private int unknownTrains;

        internal ReplayState(RideRouteGraph graph)
        {
            this.graph = graph;
            locations = graph.Trains.ToDictionary(train => train.Id, _ => (RideTrainLocation?)null, StringComparer.Ordinal);
            poses = graph.MovingTracks.ToDictionary(track => track.EdgeId, track => track.InitialState, StringComparer.Ordinal);
            unknownTrains = graph.Trains.Count;
        }

        internal ReplayState(ReplayState source)
        {
            graph = source.graph;
            locations = new(source.locations, StringComparer.Ordinal);
            poses = new(source.poses, StringComparer.Ordinal);
            reservations = new(source.reservations, StringComparer.Ordinal);
            blockReservations = new(source.blockReservations, StringComparer.Ordinal);
            occupants = CopySets(source.occupants);
            trainBlocks = CopySets(source.trainBlocks);
            arrivalTimes = new(source.arrivalTimes);
            departed = new(source.departed);
            dispatches = new(source.dispatches);
            fault = source.fault;
            unknownTrains = source.unknownTrains;

            static Dictionary<string, HashSet<string>> CopySets(Dictionary<string, HashSet<string>> sets) =>
                sets.ToDictionary(pair => pair.Key, pair => new HashSet<string>(pair.Value, StringComparer.Ordinal), StringComparer.Ordinal);
        }

        internal RideEventStatus Apply(RideOperationalEvent item) => item switch
        {
            RideLocalizationEvent locate => Localize(locate),
            RideReservationEvent reserve when reserve.Release => Release(reserve.TrainId, reserve.RouteId),
            RideReservationEvent reserve => Reserve(reserve.TrainId, reserve.RouteId),
            RideBlockReservationEvent reserveBlock => ReserveBlock(reserveBlock),
            RideDispatchEvent dispatch => Dispatch(dispatch),
            RideTrackPoseEvent move => Move(move),
            RideFaultEvent faultEvent => SetFault(faultEvent.Reason),
            RideResetEvent reset => Reset(reset.TimeSeconds),
            _ => RideEventStatus.InvalidInput
        };

        internal RideReplayResult Finish(RideReplayStatus status, List<RideEventResult> events)
        {
            var blocks = new List<RideBlockState>(graph.BlocksById.Count);
            foreach (RideEdge edge in graph.Edges)
            {
                foreach (BlockSection block in edge.Occupancy.Blocks)
                {
                    occupants.TryGetValue(block.Id, out HashSet<string>? known);
                    string[] identified = known is null ? [] : graph.Trains.Select(train => train.Id).Where(known.Contains).ToArray();
                    BlockOccupancy occupancy = identified.Length > 0 ? BlockOccupancy.Occupied
                        : unknownTrains > 0 ? BlockOccupancy.Unknown : BlockOccupancy.Unoccupied;
                    string? owner = BlockOwner(block.Id);
                    blocks.Add(new(block.Id, occupancy, Array.AsReadOnly(identified), owner));
                }
            }
            return new(status, events.AsReadOnly(), blocks.AsReadOnly(), locations, reservations, poses, dispatches.AsReadOnly(), fault);
        }

        private RideEventStatus Localize(RideLocalizationEvent item)
        {
            RideEventStatus status = SetLocation(item);
            return status == RideEventStatus.Applied && item.Location is not null && ObservedConflict(item.TrainId, includeReservations: true)
                ? RideEventStatus.OccupancyConflict : status;
        }

        internal RideEventStatus SetLocation(RideLocalizationEvent item)
        {
            if (item.TrainId is null || !locations.ContainsKey(item.TrainId)) { return RideEventStatus.InvalidInput; }
            RideTrainLocation? location = item.Location;
            bool valid = location is null || ValidateLocation(location);
            if (!valid) { location = null; }

            if (locations[item.TrainId] is null) { unknownTrains--; }
            if (location is null) { unknownTrains++; }
            locations[item.TrainId] = location;
            if (trainBlocks.Remove(item.TrainId, out HashSet<string>? prior))
            { foreach (string block in prior) { occupants[block].Remove(item.TrainId); } }

            var occupied = new HashSet<string>(StringComparer.Ordinal);
            trainBlocks[item.TrainId] = occupied;
            if (location is not null)
            {
                foreach (RideEdgeSpan span in location.Spans)
                {
                    RideEdge edge = graph.EdgesById[span.Traversal.EdgeId];
                    var extent = new TrainRouteExtent(edge.Id, span.StartStationMetres, span.EndStationMetres, false);
                    foreach (BlockOccupancySample sample in edge.Occupancy.Evaluate(extent))
                    {
                        if (sample.Occupancy != BlockOccupancy.Occupied || !occupied.Add(sample.BlockId)) { continue; }
                        if (!occupants.TryGetValue(sample.BlockId, out HashSet<string>? trains))
                        { occupants[sample.BlockId] = trains = new(StringComparer.Ordinal); }
                        trains.Add(item.TrainId);
                    }
                }
            }

            foreach (RideStation station in graph.Stations)
            {
                var key = (item.TrainId, station.Id);
                if (location is not null && WithinStation(location, station)) { arrivalTimes.TryAdd(key, item.TimeSeconds); }
                else { arrivalTimes.Remove(key); departed.Remove(key); }
            }

            return valid ? RideEventStatus.Applied : RideEventStatus.InvalidLocalization;
        }

        internal bool ObservedConflict(string trainId, bool includeReservations)
        {
            RideTrainLocation? location = locations[trainId];
            var occupied = trainBlocks[trainId];
            bool overlapsReservation = includeReservations && (reservations.Any(pair => pair.Value != trainId
                && IntersectsRoute(location, graph.RoutesById[pair.Key]))
                || occupied.Any(block => blockReservations.TryGetValue(block, out string? owner) && owner != trainId));
            bool overlapsTrain = locations.Any(pair => pair.Key != trainId && IntersectsLocations(pair.Value, location));
            if (overlapsReservation || overlapsTrain || occupied.Any(block => occupants[block].Count > 1))
            {
                fault ??= $"Train '{trainId}' intersects occupied or reserved track.";
                return true;
            }
            return false;
        }

        internal RideEventStatus ApplyProtectedRelease(RideOperationalEvent item)
        {
            if (item is RideReservationEvent route && route.TrainId is not null && route.RouteId is not null
                && reservations.TryGetValue(route.RouteId, out string? routeOwner) && routeOwner == route.TrainId)
            {
                if (locations[routeOwner] is not RideTrainLocation location) { return RideEventStatus.UnknownOccupancy; }
                if (IntersectsRoute(location, graph.RoutesById[route.RouteId])) { return RideEventStatus.OccupancyConflict; }
            }
            if (item is RideBlockReservationEvent block && block.TrainId is not null && block.BlockId is not null
                && blockReservations.TryGetValue(block.BlockId, out string? blockOwner) && blockOwner == block.TrainId)
            {
                if (locations[blockOwner] is null) { return RideEventStatus.UnknownOccupancy; }
                if (trainBlocks[blockOwner].Contains(block.BlockId)) { return RideEventStatus.OccupancyConflict; }
            }
            return Apply(item);
        }

        internal RideEventStatus ApplyProtectedMove(RideTrackPoseEvent item, IReadOnlySet<string>? stoppedTrains)
        {
            if (item.MovingEdgeId is not null && poses.TryGetValue(item.MovingEdgeId, out var prior) && prior != item.Pose)
            {
                foreach (var (train, location) in locations)
                {
                    if (location is not null && location.Spans.Any(span => span.Traversal.EdgeId == item.MovingEdgeId)
                        && stoppedTrains?.Contains(train) != true)
                    { return RideEventStatus.OccupancyConflict; }
                }
            }
            return Apply(item);
        }

        private bool ValidateLocation(RideTrainLocation location)
        {
            var visited = new Dictionary<string, List<(double Low, double High)>>(StringComparer.Ordinal);
            for (int i = 0; i < location.Spans.Count; i++)
            {
                RideEdgeSpan span = location.Spans[i];
                RideTraversal traversal = span.Traversal;
                try { graph.ValidateTraversal(traversal); }
                catch (ArgumentException) { return false; }
                RideEdge edge = graph.EdgesById[traversal.EdgeId];
                double length = edge.Occupancy.LengthMetres;
                double low = System.Math.Min(span.StartStationMetres, span.EndStationMetres);
                double high = System.Math.Max(span.StartStationMetres, span.EndStationMetres);
                bool forward = traversal.Direction == TrackTravelDirection.Forward;
                if (!double.IsFinite(low) || !double.IsFinite(high) || low < 0 || low >= high || high > length
                    || (span.StartStationMetres < span.EndStationMetres) != forward)
                { return false; }

                if (!visited.TryGetValue(edge.Id, out List<(double Low, double High)>? intervals))
                { visited[edge.Id] = intervals = []; }
                if (intervals.Any(interval => System.Math.Max(interval.Low, low) < System.Math.Min(interval.High, high)))
                { return false; }
                intervals.Add((low, high));

                if (i == 0) { continue; }
                RideEdgeSpan previous = location.Spans[i - 1];
                bool previousForward = previous.Traversal.Direction == TrackTravelDirection.Forward;
                double previousExit = previousForward ? graph.EdgesById[previous.Traversal.EdgeId].Occupancy.LengthMetres : 0;
                double entry = forward ? 0 : length;
                if (previous.EndStationMetres != previousExit || span.StartStationMetres != entry
                    || !graph.CanConnect(previous.Traversal, traversal, poses))
                { return false; }
            }
            return true;
        }

        private RideEventStatus Reserve(string trainId, string routeId)
        {
            if (trainId is null || routeId is null || !locations.ContainsKey(trainId)
                || !graph.RoutesById.TryGetValue(routeId, out RideRoute? route))
            { return RideEventStatus.InvalidInput; }
            if (fault is not null) { return RideEventStatus.Faulted; }
            if (unknownTrains > 0) { return RideEventStatus.UnknownOccupancy; }
            if (reservations.TryGetValue(routeId, out string? owner))
            { return owner == trainId ? RideEventStatus.Applied : RideEventStatus.ReservationConflict; }
            for (int i = 1; i < route.Traversals.Count; i++)
            {
                if (!graph.CanConnect(route.Traversals[i - 1], route.Traversals[i], poses))
                { return RideEventStatus.ConnectionUnavailable; }
            }
            if (locations.Any(pair => pair.Key != trainId && IntersectsRoute(pair.Value, route)))
            { return RideEventStatus.OccupancyConflict; }
            if (reservations.Any(pair => pair.Value != trainId && IntersectsRoutes(graph.RoutesById[pair.Key], route)))
            { return RideEventStatus.ReservationConflict; }
            if (graph.BlocksByRoute[routeId].Any(block => blockReservations.TryGetValue(block, out string? holder) && holder != trainId))
            { return RideEventStatus.ReservationConflict; }

            reservations.Add(routeId, trainId);
            return RideEventStatus.Applied;
        }

        private RideEventStatus ReserveBlock(RideBlockReservationEvent item)
        {
            if (item.TrainId is null || item.BlockId is null || !locations.ContainsKey(item.TrainId)
                || !graph.BlocksById.ContainsKey(item.BlockId))
            { return RideEventStatus.InvalidInput; }
            if (item.Release)
            {
                if (!blockReservations.TryGetValue(item.BlockId, out string? owner) || owner != item.TrainId)
                { return RideEventStatus.NoOwnedReservation; }
                blockReservations.Remove(item.BlockId);
                return RideEventStatus.Applied;
            }
            if (fault is not null) { return RideEventStatus.Faulted; }
            if (unknownTrains > 0) { return RideEventStatus.UnknownOccupancy; }
            if (occupants.TryGetValue(item.BlockId, out HashSet<string>? trains) && trains.Any(train => train != item.TrainId))
            { return RideEventStatus.OccupancyConflict; }
            string? reservedBy = BlockOwner(item.BlockId);
            if (reservedBy is not null && reservedBy != item.TrainId) { return RideEventStatus.ReservationConflict; }
            blockReservations[item.BlockId] = item.TrainId;
            return RideEventStatus.Applied;
        }

        private string? BlockOwner(string blockId)
        {
            if (blockReservations.TryGetValue(blockId, out string? owner)) { return owner; }
            return reservations.FirstOrDefault(pair => graph.BlocksByRoute[pair.Key].Contains(blockId)).Value;
        }

        private RideEventStatus Release(string trainId, string routeId)
        {
            if (trainId is null || routeId is null || !locations.ContainsKey(trainId) || !graph.RoutesById.ContainsKey(routeId))
            { return RideEventStatus.InvalidInput; }
            if (!reservations.TryGetValue(routeId, out string? owner) || owner != trainId)
            { return RideEventStatus.NoOwnedReservation; }
            reservations.Remove(routeId);
            return RideEventStatus.Applied;
        }

        private RideEventStatus Dispatch(RideDispatchEvent item)
        {
            if (item.TrainId is null || item.StationId is null || item.RouteId is null
                || !graph.TrainsById.TryGetValue(item.TrainId, out RideTrain? train)
                || !graph.StationsById.TryGetValue(item.StationId, out RideStation? station)
                || !graph.RoutesById.TryGetValue(item.RouteId, out RideRoute? route)
                || route.Traversals[0].EdgeId != graph.BlocksById[station.BlockId].EdgeId)
            { return RideEventStatus.InvalidInput; }
            if (fault is not null) { return RideEventStatus.Faulted; }
            if (unknownTrains > 0) { return RideEventStatus.UnknownOccupancy; }
            var key = (item.TrainId, item.StationId);
            if (!arrivalTimes.TryGetValue(key, out double arrival) || item.TimeSeconds - arrival < station.MinimumDwellSeconds
                || departed.Contains(key) || route.Traversals[0] != locations[item.TrainId]!.Spans[0].Traversal)
            { return RideEventStatus.StationNotReady; }
            RideEventStatus reservation = Reserve(item.TrainId, item.RouteId);
            if (reservation != RideEventStatus.Applied) { return reservation; }

            departed.Add(key);
            dispatches.Add(new(item.TimeSeconds, item.StationId, item.TrainId, train.Seats));
            return RideEventStatus.Applied;
        }

        private RideEventStatus Move(RideTrackPoseEvent item)
        {
            if (item.MovingEdgeId is null || !graph.MovingTracksByEdge.TryGetValue(item.MovingEdgeId, out RideMovingTrack? moving))
            { return RideEventStatus.InvalidInput; }
            if (fault is not null) { return RideEventStatus.Faulted; }
            try { moving.Validate(item.Pose); }
            catch (ArgumentException) { return RideEventStatus.InvalidInput; }
            if (item.Pose.Locked && !moving.IsDocked(item.Pose, item.Pose.DockId!))
            { return RideEventStatus.ConnectionUnavailable; }
            if (poses[item.MovingEdgeId] == item.Pose) { return RideEventStatus.Applied; }
            if (unknownTrains > 0) { return RideEventStatus.UnknownOccupancy; }
            if (reservations.Keys.Any(route => UsesEdge(graph.RoutesById[route], item.MovingEdgeId)))
            { return RideEventStatus.ReservationConflict; }
            if (graph.EdgesById[item.MovingEdgeId].Occupancy.Blocks.Any(block => blockReservations.ContainsKey(block.Id)))
            { return RideEventStatus.ReservationConflict; }

            int trainsOnEdge = 0;
            foreach (RideTrainLocation? location in locations.Values)
            {
                if (location is null || !location.Spans.Any(span => span.Traversal.EdgeId == item.MovingEdgeId)) { continue; }
                if (++trainsOnEdge > 1 || location.Spans.Any(span => span.Traversal.EdgeId != item.MovingEdgeId))
                { return RideEventStatus.OccupancyConflict; }
            }
            poses[item.MovingEdgeId] = item.Pose;
            return RideEventStatus.Applied;
        }

        private RideEventStatus SetFault(string reason)
        {
            if (string.IsNullOrWhiteSpace(reason)) { return RideEventStatus.InvalidInput; }
            fault = reason;
            return RideEventStatus.Applied;
        }

        private RideEventStatus Reset(double time)
        {
            if (unknownTrains > 0) { return RideEventStatus.UnknownOccupancy; }
            if (occupants.Values.Any(trains => trains.Count > 1)) { return RideEventStatus.OccupancyConflict; }
            RideTrainLocation?[] localized = locations.Values.ToArray();
            for (int first = 0; first < localized.Length; first++)
            {
                for (int second = first + 1; second < localized.Length; second++)
                { if (IntersectsLocations(localized[first], localized[second])) { return RideEventStatus.OccupancyConflict; } }
            }
            fault = null;
            reservations.Clear();
            blockReservations.Clear();
            departed.Clear();
            foreach (var key in arrivalTimes.Keys.ToArray()) { arrivalTimes[key] = time; }
            return RideEventStatus.Applied;
        }

        private bool WithinStation(RideTrainLocation location, RideStation station)
        {
            (string edge, BlockSection block) = graph.BlocksById[station.BlockId];
            if (location.Spans.Count == 0) { return false; }
            return location.Spans.All(span => span.Traversal.EdgeId == edge
                && System.Math.Min(span.StartStationMetres, span.EndStationMetres) >= block.StartStationMetres
                && System.Math.Max(span.StartStationMetres, span.EndStationMetres) <= block.EndStationMetres);
        }

        private static bool UsesEdge(RideRoute route, string edgeId) => route.Traversals.Any(item => item.EdgeId == edgeId);

        private static bool IntersectsRoute(RideTrainLocation? location, RideRoute route) => location is not null
            && location.Spans.Any(span => UsesEdge(route, span.Traversal.EdgeId));

        private static bool IntersectsRoutes(RideRoute first, RideRoute second) =>
            first.Traversals.Any(traversal => UsesEdge(second, traversal.EdgeId));

        private static bool IntersectsLocations(RideTrainLocation? first, RideTrainLocation? second)
        {
            if (first is null || second is null) { return false; }
            foreach (RideEdgeSpan a in first.Spans)
            {
                foreach (RideEdgeSpan b in second.Spans)
                {
                    if (a.Traversal.EdgeId != b.Traversal.EdgeId) { continue; }
                    double lower = System.Math.Max(System.Math.Min(a.StartStationMetres, a.EndStationMetres),
                        System.Math.Min(b.StartStationMetres, b.EndStationMetres));
                    double upper = System.Math.Min(System.Math.Max(a.StartStationMetres, a.EndStationMetres),
                        System.Math.Max(b.StartStationMetres, b.EndStationMetres));
                    if (lower < upper) { return true; }
                }
            }
            return false;
        }
    }
}
