using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Track;

namespace QuantumDynamix.Operations;

/// <summary>A physical edge traversed in one direction.</summary>
/// <param name="EdgeId">The physical edge ID shared by both directions.</param>
/// <param name="Direction">Direction relative to increasing local station.</param>
public readonly record struct RideTraversal(string EdgeId, TrackTravelDirection Direction = TrackTravelDirection.Forward);

/// <summary>A physical track edge and its disjoint station-based blocks.</summary>
public sealed class RideEdge
{
    /// <summary>Physical edge ID.</summary>
    public string Id => Occupancy.RouteId;
    /// <summary>Node at station zero.</summary>
    public string StartNodeId { get; }
    /// <summary>Node at the upper station.</summary>
    public string EndNodeId { get; }
    /// <summary>Whether a traversal may decrease station.</summary>
    public bool AllowsReverse { get; }
    /// <summary>Block layout and physical edge length in metres.</summary>
    public BlockOccupancyMap Occupancy { get; }

    /// <summary>Defines a physical edge with an open local station coordinate.</summary>
    /// <param name="id">Ordinal edge identifier.</param>
    /// <param name="startNodeId">Junction ID at station zero.</param>
    /// <param name="endNodeId">Junction ID at the upper station.</param>
    /// <param name="lengthMetres">Length in metres.</param>
    /// <param name="blocks">Block extents on this edge.</param>
    /// <param name="allowsReverse">Allows decreasing station on this edge.</param>
    public RideEdge(string id, string startNodeId, string endNodeId, double lengthMetres,
        IEnumerable<BlockSection> blocks, bool allowsReverse = false)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(startNodeId);
        ArgumentException.ThrowIfNullOrWhiteSpace(endNodeId);
        StartNodeId = startNodeId;
        EndNodeId = endNodeId;
        AllowsReverse = allowsReverse;
        Occupancy = new(id, lengthMetres, RouteTopology.Open, blocks);
    }

    internal string EntryNode(TrackTravelDirection direction) => direction == TrackTravelDirection.Forward ? StartNodeId : EndNodeId;
    internal string ExitNode(TrackTravelDirection direction) => direction == TrackTravelDirection.Forward ? EndNodeId : StartNodeId;
}

/// <summary>A fully specified directed path for a route reservation.</summary>
public sealed class RideRoute
{
    /// <summary>Route ID.</summary>
    public string Id { get; }
    /// <summary>Traversals in movement order.</summary>
    public IReadOnlyList<RideTraversal> Traversals { get; }

    /// <summary>Copies an ordered sequence of directed edge traversals.</summary>
    /// <param name="id">Ordinal route identifier.</param>
    /// <param name="traversals">At least one directed physical edge.</param>
    public RideRoute(string id, IEnumerable<RideTraversal> traversals)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        ArgumentNullException.ThrowIfNull(traversals);
        RideTraversal[] copy = traversals.ToArray();
        if (copy.Length == 0) { throw new ArgumentException("A route needs at least one edge.", nameof(traversals)); }
        Id = id;
        Traversals = Array.AsReadOnly(copy);
    }
}

/// <summary>Docking target measuring assembly pose in world metres and orientation radians.</summary>
/// <param name="Id">Dock ID unique within the assembly.</param>
/// <param name="TargetPose">Expected world pose of the whole moving assembly.</param>
/// <param name="PositionToleranceMetres">Maximum translation error.</param>
/// <param name="OrientationToleranceRadians">Maximum principal orientation error less than pi.</param>
public sealed record RideTrackDock(string Id, RigidPose3d TargetPose, double PositionToleranceMetres,
    double OrientationToleranceRadians);

/// <summary>Caller-supplied world pose and operational connection state of a moving assembly.</summary>
/// <param name="Pose">Current assembly world pose.</param>
/// <param name="DockId">Selected dock, or null while undocked.</param>
/// <param name="Locked">Whether operational simulation reports the assembly locked in docking position.</param>
public readonly record struct RideTrackPose(RigidPose3d Pose, string? DockId = null, bool Locked = false)
{
    /// <summary>Transforms a pose prescribed relative to the assembly into the world.</summary>
    /// <param name="carriedLocalPose">Vehicle pose in assembly axes and metres.</param>
    public RigidPose3d Carry(RigidPose3d carriedLocalPose)
    {
        carriedLocalPose.Validate(nameof(carriedLocalPose));
        return new(Pose.TransformPoint(carriedLocalPose.Position), Pose.Orientation * carriedLocalPose.Orientation);
    }
}

/// <summary>A physical edge carried by a moving track assembly.</summary>
public sealed class RideMovingTrack
{
    private readonly Dictionary<string, RideTrackDock> docks;

    /// <summary>The physical edge carried by this assembly.</summary>
    public string EdgeId { get; }
    /// <summary>Docking targets in caller order.</summary>
    public IReadOnlyList<RideTrackDock> Docks { get; }
    /// <summary>State at the beginning of a replay.</summary>
    public RideTrackPose InitialState { get; }

    /// <summary>Defines a moving physical edge and its allowed docking targets.</summary>
    /// <param name="edgeId">Physical edge ID.</param>
    /// <param name="docks">Unique docking targets.</param>
    /// <param name="initialState">Initial pose and interlock state.</param>
    public RideMovingTrack(string edgeId, IEnumerable<RideTrackDock> docks, RideTrackPose initialState)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(edgeId);
        ArgumentNullException.ThrowIfNull(docks);
        EdgeId = edgeId;
        this.docks = new(StringComparer.Ordinal);
        RideTrackDock[] targets = docks.ToArray();
        foreach (RideTrackDock dock in targets)
        {
            if (dock is null || string.IsNullOrWhiteSpace(dock.Id) || !this.docks.TryAdd(dock.Id, dock)
                || !double.IsFinite(dock.PositionToleranceMetres) || dock.PositionToleranceMetres < 0
                || !double.IsFinite(dock.OrientationToleranceRadians) || dock.OrientationToleranceRadians < 0
                || dock.OrientationToleranceRadians >= System.Math.PI)
            { throw new ArgumentException("Supply unique docking IDs and finite geometric tolerances.", nameof(docks)); }
            dock.TargetPose.Validate(nameof(docks));
        }
        Docks = Array.AsReadOnly(targets);
        Validate(initialState);
        if (initialState.Locked && !IsDocked(initialState, initialState.DockId!))
        { throw new ArgumentException("A locked initial pose must satisfy its docking tolerances.", nameof(initialState)); }
        InitialState = initialState;
    }

    internal bool HasDock(string id) => docks.ContainsKey(id);

    internal void Validate(RideTrackPose state)
    {
        state.Pose.Validate(nameof(state));
        if (state.DockId is null ? state.Locked : !docks.ContainsKey(state.DockId))
        { throw new ArgumentException("The selected dock is undefined or an undocked pose is locked.", nameof(state)); }
    }

    internal bool IsDocked(RideTrackPose state, string dockId)
    {
        if (!state.Locked || state.DockId != dockId) { return false; }
        RideTrackDock dock = docks[dockId];
        Vector3d position = state.Pose.Position;
        Vector3d target = dock.TargetPose.Position;
        double distance = double.Hypot(double.Hypot(position.X - target.X, position.Y - target.Y), position.Z - target.Z);
        Quaterniond relative = dock.TargetPose.Orientation.Conjugated() * state.Pose.Orientation;
        double angle = 2 * System.Math.Atan2(new Vector3d(relative.X, relative.Y, relative.Z).Length, System.Math.Abs(relative.W));
        return distance <= dock.PositionToleranceMetres && angle <= dock.OrientationToleranceRadians;
    }
}

/// <summary>Directed connection through a dock on exactly one moving edge.</summary>
/// <param name="From">Traversal exiting into the connection.</param>
/// <param name="To">Traversal entering from the connection.</param>
/// <param name="MovingEdgeId">Moving physical edge incident to this connection.</param>
/// <param name="DockId">Required geometrically aligned and locked dock.</param>
public sealed record RideDockConnection(RideTraversal From, RideTraversal To, string MovingEdgeId, string DockId);

/// <summary>Station with a minimum dwell measured while a train is wholly inside the block.</summary>
/// <param name="Id">Station ID.</param>
/// <param name="BlockId">Physical block containing the station.</param>
/// <param name="MinimumDwellSeconds">Minimum nonnegative dwell before a valid dispatch.</param>
public sealed record RideStation(string Id, string BlockId, double MinimumDwellSeconds);

/// <summary>Train participating in an operational replay.</summary>
/// <param name="Id">Train ID.</param>
/// <param name="Seats">Positive theoretical capacity per dispatch.</param>
public sealed record RideTrain(string Id, int Seats);

/// <summary>Immutable directed topology, derived route block sets, and moving-edge docking rules.</summary>
public sealed class RideRouteGraph
{
    private readonly Dictionary<(RideTraversal, RideTraversal), RideDockConnection> connections = [];
    internal IReadOnlyDictionary<string, RideEdge> EdgesById { get; }
    internal IReadOnlyDictionary<string, RideRoute> RoutesById { get; }
    internal IReadOnlyDictionary<string, RideMovingTrack> MovingTracksByEdge { get; }
    internal IReadOnlyDictionary<string, RideStation> StationsById { get; }
    internal IReadOnlyDictionary<string, RideTrain> TrainsById { get; }
    internal IReadOnlyDictionary<string, (string EdgeId, BlockSection Block)> BlocksById { get; }
    internal IReadOnlyDictionary<string, IReadOnlyList<string>> BlocksByRoute { get; }

    /// <summary>Physical track edges in definition order.</summary>
    public IReadOnlyList<RideEdge> Edges { get; }
    /// <summary>Directed reservation paths in definition order.</summary>
    public IReadOnlyList<RideRoute> Routes { get; }
    /// <summary>Stations in definition order.</summary>
    public IReadOnlyList<RideStation> Stations { get; }
    /// <summary>Trains in definition order.</summary>
    public IReadOnlyList<RideTrain> Trains { get; }
    /// <summary>Moving assemblies in definition order.</summary>
    public IReadOnlyList<RideMovingTrack> MovingTracks { get; }
    /// <summary>Directed dock links in definition order.</summary>
    public IReadOnlyList<RideDockConnection> DockConnections { get; }

    /// <summary>Defines a route graph and validates its static and docked links.</summary>
    /// <param name="edges">Physical edges with globally unique block IDs.</param>
    /// <param name="routes">Predefined atomic reservation paths.</param>
    /// <param name="stations">Optional stations for dispatch simulation.</param>
    /// <param name="trains">Optional train roster. Replay starts with unknown train locations.</param>
    /// <param name="movingTracks">Optional moving physical edges and their dock targets.</param>
    /// <param name="dockConnections">Explicit directed connections for moving edges.</param>
    public RideRouteGraph(IEnumerable<RideEdge> edges, IEnumerable<RideRoute> routes,
        IEnumerable<RideStation>? stations = null, IEnumerable<RideTrain>? trains = null,
        IEnumerable<RideMovingTrack>? movingTracks = null, IEnumerable<RideDockConnection>? dockConnections = null)
    {
        ArgumentNullException.ThrowIfNull(edges);
        ArgumentNullException.ThrowIfNull(routes);
        Edges = Copy(edges, nameof(edges));
        Routes = Copy(routes, nameof(routes));
        Stations = Copy(stations ?? [], nameof(stations));
        Trains = Copy(trains ?? [], nameof(trains));
        MovingTracks = Copy(movingTracks ?? [], nameof(movingTracks));
        DockConnections = Copy(dockConnections ?? [], nameof(dockConnections));
        EdgesById = Index(Edges, edge => edge.Id, nameof(edges));
        RoutesById = Index(Routes, route => route.Id, nameof(routes));
        StationsById = Index(Stations, station => station.Id, nameof(stations));
        TrainsById = Index(Trains, train => train.Id, nameof(trains));
        MovingTracksByEdge = Index(MovingTracks, track => track.EdgeId, nameof(movingTracks));
        if (Edges.Count == 0) { throw new ArgumentException("Supply at least one physical edge.", nameof(edges)); }

        var blocks = new Dictionary<string, (string EdgeId, BlockSection Block)>(StringComparer.Ordinal);
        foreach (RideEdge edge in Edges)
        {
            foreach (BlockSection block in edge.Occupancy.Blocks)
            {
                if (!blocks.TryAdd(block.Id, (edge.Id, block)))
                { throw new ArgumentException("Block IDs must be globally unique.", nameof(edges)); }
            }
        }
        BlocksById = blocks;
        foreach (RideStation station in Stations)
        {
            if (station.BlockId is null || !blocks.ContainsKey(station.BlockId)
                || !double.IsFinite(station.MinimumDwellSeconds) || station.MinimumDwellSeconds < 0)
            { throw new ArgumentException("Stations require an existing block and finite dwell.", nameof(stations)); }
        }
        foreach (RideTrain train in Trains)
        { if (train.Seats <= 0) { throw new ArgumentException("Train seating count must be positive.", nameof(trains)); } }
        foreach (RideMovingTrack track in MovingTracks)
        {
            if (!EdgesById.ContainsKey(track.EdgeId))
            { throw new ArgumentException("Each moving assembly must specify an existing edge.", nameof(movingTracks)); }
        }
        foreach (RideDockConnection link in DockConnections)
        {
            ValidateTraversal(link.From);
            ValidateTraversal(link.To);
            bool movingFrom = MovingTracksByEdge.ContainsKey(link.From.EdgeId);
            bool movingTo = MovingTracksByEdge.ContainsKey(link.To.EdgeId);
            if (movingFrom == movingTo || link.MovingEdgeId != (movingFrom ? link.From.EdgeId : link.To.EdgeId)
                || link.DockId is null || !MovingTracksByEdge[link.MovingEdgeId].HasDock(link.DockId)
                || !connections.TryAdd((link.From, link.To), link))
            { throw new ArgumentException("A dock link needs one incident moving edge and one matching dock.", nameof(dockConnections)); }
        }

        var routeBlocks = new Dictionary<string, IReadOnlyList<string>>(StringComparer.Ordinal);
        foreach (RideRoute route in Routes)
        {
            for (int i = 0; i < route.Traversals.Count; i++)
            {
                ValidateTraversal(route.Traversals[i]);
                if (i > 0 && !CanConnect(route.Traversals[i - 1], route.Traversals[i], null))
                { throw new ArgumentException($"Route '{route.Id}' contains a disconnected traversal.", nameof(routes)); }
            }
            routeBlocks.Add(route.Id, Array.AsReadOnly(route.Traversals
                .SelectMany(traversal => EdgesById[traversal.EdgeId].Occupancy.Blocks)
                .Select(block => block.Id).Distinct(StringComparer.Ordinal).ToArray()));
        }
        BlocksByRoute = routeBlocks;
    }

    internal void ValidateTraversal(RideTraversal traversal)
    {
        if (traversal.EdgeId is null || !EdgesById.TryGetValue(traversal.EdgeId, out RideEdge? edge)
            || !Enum.IsDefined(traversal.Direction) || traversal.Direction == TrackTravelDirection.Reverse && !edge.AllowsReverse)
        { throw new ArgumentException("The traversal specifies an unavailable edge direction.", nameof(traversal)); }
    }

    internal bool CanConnect(RideTraversal from, RideTraversal to, IReadOnlyDictionary<string, RideTrackPose>? poses)
    {
        if (connections.TryGetValue((from, to), out RideDockConnection? link))
        { return poses is null || MovingTracksByEdge[link.MovingEdgeId].IsDocked(poses[link.MovingEdgeId], link.DockId); }

        // A direction reversal is an explicit localization event, never a hidden route transition.
        return !MovingTracksByEdge.ContainsKey(from.EdgeId) && !MovingTracksByEdge.ContainsKey(to.EdgeId)
            && (from.EdgeId != to.EdgeId || from.Direction == to.Direction)
            && EdgesById[from.EdgeId].ExitNode(from.Direction) == EdgesById[to.EdgeId].EntryNode(to.Direction);
    }

    private static IReadOnlyList<T> Copy<T>(IEnumerable<T> items, string parameter) where T : class
    {
        T[] copy = items.ToArray();
        if (Array.Exists(copy, item => item is null)) { throw new ArgumentException("Null definitions are invalid.", parameter); }
        return Array.AsReadOnly(copy);
    }

    private static Dictionary<string, T> Index<T>(IEnumerable<T> items, Func<T, string> id, string parameter)
    {
        var index = new Dictionary<string, T>(StringComparer.Ordinal);
        foreach (T item in items)
        {
            string key = id(item);
            if (string.IsNullOrWhiteSpace(key) || !index.TryAdd(key, item))
            { throw new ArgumentException("Definitions require unique, nonblank IDs.", parameter); }
        }
        return index;
    }
}
