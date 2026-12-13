using System;
using System.Collections.Generic;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Track;

namespace QuantumDynamix.Operations;

/// <summary>A visit on a directed route. Heartline and route station use different origins.</summary>
public readonly record struct GeometryRoutePosition(int VisitIndex, RideTraversal Traversal, long GeometryRevision,
    double DirectedStationMetres, double HeartlineStationMetres);

/// <summary>Station and footprint mapping over the declared visits of a route.</summary>
/// <remarks>This mapping supplies geometry and occupied intervals to the operational graph.
/// Junction admission, dock alignment, and reservations are checked by the caller at the accepted time.</remarks>
public sealed class GeometryBackedRoute
{
    private readonly DirectedTrackGeometry[] bindings;
    private readonly double[] starts;
    /// <summary>Ordered directed visits represented by the geometry bindings.</summary>
    public RideRoute Route { get; }
    /// <summary>Length in metres.</summary>
    public double LengthMetres => starts[^1];

    /// <summary>Resolves directed visits against the supplied geometry bindings.</summary>
    public GeometryBackedRoute(RideRoute route, IReadOnlyList<DirectedTrackGeometry> geometryByVisit)
    {
        ArgumentNullException.ThrowIfNull(route);
        ArgumentNullException.ThrowIfNull(geometryByVisit);
        if (geometryByVisit.Count != route.Traversals.Count)
        { throw new ArgumentException("Supply one binding per route visit.", nameof(geometryByVisit)); }
        Route = route;
        bindings = new DirectedTrackGeometry[route.Traversals.Count];
        starts = new double[bindings.Length + 1];
        var edges = new Dictionary<string, DirectedTrackGeometry>(StringComparer.Ordinal);
        for (int i = 0; i < bindings.Length; i++)
        {
            var binding = geometryByVisit[i] ?? throw new ArgumentException("A route visit has no geometry.", nameof(geometryByVisit));
            RideTraversal traversal = route.Traversals[i];
            if (traversal.EdgeId != binding.Edge.Id)
            { throw new ArgumentException("A binding references a different physical edge.", nameof(geometryByVisit)); }
            if (edges.TryGetValue(binding.Edge.Id, out var prior) && !ReferenceEquals(prior, binding))
            { throw new ArgumentException("Reuse the same physical binding on repeated visits within a route.", nameof(geometryByVisit)); }
            edges[binding.Edge.Id] = binding;
            binding.RequireDirection(traversal.Direction);
            bindings[i] = binding;
            starts[i + 1] = starts[i] + binding.Edge.Occupancy.LengthMetres;
            if (!double.IsFinite(starts[i + 1]) || !(starts[i + 1] > starts[i]))
            { throw new ArgumentException("An edge length is unrepresentable on the accumulated route axis.", nameof(geometryByVisit)); }
        }
    }

    /// <summary>Finds the visit at route station. Automatic selects the next visit at an interior junction.</summary>
    public GeometryRoutePosition Locate(double routeStationMetres, EvaluationSide side = EvaluationSide.Automatic)
    {
        Check.Argument(routeStationMetres, 0, LengthMetres, side);
        int index = IndexAt(routeStationMetres, side);
        var binding = bindings[index];
        RideTraversal traversal = Route.Traversals[index];
        double local = LocalStation(index, routeStationMetres);
        return new(index, traversal, binding.Revision, local, binding.HeartlineStation(local, traversal.Direction));
    }

    internal DirectedTrackGeometry BindingAt(int visitIndex) => bindings[visitIndex];

    internal double VisitStart(int visitIndex) => starts[visitIndex];

    /// <summary>Maps a train footprint to physical-edge stations and preserves its rear-to-front traversal order.</summary>
    /// <remarks>Wrap a periodic route into separately timed visits. Bounds here refer to the declared finite route.</remarks>
    public RideTrainLocation Footprint(double rearRouteMetres, double frontRouteMetres, int pass = 0)
    {
        Check.Argument(rearRouteMetres, 0, LengthMetres, EvaluationSide.Right);
        Check.Argument(frontRouteMetres, 0, LengthMetres, EvaluationSide.Left);
        if (!(frontRouteMetres > rearRouteMetres)) { throw new ArgumentException("The footprint must have positive length."); }
        int first = IndexAt(rearRouteMetres, EvaluationSide.Right);
        int last = IndexAt(frontRouteMetres, EvaluationSide.Left);
        var spans = new RideEdgeSpan[last - first + 1];
        for (int i = first; i <= last; i++)
        {
            double rear = LocalStation(i, System.Math.Max(starts[i], rearRouteMetres));
            double front = LocalStation(i, System.Math.Min(starts[i + 1], frontRouteMetres));
            RideTraversal traversal = Route.Traversals[i];
            if (traversal.Direction == TrackTravelDirection.Reverse)
            {
                double length = bindings[i].Edge.Occupancy.LengthMetres;
                (rear, front) = (length - rear, length - front);
            }
            if (rear == front) { throw new ArithmeticException("The physical edge footprint has collapsed at this resolution."); }
            spans[i - first] = new(traversal, rear, front);
        }
        return new(spans, pass);
    }

    private double LocalStation(int index, double station) => station == starts[index + 1]
        ? bindings[index].Edge.Occupancy.LengthMetres : station - starts[index];

    private int IndexAt(double station, EvaluationSide side)
    {
        int exact = Array.BinarySearch(starts, station);
        if (exact < 0) { return ~exact - 1; }
        if (exact == bindings.Length || exact > 0 && side == EvaluationSide.Left) { return exact - 1; }
        return exact;
    }
}
