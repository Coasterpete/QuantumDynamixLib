using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Operations;
using QuantumDynamix.Track;

namespace QuantumDynamix.Vehicles;

/// <summary>Geometric placement and unwrapped spin for one explicitly guided wheel.</summary>
/// <param name="Visit">Directed visit and heartline station used to sample the guide.</param>
/// <param name="WorldPose">World wheel centre in metres and orientation including spin about local +X.</param>
/// <param name="SignedGuideTravelMetres">Travel along the authored guide since the phase reference.</param>
/// <param name="PhaseRadians">Unwrapped phase about the mounted local +X axle.</param>
/// <param name="GuideResidualMetres">Distance from the assumed tread point to the authored guide point.</param>
public readonly record struct KinematicWheelSample(GeometryRoutePosition Visit, RigidPose3d WorldPose,
    double SignedGuideTravelMetres, double PhaseRadians, double GuideResidualMetres);

/// <summary>Prepared rail-centreline distance over the visits of a fixed route for one wheel's authored tread guide.</summary>
/// <remarks>The selected rail centrelines represent the owner's kinematic contact guides. Supply a continuous
/// engaged span, including consistent seam geometry and mounting orientation. Running, guide and upstop wheels can
/// each use a separate guide and radial direction. Engagement changes and wheel load or slip require their own model.
/// The underlying quadrature error estimates exclude frame and reference-station inversion errors.</remarks>
public sealed class KinematicWheelPath
{
    private readonly TrackDistanceMap[] maps;
    private readonly double[] entryDistances;
    private readonly double[] visitStarts;
    private readonly string[] railIds;
    private sealed record Anchor(long RouteBits, double Distance);
    private Anchor? anchor;

    /// <summary>Route whose visits and geometry revisions back this path.</summary>
    public GeometryBackedRoute Route { get; }

    /// <summary>Prepares the signed metric for one guide per visit, reusing maps on repeated bindings.</summary>
    /// <param name="route">The finite route with stationary world bindings.</param>
    /// <param name="railIdsByVisit">Rail centreline IDs representing the chosen tread guides.</param>
    /// <param name="seamPositionToleranceMetres">Maximum admitted guide-point separation at a seam.</param>
    /// <param name="quadrature">Limits and error settings for the existing rail distance map.</param>
    public KinematicWheelPath(GeometryBackedRoute route, IReadOnlyList<string> railIdsByVisit,
        double seamPositionToleranceMetres, QuadratureSettings? quadrature = null)
    {
        ArgumentNullException.ThrowIfNull(route);
        ArgumentNullException.ThrowIfNull(railIdsByVisit);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(seamPositionToleranceMetres);
        if (!double.IsFinite(seamPositionToleranceMetres)) { throw new ArgumentOutOfRangeException(nameof(seamPositionToleranceMetres)); }
        int count = route.Route.Traversals.Count;
        if (railIdsByVisit.Count != count) { throw new ArgumentException("Supply one guide rail for each visit.", nameof(railIdsByVisit)); }
        Route = route;
        maps = new TrackDistanceMap[count];
        entryDistances = new double[count];
        visitStarts = new double[count + 1];
        railIds = new string[count];
        var prepared = new Dictionary<(RailGeometry, string), TrackDistanceMap>(count);
        Vector3d previousExit = default;
        for (int i = 0; i < count; i++)
        {
            DirectedTrackGeometry binding = route.BindingAt(i);
            string railId = railIds[i] = railIdsByVisit[i];
            ArgumentException.ThrowIfNullOrWhiteSpace(railId);
            var key = (binding.Rails, railId);
            if (!prepared.TryGetValue(key, out var map))
            {
                map = binding.Rails.CreateRailDistanceMap(railId, quadrature);
                prepared.Add(key, map);
            }
            maps[i] = map;
            var direction = route.Route.Traversals[i].Direction;
            double length = binding.Edge.Occupancy.LengthMetres;
            Vector3d entrance = binding.SampleRail(railId, 0, direction).Position;
            if (i > 0 && (entrance - previousExit).Length > seamPositionToleranceMetres)
            { throw new ArgumentException($"Guide positions do not join at visit {i}.", nameof(railIdsByVisit)); }
            previousExit = binding.SampleRail(railId, length, direction).Position;
            entryDistances[i] = map.StationAtHeartlineStation(binding.HeartlineStation(0, direction));
            double exit = map.StationAtHeartlineStation(binding.HeartlineStation(length, direction));
            visitStarts[i + 1] = visitStarts[i] + (int)direction * (exit - entryDistances[i]);
            if (!double.IsFinite(visitStarts[i + 1]) || !(visitStarts[i + 1] > visitStarts[i]))
            { throw new ArithmeticException("A guide visit length cannot be represented on the cumulative guide axis."); }
        }
    }

    /// <summary>Samples wheel pose and phase on a caller-admitted, continuously engaged placement span.</summary>
    /// <param name="routeMetres">Current accepted wheel station in route metres.</param>
    /// <param name="referenceRouteMetres">Wheel station at which the caller last anchored phase.</param>
    /// <param name="referencePhaseRadians">Unwrapped angle about local +X at the reference station.</param>
    /// <param name="unspunWorldMount">World wheel frame before its independent spin, or null when placement is unavailable.</param>
    /// <param name="localTreadDirection">Radial direction from the centre to the engaged guide, in the unspun mount's YZ plane.</param>
    /// <param name="rollingRadiusMetres">Effective radius from the wheel centre to the guide contact in metres.</param>
    /// <param name="positionToleranceMetres">Maximum geometric tread-to-guide residual in metres.</param>
    /// <param name="rollingAlignmentToleranceRadians">Maximum angle between the guide and signed wheel rolling directions, below π/2.</param>
    /// <returns>The geometric sample, or null when the supplied wheel pose is missing or fails guide admission.</returns>
    public KinematicWheelSample? Sample(double routeMetres, double referenceRouteMetres, double referencePhaseRadians,
        RigidPose3d? unspunWorldMount, Vector3d localTreadDirection, double rollingRadiusMetres,
        double positionToleranceMetres, double rollingAlignmentToleranceRadians)
    {
        if (!double.IsFinite(referencePhaseRadians) || !double.IsFinite(rollingRadiusMetres) || !(rollingRadiusMetres > 0)
            || !double.IsFinite(positionToleranceMetres) || !(positionToleranceMetres > 0)
            || !(rollingAlignmentToleranceRadians > 0 && rollingAlignmentToleranceRadians < System.Math.PI / 2)
            || localTreadDirection.X != 0 || localTreadDirection == Vector3d.Zero)
        { throw new ArgumentException("Supply a finite phase, radial direction perpendicular to +X, positive radius and valid guide tolerances."); }
        GeometryRoutePosition current = Route.Locate(routeMetres);
        GeometryRoutePosition reference = routeMetres == referenceRouteMetres ? current : Route.Locate(referenceRouteMetres);
        if (unspunWorldMount is not { } mount) { return null; }
        mount.Validate(nameof(unspunWorldMount));
        var guide = Route.BindingAt(current.VisitIndex).SampleRail(railIds[current.VisitIndex],
            current.DirectedStationMetres, current.Traversal.Direction);
        Vector3d radial = mount.TransformDirection(localTreadDirection.Normalized());
        double residual = (mount.Position - guide.Position + radial * rollingRadiusMetres).Length;
        Vector3d rolling = Vector3d.Cross(radial, mount.TransformDirection(Vector3d.UnitX));
        Vector3d tangent = (int)current.Traversal.Direction * guide.Tangent;
        double dot = Vector3d.Dot(rolling, tangent);
        // Use atan2 to retain resolution for near-parallel directions.
        double alignment = System.Math.Atan2(Vector3d.Cross(rolling, tangent).Length, System.Math.Abs(dot));
        if (residual > positionToleranceMetres || alignment > rollingAlignmentToleranceRadians) { return null; }
        double travel = routeMetres == referenceRouteMetres ? 0 : Distance(current) - ReferenceDistance(referenceRouteMetres, reference);
        if (routeMetres != referenceRouteMetres && (travel == 0 || System.Math.Sign(travel) != System.Math.Sign(routeMetres - referenceRouteMetres)))
        { return null; }
        double phase = referencePhaseRadians + System.Math.Sign(dot) * travel / rollingRadiusMetres;
        if (!double.IsFinite(phase) || travel != 0 && phase == referencePhaseRadians) { return null; }
        var orientation = (mount.Orientation * Quaterniond.FromAxisAngle(Vector3d.UnitX, phase)).Normalized();
        return new(current, new(mount.Position, orientation), travel, phase, residual);
    }

    // One immutable phase anchor per prepared path. The visit and geometry
    // revision are fixed by the path and the exact route coordinate.
    private double ReferenceDistance(double routeMetres, GeometryRoutePosition position)
    {
        long bits = BitConverter.DoubleToInt64Bits(routeMetres);
        var saved = Volatile.Read(ref anchor);
        if (saved?.RouteBits == bits) return saved.Distance;

        double distance = Distance(position);
        if (saved == null)
        {
            int i = position.VisitIndex;
            var rails = Route.BindingAt(i).Rails;
            // Only memoize a callback-free centreline. Section roll is not
            // used by the distance map. Current tread admission still runs.
            if (rails.Track.UsesDefaultBank && rails.Track.Offsets.IsBuiltInConstant
                && rails.Arrangement.GetRail(railIds[i]).Offsets.IsBuiltInConstant)
                Interlocked.CompareExchange(ref anchor, new Anchor(bits, distance), null);
        }
        return distance;
    }

    private double Distance(GeometryRoutePosition position)
    {
        int i = position.VisitIndex;
        if (position.DirectedStationMetres == 0) { return visitStarts[i]; }
        if (position.DirectedStationMetres == Route.BindingAt(i).Edge.Occupancy.LengthMetres) { return visitStarts[i + 1]; }
        double station = maps[i].StationAtHeartlineStation(position.HeartlineStationMetres);
        return visitStarts[i] + (int)position.Traversal.Direction * (station - entryDistances[i]);
    }
}
