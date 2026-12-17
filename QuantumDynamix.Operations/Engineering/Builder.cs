using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Linq;
using System.Threading;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Mathematics;
using QuantumDynamix.Operations;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using QuantumDynamix.Vehicles;
using static QuantumDynamix.Engineering.Admission;

namespace QuantumDynamix.Engineering;


/// <summary>Accumulates operating commands and validates them together at Build.</summary>
public sealed class RideBuilder(RoutePlan route, Consist train, RunProfile profile)
{
    private readonly List<TrackDeviceDefinition> devices = [];
    private readonly List<RideStation> stations = [];
    private readonly List<RideOperationalEvent> events = [];
    /// <summary>Includes a track device in the next build.</summary>
    public RideBuilder AddDevice(TrackDeviceDefinition device) { devices.Add(device); return this; }
    /// <summary>Binds a station to an existing block.</summary>
    public RideBuilder AddStation(RideStation station) { stations.Add(station); return this; }
    /// <summary>Adds an event with a unique time and order.</summary>
    public RideBuilder Schedule(RideOperationalEvent item) { events.Add(item); return this; }
    /// <summary>Validates the supplied definitions and returns a frozen result or a refusal.</summary>
    public EngineeringResult<EngineeringModel> Build(Revisions revisions, PlacementPlan? placement = null,
        EntryRule entry = EntryRule.RequireKnownClear, ReverseRule reverse = ReverseRule.Forbid,
        TrackDeviceOverlap overlap = TrackDeviceOverlap.Exclusive, CancellationToken token = default)
        => EngineeringModel.Prepare(new(revisions, route, train, placement ?? PlacementPlan.Reference,
            new(stations, devices, overlap, entry, reverse, events), profile), token);
}
