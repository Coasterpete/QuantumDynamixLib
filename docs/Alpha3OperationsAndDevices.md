# Ride operations and track devices

## Directed routes and deterministic replay

`RideRouteGraph` separates a physical edge from a traversal direction. Each edge has its own station frame in metres, a start and end junction, and disjoint half-open blocks. A `RideRoute` is an ordered sequence of traversals. Whole-route reservations protect the physical edges in the path, including unblocked portions. Individual block reservations protect the corresponding block. Both forms compete for the same physical occupancy, even when paths travel in opposite directions.

A `RideTrainLocation` contains positive-length occupied spans in rear-to-front traversal order. Consecutive spans meet through active graph links at edge endpoints. A reverse traversal uses decreasing station bounds and requires an edge that permits it. The pass number identifies repeated visits. An empty span list means that a known train is off the modeled graph. A null location means unknown occupancy and prevents new reservations or dispatch. A conflicting location observation is retained and faults the simulation.

`RideOperations.Replay` sorts events by simulation time and then by the caller's same-time order. Supply accepted locations, requests, and interlock updates at the appropriate times. The replay starts from the graph's defined initial state on every call and returns an immutable result. Failed reservations leave the reservation map unchanged. Reset requires known nonconflicting physical occupancy, clears claims, and restarts dwell measurement. A successful dispatch requires the train to be contained in its station, minimum dwell time, and an outbound reservation. Capacity counts successful dispatches in a caller-selected half-open time window. These are simulated operations and theoretical capacity.

```csharp
using System;
using QuantumDynamix.Operations;

var station = new RideEdge("station", "in", "out", 20,
    [new("station-block", 0, 20)]);
var launch = new RideEdge("launch", "out", "course", 40,
    [new("launch-block", 0, 40)]);
var outbound = new RideRoute("outbound", [new("station"), new("launch")]);
var graph = new RideRouteGraph([station, launch], [outbound],
    [new("platform", "station-block", 15)], [new("train", 20)]);
var location = new RideTrainLocation([new(new("station"), 4, 12)]);
var run = RideOperations.Replay(graph,
[
    new RideLocalizationEvent(0, 0, "train", location),
    new RideDispatchEvent(15, 0, "train", "platform", "outbound")
]);
Console.WriteLine(run.Events[^1].Status);
Console.WriteLine(run.MeasureCapacity(0, 60).SeatsPerHour);
```

The dispatch at 15 s is eligible. The observed 60 s window includes 20 seats, corresponding to 1,200 seats per modeled hour for that window. Projecting sustained capacity calls for enough replayed ride cycles to cover dispatch and block interactions.

## Moving track

A `RideMovingTrack` associates a physical edge with docking poses. A `RideDockConnection` is available only with the named dock selected, the assembly locked, and its world displacement and principal orientation difference inside the caller's tolerances. A movement command is rejected while a reservation protects the assembly or a train spans an edge boundary. One wholly contained train can stay localized to its assembly edge while the assembly moves.

`RideTrackMotion.Carry` composes accepted prescribed assembly motion with a Level A or B vehicle pose and derivatives in assembly axes. It rotates the offset and relative derivatives into world axes. Linear acceleration includes the assembly's translational, angular, centripetal, and Coriolis terms. Angular acceleration includes the transport derivative of the relative angular velocity. Use derivatives from the same prescribed time as the assembly pose. At a settled dock these assembly derivatives are zero. Supply the resulting world poses or kinematics to the downstream geometry or telemetry calculation on its own accepted time grid.

## Profile requests and achieved acceleration

`TrackDeviceDefinition` combines a track-station interval, traversal eligibility, an editable `ScalarTimeline`, and a finite force limit. Values use the increasing-station sign convention. At the engagement boundaries, a left or right sample selects the corresponding interval. For a spatial profile `q(s)`, onset is `q'(s)` times the signed station rate. A time profile uses relative simulation seconds. At an endpoint of a rejecting time profile, an outward time limit is inactive and an inward sample uses the authored value. Device samples expose authored onset where defined. Achieved jerk also depends on the time variation of gravity, resistance, and limiting, so it belongs to the accepted motion or telemetry calculation.

The modeled device force for a coordinate acceleration request is `mass * request - gravityForce - otherForce`. A specific-force request subtracts only the other non-gravitational force. A direct device contribution uses `mass * request`. The model applies the force limit and the eligible force direction, then calculates achieved acceleration from the sum of the forces. For combined independent direct contributions use `SumContributions`. Use `Exclusive` when a device regulates the net force or holds at rest. A magnetic or friction brake in this simplified model opposes moving travel. A `HoldingBrake` can balance finite external force at rest up to its commanded magnitude and force limit. Specific mechanism gains, speed dependence, available force, and activation are caller inputs.

```csharp
using System;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Track;

var profile = new ScalarTimeline(ProfileDomain.Distance,
    [new CustomFunction(10, 30, (s, _) =>
    {
        double offset = s - 10;
        return new(0.02 * offset * offset, 0.04 * offset, 0.04);
    })]);
var launch = new TrackDeviceDefinition("launch", TrackDeviceKind.Launch, 10, 30,
    TrackDeviceDirections.Forward, profile, TrackDeviceRequest.CoordinateAcceleration,
    maximumForceNewtons: 1500);
var state = new TrackDeviceInput(3, 20, 8, TrackTravelDirection.Forward,
    700, GravityForceNewtons: -500, OtherForceNewtons: -100);
TrackDeviceResult result = new TrackDeviceSet([launch]).Evaluate(state);
Console.WriteLine(result.Devices[0].Status);
Console.WriteLine(result.AchievedAccelerationMetresPerSecondSquared);
```

At 20 m the request is 2 m/s². The force needed is 2,000 N. With 1,500 N delivered, the achieved acceleration is about 1.286 m/s². To supply the authored coordinate acceleration directly to a prescribed trajectory or FVD calculation, use `launch.BindPrescribedCoordinateAcceleration("longitudinal")`. That binding represents the authored motion request. The force-limited evaluation uses the simulated force balance.
