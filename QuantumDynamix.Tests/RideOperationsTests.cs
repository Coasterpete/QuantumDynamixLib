using System;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Operations;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class RideOperationsTests
{
    [TestMethod]
    public void AtomicReservationsFollowCallerOrderAndKeepThePhysicalExtentAcrossEdges()
    {
        RideRouteGraph graph = StaticGraph();
        RideOperationalEvent[] events =
        [
            new RideReservationEvent(1, 4, "b", "main"),
            new RideLocalizationEvent(1, 3, "a", Location(new(new("station"), 8, 10), new(new("run"), 0, 3))),
            new RideReservationEvent(1, 2, "a", "main"),
            new RideLocalizationEvent(1, 1, "b", Location()),
            new RideReservationEvent(1, 0, "a", "main"),
            new RideLocalizationEvent(0, 0, "a", Location(new RideEdgeSpan(new("station"), 3, 8)))
        ];
        RideReplayResult result = RideOperations.Replay(graph, events);
        RideReplayResult permuted = RideOperations.Replay(graph, events.Reverse().ToArray());
        CollectionAssert.AreEqual(result.Events.ToArray(), permuted.Events.ToArray());
        Assert.AreEqual(RideEventStatus.UnknownOccupancy, result.Events[1].Status);
        Assert.AreEqual(RideEventStatus.Applied, result.Events[3].Status);
        Assert.AreEqual(RideEventStatus.ReservationConflict, result.Events[5].Status);
        Assert.AreEqual("a", result.Reservations["main"]);
        Assert.IsTrue(result.Blocks.All(block => block.Occupancy == BlockOccupancy.Occupied && block.ReservedTrainId == "a"));
    }

    [TestMethod]
    public void SingleBlockAndMultiBlockReservationsAreMutuallyExclusiveAndReleaseIsOwned()
    {
        RideReplayResult result = RideOperations.Replay(StaticGraph(),
        [
            new RideLocalizationEvent(0, 0, "a", Location()),
            new RideLocalizationEvent(0, 1, "b", Location()),
            new RideBlockReservationEvent(0, 2, "a", "run-block"),
            new RideReservationEvent(0, 3, "b", "main"),
            new RideBlockReservationEvent(1, 0, "b", "run-block", Release: true),
            new RideBlockReservationEvent(1, 1, "a", "run-block", Release: true),
            new RideReservationEvent(1, 2, "b", "main"),
            new RideBlockReservationEvent(1, 3, "a", "station-block")
        ]);
        Assert.AreEqual(RideEventStatus.ReservationConflict, result.Events[3].Status);
        Assert.AreEqual(RideEventStatus.NoOwnedReservation, result.Events[4].Status);
        Assert.AreEqual(RideEventStatus.Applied, result.Events[6].Status);
        Assert.AreEqual(RideEventStatus.ReservationConflict, result.Events[7].Status);
        Assert.IsTrue(result.Blocks.All(block => block.ReservedTrainId == "b"));
    }

    [TestMethod]
    public void DispatchUsesDwellAndHalfOpenCapacityAndAllowsAReversePassAfterLeaving()
    {
        RideReplayResult result = RideOperations.Replay(StaticGraph(),
        [
            new RideLocalizationEvent(0, 0, "a", Location(new RideEdgeSpan(new("station"), 1, 5))),
            new RideLocalizationEvent(0, 1, "b", Location()),
            new RideDispatchEvent(9, 0, "a", "st", "main"),
            new RideDispatchEvent(10, 0, "a", "st", "main"),
            new RideDispatchEvent(10, 1, "a", "st", "main"),
            new RideLocalizationEvent(20, 0, "a", Location(new RideEdgeSpan(new("run"), 1, 5))),
            new RideReservationEvent(20, 1, "a", "main", Release: true),
            new RideLocalizationEvent(30, 0, "a", new([new(new("station", TrackTravelDirection.Reverse), 5, 1)], 1)),
            new RideDispatchEvent(40, 0, "a", "st", "shuttle")
        ]);
        Assert.AreEqual(RideEventStatus.StationNotReady, result.Events[2].Status);
        Assert.AreEqual(RideEventStatus.StationNotReady, result.Events[4].Status);
        Assert.AreEqual(1, result.Locations["a"]?.Pass);
        Assert.AreEqual(new RideCapacity(2, 40, 2400), result.MeasureCapacity(0, 60));
        Assert.AreEqual(1, result.MeasureCapacity(0, 40).Dispatches);
    }

    [TestMethod]
    public void ConflictingObservationFaultsTheReplayAndResetRequiresSafeKnownOccupancy()
    {
        RideTrainLocation overlap = Location(new RideEdgeSpan(new("station"), 1, 6));
        RideReplayResult result = RideOperations.Replay(StaticGraph(),
        [
            new RideLocalizationEvent(0, 0, "a", overlap),
            new RideLocalizationEvent(0, 1, "b", overlap),
            new RideResetEvent(1, 0),
            new RideReservationEvent(1, 1, "a", "main"),
            new RideLocalizationEvent(2, 0, "b", Location()),
            new RideResetEvent(2, 1),
            new RideReservationEvent(2, 2, "a", "main")
        ]);
        Assert.AreEqual(RideEventStatus.OccupancyConflict, result.Events[1].Status);
        Assert.AreEqual(RideEventStatus.OccupancyConflict, result.Events[2].Status);
        Assert.AreEqual(RideEventStatus.Faulted, result.Events[3].Status);
        Assert.AreEqual(RideEventStatus.Applied, result.Events[5].Status);
        Assert.AreEqual("a", result.Reservations["main"]);
        Assert.IsNull(result.FaultReason);
    }

    [TestMethod]
    public void MovingTrackRequiresAlignedLockedDockAndCarriesOneWhollyContainedTrain()
    {
        var dock = new RideTrackDock("lower", RigidPose3d.Identity, 1e-6, 1e-6);
        var moving = new RideMovingTrack("lift", [dock], new(Pose(2)));
        var graph = new RideRouteGraph([Edge("station", "a", "b"), Edge("lift", "c", "d")],
            [new("connection", [new("station"), new("lift")])], trains: [new("a", 4)], movingTracks: [moving],
            dockConnections: [new(new("station"), new("lift"), "lift", "lower")]);
        RideReplayResult result = RideOperations.Replay(graph,
        [
            new RideLocalizationEvent(0, 0, "a", Location(new RideEdgeSpan(new("lift"), 2, 4))),
            new RideReservationEvent(0, 1, "a", "connection"),
            new RideTrackPoseEvent(1, 0, "lift", new(Pose(3), "lower", true)),
            new RideTrackPoseEvent(2, 0, "lift", new(new(Vector3d.Zero, Quaterniond.FromAxisAngle(Vector3d.UnitZ, 0.01)), "lower", true)),
            new RideTrackPoseEvent(3, 0, "lift", new(RigidPose3d.Identity, "lower", true)),
            new RideReservationEvent(3, 1, "a", "connection"),
            new RideTrackPoseEvent(4, 0, "lift", new(Pose(3))),
            new RideReservationEvent(4, 1, "a", "connection", Release: true),
            new RideTrackPoseEvent(4, 2, "lift", new(Pose(3)))
        ]);
        Assert.IsTrue(result.Events.Skip(1).Take(3).All(item => item.Status == RideEventStatus.ConnectionUnavailable));
        Assert.AreEqual(RideEventStatus.Applied, result.Events[5].Status);
        Assert.AreEqual(RideEventStatus.ReservationConflict, result.Events[6].Status);
        Assert.AreEqual(new Vector3d(5, 0, 0), result.MovingTrackPoses["lift"].Carry(Pose(2)).Position);
        Assert.AreEqual(BlockOccupancy.Occupied, result.Blocks.Single(block => block.BlockId == "lift-block").Occupancy);
    }

    [TestMethod]
    public void InvalidLocalizationRemovesStaleOccupancyAndCancellationReturnsOnlyAnAcceptedPrefix()
    {
        RideOperationalEvent[] events =
        [
            new RideLocalizationEvent(0, 0, "a", Location(new RideEdgeSpan(new("station"), 1, 5))),
            new RideLocalizationEvent(0, 1, "b", Location()),
            new RideLocalizationEvent(1, 0, "a", Location(new(new("station"), 5, 9), new(new("run"), 0, 5)))
        ];
        RideRouteGraph graph = StaticGraph();
        RideReplayResult all = RideOperations.Replay(graph, events);
        Assert.AreEqual(RideEventStatus.InvalidLocalization, all.Events[2].Status);
        Assert.IsTrue(all.Blocks.All(block => block.Occupancy == BlockOccupancy.Unknown));
        RideReplayResult limited = RideOperations.Replay(graph, events, 2);
        Assert.AreEqual(RideReplayStatus.WorkBudgetExhausted, limited.Status);
        Assert.AreEqual(BlockOccupancy.Occupied, limited.Blocks[0].Occupancy);
        Assert.ThrowsExactly<InvalidOperationException>(() => limited.MeasureCapacity(0, 1));
        Assert.AreEqual(RideReplayStatus.Cancelled, RideOperations.Replay(graph, events,
            cancellationToken: new CancellationToken(true)).Status);
    }

    [TestMethod]
    public void PrescribedCarriageAddsRotatingFrameVelocityAccelerationAndAngularTransport()
    {
        var assembly = new RideTrackMotion(new(new(new Vector3d(10, 2, 3),
            Quaterniond.FromAxisAngle(Vector3d.UnitZ, System.Math.PI / 2))),
            new(4, 0, 0), new(-1, 2, 0), new(0, 0, 3), new(0, 0, 2));
        var local = new RideBodyKinematics(Pose(2), Vector3d.UnitY, Vector3d.UnitX,
            new(2, 0, 0), Vector3d.UnitY);
        RideBodyKinematics moving = assembly.Carry(local);
        Assert.AreEqual(0, (moving.Pose.Position - new Vector3d(10, 4, 3)).Length, 1e-12);
        Assert.AreEqual(0, (moving.Pose.TransformDirection(Vector3d.UnitX) - Vector3d.UnitY).Length, 1e-12);
        Assert.AreEqual(0, (moving.LinearVelocityMetresPerSecond - new Vector3d(-3, 0, 0)).Length, 1e-12);
        Assert.AreEqual(0, (moving.LinearAccelerationMetresPerSecondSquared - new Vector3d(-5, -21, 0)).Length, 1e-12);
        Assert.AreEqual(0, (moving.AngularVelocityRadiansPerSecond - new Vector3d(0, 2, 3)).Length, 1e-12);
        Assert.AreEqual(0, (moving.AngularAccelerationRadiansPerSecondSquared - new Vector3d(-7, 0, 2)).Length, 1e-12);
        Assert.AreEqual(Pose(2), local.Pose);

        RideBodyKinematics docked = new RideTrackMotion(new(RigidPose3d.Identity, "dock", true)).Carry(local);
        Assert.AreEqual(local, docked);
    }

    [TestMethod]
    public void OppositeTraversalsSharePhysicalReservationsAndObservations()
    {
        RideReplayResult result = RideOperations.Replay(StaticGraph(),
        [
            new RideLocalizationEvent(0, 0, "a", Location()),
            new RideLocalizationEvent(0, 1, "b", Location()),
            new RideReservationEvent(0, 2, "a", "main"),
            new RideReservationEvent(0, 3, "b", "shuttle"),
            new RideLocalizationEvent(1, 0, "b", Location(new RideEdgeSpan(new("station", TrackTravelDirection.Reverse), 9, 8)))
        ]);
        Assert.AreEqual(RideEventStatus.ReservationConflict, result.Events[3].Status);
        Assert.AreEqual(RideEventStatus.OccupancyConflict, result.Events[4].Status);
        Assert.AreEqual("a", result.Blocks[0].ReservedTrainId);
        Assert.AreEqual("b", result.Blocks[0].OccupyingTrainIds.Single());
        Assert.IsNotNull(result.FaultReason);
    }

    [TestMethod]
    public void MovingEdgeCannotUndockAcrossATrainSpanAndCannotLocalizeThroughAnOpenConnection()
    {
        var dock = new RideTrackDock("lower", RigidPose3d.Identity, 1e-6, 1e-6);
        var moving = new RideMovingTrack("lift", [dock], new(RigidPose3d.Identity, "lower", true));
        var graph = new RideRouteGraph([Edge("station", "a", "b"), Edge("lift", "c", "d")],
            [new("connection", [new("station"), new("lift")])], trains: [new("a", 4), new("b", 4)], movingTracks: [moving],
            dockConnections: [new(new("station"), new("lift"), "lift", "lower")]);
        RideTrainLocation across = Location(new(new("station"), 8, 10), new(new("lift"), 0, 1));
        RideReplayResult result = RideOperations.Replay(graph,
        [
            new RideLocalizationEvent(0, 0, "a", across),
            new RideLocalizationEvent(0, 1, "b", Location()),
            new RideTrackPoseEvent(1, 0, "lift", new(Pose(3))),
            new RideLocalizationEvent(1, 1, "a", Location(new RideEdgeSpan(new("lift"), 2, 4))),
            new RideTrackPoseEvent(1, 2, "lift", new(Pose(3))),
            new RideLocalizationEvent(2, 0, "a", across)
        ]);
        Assert.AreEqual(RideEventStatus.OccupancyConflict, result.Events[2].Status);
        Assert.AreEqual(RideEventStatus.Applied, result.Events[4].Status);
        Assert.AreEqual(RideEventStatus.InvalidLocalization, result.Events[5].Status);
        Assert.IsNull(result.Locations["a"]);
        Assert.IsTrue(result.Blocks.All(block => block.Occupancy == BlockOccupancy.Unknown));
    }

    private static RideRouteGraph StaticGraph() => new([Edge("station", "A", "B"), Edge("run", "B", "C")],
        [new("main", [new("station"), new("run")]), new("shuttle", [new("station", TrackTravelDirection.Reverse)])],
        [new("st", "station-block", 10)], [new("a", 20), new("b", 8)]);

    private static RideTrainLocation Location(params RideEdgeSpan[] spans) => new(spans);
    private static RideEdge Edge(string id, string start, string end) => new(id, start, end, 10, [new(id + "-block", 0, 10)], allowsReverse: true);
    private static RigidPose3d Pose(double x) => new(new Vector3d(x, 0, 0), Quaterniond.Identity);
}
