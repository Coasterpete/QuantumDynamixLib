using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.IO;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Operations;
using QuantumDynamix.Physics;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Telemetry;
using QuantumDynamix.Track;
using Bcl = System.Math;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class BetaOperatingTimelineTests
{
    [TestMethod]
    public void MainLoopTwoTrainDispatchesAndAcceptedRecordsMatchAcrossOfflinePauseAndPacing()
    {
        var scenario = new NominalMainLoop();
        var offline = scenario.Run();
        var paced = scenario.Run(wallStep: 1.0 / 30, timeScale: 3);
        var slowerDisplay = scenario.Run(wallStep: 1.0 / 11, timeScale: 0.5);
        Assert.AreEqual(offline.Digest, paced.Digest);
        Assert.AreEqual(offline.Digest, slowerDisplay.Digest);
        Assert.AreEqual(offline.RecordCount, paced.RecordCount);
        Assert.AreEqual(offline.First, paced.First);
        Assert.AreEqual(offline.Second, paced.Second);
        Assert.IsTrue(offline.First >= 2 && offline.Second >= 2, $"Departures {offline.First}, {offline.Second}");
    }

    [TestMethod]
    public void TwoTrainTimelineUsesTheProtectedAlternateDeckAndReplaysEveryAcceptedRecord()
    {
        var scenario = new NominalMainLoop(includeAlternate: true);
        var offline = scenario.Run();
        var paced = scenario.Run(wallStep: 1.0 / 30, timeScale: 3);
        var slower = scenario.Run(wallStep: 1.0 / 11, timeScale: 0.5);
        Assert.AreEqual(offline, paced);
        Assert.AreEqual(offline, slower);
        Assert.IsTrue(offline.First >= 2 && offline.Second >= 2, $"Departures {offline.First}, {offline.Second}");
    }

    [TestMethod]
    public void ProtectedDeckCarriesAStoppedFootprintAndEnablesTheExitOnlyAtTheSettledDock()
    {
        var lower = new RideTrackPose(new(new(20, 0, 0), Quaterniond.Identity), "lower", true);
        var upper = new RideTrackPose(new(new(20, 1.5, 0), Quaterniond.Identity), "upper", true);
        var assembly = new RideMovingTrack("deck", [new("lower", lower.Pose, 1e-4, 1e-4), new("upper", upper.Pose, 1e-4, 1e-4)], lower);
        var lowerConnection = new RideDockConnection(new("approach"), new("deck"), "deck", "lower");
        var upperConnection = new RideDockConnection(new("deck"), new("pocket"), "deck", "upper");
        DirectedTrackGeometry approach = Bind("approach", "a", "b", default, new(20, 0, 0));
        DirectedTrackGeometry deck = Bind("deck", "deck-in", "deck-out", default, new(12, 0, 0));
        DirectedTrackGeometry pocket = Bind("pocket", "c", "d", new(32, 1.5, 0), new(52, 1.5, 0));
        RailJunctionMatch[] correspondence = [new("rail", "rail", 1, 1)];
        RailJunctionTolerances tolerance = new(1e-4, 1e-4, 1e-4);
        Assert.AreEqual(RailJunctionStatus.Aligned, RailJunction.ValidateDock(approach, deck, lowerConnection,
            assembly, new(lower), correspondence, tolerance).Status);
        Assert.AreEqual(RailJunctionStatus.Aligned, RailJunction.ValidateDock(deck, pocket, upperConnection,
            assembly, new(upper), correspondence, tolerance).Status);
        var graph = new RideRouteGraph([approach.Edge, deck.Edge, pocket.Edge],
            [new("in", [new("approach"), new("deck")]), new("out", [new("deck"), new("pocket")])],
            trains: [new("carried", 20), new("clear", 20)], movingTracks: [assembly], dockConnections: [lowerConnection, upperConnection]);
        var initial = new RideOperations.PhasedState(graph).Advance(0,
            [new RideLocalizationEvent(0, 0, "carried", new([new(new("deck"), 2, 10)])),
             new RideLocalizationEvent(0, 1, "clear", new([]))]);
        var noStopProof = initial.Advance(0.1, [new RideTrackPoseEvent(0.1, 0, "deck", new(lower.Pose))]);
        Assert.AreEqual(RideEventStatus.OccupancyConflict, noStopProof.Snapshot.Events[0].Status);
        Assert.AreEqual(lower, noStopProof.Snapshot.MovingTrackPoses["deck"]);

        var stopped = new HashSet<string>(StringComparer.Ordinal) { "carried" };
        var clock = new EngineeringSimulationClock<RideOperations.PhasedState>(0, 0.005, initial, recordingCapacity: 420);
        var result = clock.AdvanceTo(2, 500, Advance);
        Assert.AreEqual(EngineeringAdvanceStatus.ReachedTarget, result.Status, result.Diagnostic);
        Assert.AreEqual("carried", clock.Capture().State.Snapshot.Reservations["out"]);
        var endpoint = clock.Latest!.Snapshot.Bodies[0];
        TestMath.Near(new(23, 1.5, 0), endpoint.WorldPositionMetres, 1e-12);
        TestMath.Near(default, endpoint.WorldLinearVelocityMetresPerSecond, 1e-12);
        bool attemptedBetweenDocks = false;
        while (clock.TryRead(out var item))
        {
            if (item!.Snapshot.TimeSeconds == 1)
            {
                attemptedBetweenDocks = true;
                TestMath.Near(new(23, 0.75, 0), item.Snapshot.Bodies[0].WorldPositionMetres, 1e-12);
                Assert.AreEqual(1.40625, item.Snapshot.Bodies[0].WorldLinearVelocityMetresPerSecond.Y, 1e-12);
                Assert.AreEqual("ConnectionUnavailable", item.Events[^1].Kind);
            }
        }
        Assert.IsTrue(attemptedBetweenDocks);

        EngineeringStepAttempt<RideOperations.PhasedState> Advance(EngineeringStepContext<RideOperations.PhasedState> trial, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            double end = trial.EndLimitSeconds, u = end / 2;
            double y = 1.5 * u * u * u * (10 + u * (-15 + 6 * u));
            double rate = 1.5 / 2 * 30 * u * u * (1 - u) * (1 - u);
            double acceleration = 1.5 / 4 * 60 * u * (1 - u) * (1 - 2 * u);
            RideTrackPose pose = end == 2 ? upper : new(new(new(20, y, 0), Quaterniond.Identity));
            RideTrackMotion motion = new(pose, new(0, rate, 0), new(0, acceleration, 0));
            var batch = new List<RideOperationalEvent> { new RideTrackPoseEvent(end, 0, "deck", pose) };
            if (end is 1 or 2) { batch.Add(new RideReservationEvent(end, 1, "carried", "out")); }
            var accepted = trial.State.Advance(end, batch, stopped);
            Assert.AreEqual(RideEventStatus.Applied, accepted.Snapshot.Events[0].Status);
            var left = motion.Carry(new(new(new(3, 0, 0), Quaterniond.Identity)));
            var right = motion.Carry(new(new(new(9, 0, 0), Quaterniond.Identity)));
            var snapshot = new EngineeringSnapshot(end, 1, EngineeringFidelity.LevelB,
                [new("carried/car-0", left.Pose.Position, left.Pose.Orientation, left.LinearVelocityMetresPerSecond, default),
                 new("carried/car-1", right.Pose.Position, right.Pose.Orientation, right.LinearVelocityMetresPerSecond, default)],
                devices: [new("deck", default, default, EngineeringValue<bool>.FromValue(pose.Locked), EngineeringValue<double>.FromValue(y))]);
            var events = accepted.Snapshot.Events.Select((entry, i) => new EngineeringEvent(end, 0, EngineeringEventPhase.Outcome,
                i, "deck", entry.Status.ToString())).ToArray();
            return new(accepted, new(trial.Sequence, trial.StartTimeSeconds, snapshot, events), 1);
        }

        static DirectedTrackGeometry Bind(string id, string from, string to, Vector3d start, Vector3d end)
        {
            const double profileDomain = 21;
            var track = new HeartlineTrack(SplineCurve3d.Clamped([start, end], 1), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, profileDomain));
            var rail = new RailDefinition("rail", TrackOffsetProfile.Constant(default, profileDomain),
                new([TrackProfiles.Circle(0.08)]), ScalarFunctions.Constant(0, profileDomain, 0));
            var geometry = new RailGeometry(track, new([rail]), new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
            double length = geometry.HeartlineLength;
            return new(new(id, from, to, length, [new(id, 0, length)]), geometry, 1, 0, length);
        }
    }

    [TestMethod]
    public void EqualTimeProtectionUsesCompleteFootprintsAndFaultsSurviveUntilKnownReset()
    {
        RideEdge first = new("A", "a", "b", 10, [new("a", 0, 10)]);
        RideEdge second = new("B", "b", "c", 10, [new("b", 0, 10)]);
        RideEdge third = new("C", "c", "d", 10, [new("c", 0, 10)]);
        var graph = new RideRouteGraph([first, second, third], [new("run", [new("C")])], trains: [new("one", 20), new("two", 20)]);
        var initial = new RideOperations.PhasedState(graph).Advance(0,
            [new RideLocalizationEvent(0, 0, "one", On("A")), new RideLocalizationEvent(0, 1, "two", On("B")),
             new RideBlockReservationEvent(0, 2, "two", "b")]);
        var premature = initial.Advance(0.5, [new RideBlockReservationEvent(0.5, 0, "two", "b", Release: true)]);
        Assert.AreEqual(RideEventStatus.OccupancyConflict, premature.Snapshot.Events[0].Status);
        var handedOff = initial.Advance(1,
            [new RideBlockReservationEvent(1, 0, "one", "b"), new RideLocalizationEvent(1, 1, "one", On("B")),
             new RideBlockReservationEvent(1, 2, "two", "b", Release: true), new RideLocalizationEvent(1, 3, "two", On("C"))]);
        Assert.IsTrue(handedOff.Snapshot.Events.All(item => item.Status == RideEventStatus.Applied));
        Assert.AreEqual("one", handedOff.Snapshot.Blocks.Single(block => block.BlockId == "b").ReservedTrainId);
        Assert.AreEqual("two", initial.Snapshot.Blocks.Single(block => block.BlockId == "b").ReservedTrainId);

        var fault = handedOff.Advance(2, [new RideReservationEvent(2, 0, "one", "run"),
            new RideFaultEvent(2, 2, "sensor unavailable"), new RideLocalizationEvent(2, 1, "two", null), new RideResetEvent(2, 3)]);
        Assert.AreEqual("sensor unavailable", fault.Snapshot.FaultReason);
        Assert.AreEqual(BlockOccupancy.Unknown, fault.Snapshot.Blocks.Single(block => block.BlockId == "c").Occupancy);
        Assert.AreEqual(RideEventStatus.Faulted, fault.Snapshot.Events[2].Status);
        Assert.AreEqual(RideEventStatus.UnknownOccupancy, fault.Snapshot.Events[3].Status);
        var restored = fault.Advance(3, [new RideResetEvent(3, 0), new RideLocalizationEvent(3, 1, "two", On("C"))]);
        Assert.IsNull(restored.Snapshot.FaultReason);
        Assert.AreEqual(BlockOccupancy.Occupied, restored.Snapshot.Blocks.Single(block => block.BlockId == "c").Occupancy);

        static RideTrainLocation On(string edge) => new([new(new(edge), 2, 7)]);
    }

    // The nominal main-loop portion of the approved scenario. The route uses the exact 50 m circle,
    // so a projected gravity calculation in world -Z has zero longitudinal component everywhere.
    private sealed class NominalMainLoop
    {
        private const double Radius = 50, Mass = 3000, Cruise = 8, Dwell = 8, Station = 12, HalfExtent = 4;
        private const double SensorFaultTime = 0.25, SensorRecoveryTime = 0.5;
        private static readonly string[] BlockIds = ["station", "drive", "north", "return", "brake"];
        private readonly double[] boundaries;
        private readonly double length;
        private readonly GeometryBackedRoute geometry;
        private readonly RideRouteGraph graph;
        private readonly OperatingDeck? alternate;

        internal NominalMainLoop(bool includeAlternate = false)
        {
            double[] authored = [0, 24, 80, 140, 240, 2 * Bcl.PI * Radius];
            boundaries = new double[authored.Length];
            var sections = new RailCrossSection([TrackProfiles.Circle(0.08)]);
            var edges = new RideEdge[BlockIds.Length];
            var bindings = new DirectedTrackGeometry[BlockIds.Length];
            for (int i = 0; i < edges.Length; i++)
            {
                double a = authored[i] / Radius, b = authored[i + 1] / Radius;
                double weight = Bcl.Cos((b - a) / 2);
                Vector3d center = new(0, Radius, 0);
                var heartline = SplineCurve3d.Clamped([center + Radial(a), center + Radial((a + b) / 2) / weight, center + Radial(b)],
                    2, [1, weight, 1]);
                var track = new HeartlineTrack(heartline, Vector3d.UnitZ, TrackOffsetProfile.Constant(default, 320));
                var rails = new RailGeometry(track, new([Rail("left", 0.6), Rail("right", -0.6)]),
                    new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
                double width = rails.HeartlineLength;
                boundaries[i + 1] = boundaries[i] + width;
                Assert.AreEqual(authored[i + 1], boundaries[i + 1], 1e-8);
                edges[i] = new(BlockIds[i], $"node-{i}", $"node-{(i + 1) % BlockIds.Length}", width, [new(BlockIds[i], 0, width)]);
                bindings[i] = new(edges[i], rails, 1, 0, width);
            }
            length = boundaries[^1];
            for (int i = 0; i < bindings.Length; i++)
            {
                var seam = RailJunction.Validate(bindings[i], TrackTravelDirection.Forward, bindings[(i + 1) % bindings.Length],
                    TrackTravelDirection.Forward, [new("left", "left", 1, 1), new("right", "right", 1, 1)],
                    new(1e-4, 1e-4, 1e-4));
                Assert.AreEqual(RailJunctionStatus.Aligned, seam.Status, $"loop seam {i}");
            }
            var loop = new RideRoute("loop", BlockIds.Select(id => new RideTraversal(id)));
            geometry = new(loop, bindings);
            RideRoute departure = new("departure", [new("station")]);
            RideStation[] stations = [new("station", "station", Dwell)];
            RideTrain[] trains = [new("one", 20), new("two", 20)];
            if (includeAlternate)
            {
                alternate = new(boundaries[3], bindings[3]);
                graph = new([.. edges, .. alternate.Edges], [loop, departure, alternate.Inlet, alternate.Exit],
                    stations: stations, trains: trains, movingTracks: [alternate.Assembly], dockConnections: alternate.Docks);
            }
            else { graph = new(edges, [loop, departure], stations: stations, trains: trains); }

            RailDefinition Rail(string id, double left) => new(id, TrackOffsetProfile.Constant(new(0, left, 0), 320), sections,
                ScalarFunctions.Constant(0, 320, 0));
            static Vector3d Radial(double angle) => new(Radius * Bcl.Sin(angle), -Radius * Bcl.Cos(angle), 0);
        }

        internal (int First, int Second, int RecordCount, string Digest) Run(double? wallStep = null, double timeScale = 1)
        {
            Train secondTrain = alternate is { } deck
                ? new("two", deck.DeckStart + 6, 0, Station + length, null, Alternate: true)
                : new("two", 168, Cruise, Station + length, null);
            Train[] trains = [new("one", Station, 0, Station + length, Dwell), secondTrain];
            var state = Observe(new(trains, new(graph)), 0, dispatch: false);
            var clock = new EngineeringSimulationClock<Model>(0, 0.005, state, recordingCapacity: 25_000);
            const double stop = 100;
            if (wallStep is double seconds)
            {
                for (int frame = 1; ; frame++)
                {
                    double horizon = frame * seconds * timeScale;
                    if (horizon >= stop) { break; }
                    if (frame == 137)
                    {
                        clock.Pause();
                        Assert.AreEqual(EngineeringAdvanceStatus.Paused, clock.AdvancePacedThrough(horizon, 1_000, Step).Status);
                        clock.Resume();
                    }
                    var result = clock.AdvancePacedThrough(horizon, 1_000, Step);
                    Assert.IsTrue(result.Status is EngineeringAdvanceStatus.ReachedTarget or EngineeringAdvanceStatus.PacingBoundary);
                }
            }
            var final = clock.AdvanceTo(stop, 50_000, Step);
            Assert.AreEqual(EngineeringAdvanceStatus.ReachedTarget, final.Status, final.Diagnostic);
            Model last = clock.Capture().State;
            int first = last.Operations.Snapshot.Dispatches.Count(dispatch => dispatch.TrainId == "one");
            int second = last.Operations.Snapshot.Dispatches.Count(dispatch => dispatch.TrainId == "two");
            using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
            int count = 0;
            int launchFailures = 0;
            int detectedFaults = 0, rejectedResets = 0, acceptedResets = 0;
            bool midMoveDenied = false, settledExit = false, crossedSwitch = false;
            var firstPath = new List<ClearanceMotionKnot> { new(0, Center(trains[0])) };
            var secondPath = new List<ClearanceMotionKnot> { new(0, Center(trains[1])) };
            while (clock.TryRead(out AcceptedStepRecord? record))
            {
                Assert.AreEqual(count, record!.Sequence);
                hash.AppendData(Encoding.UTF8.GetBytes(EngineeringRecordJson.WriteStep(record)));
                launchFailures += record.Events.Count(item => item.Kind == "launch-unavailable");
                detectedFaults += record.Events.Count(item => item.Kind == "RideFaultEvent/Applied");
                rejectedResets += record.Events.Count(item => item.Kind == "RideResetEvent/UnknownOccupancy");
                acceptedResets += record.Events.Count(item => item.Kind == "RideResetEvent/Applied");
                midMoveDenied |= record.Events.Any(item => item.Kind == "RideReservationEvent/ConnectionUnavailable" && item.SourceId == "two");
                settledExit |= record.Events.Any(item => item.Kind == "alternate-exit-reserved" && item.SourceId == "two");
                crossedSwitch |= record.Events.Any(item => item.Kind == "alternate-route-merged" && item.SourceId == "two");
                if (wallStep is null)
                {
                    var snapshot = record.Snapshot;
                    firstPath.Add(new(snapshot.TimeSeconds, (snapshot.Bodies[0].WorldPositionMetres + snapshot.Bodies[1].WorldPositionMetres) / 2));
                    secondPath.Add(new(snapshot.TimeSeconds, (snapshot.Bodies[2].WorldPositionMetres + snapshot.Bodies[3].WorldPositionMetres) / 2));
                }
                count++;
            }
            Assert.AreEqual(1, launchFailures);
            Assert.AreEqual(1, detectedFaults);
            Assert.AreEqual(1, rejectedResets);
            Assert.AreEqual(1, acceptedResets);
            Assert.IsTrue(last.Operations.Snapshot.Dispatches.First(departure => departure.TrainId == "one").TimeSeconds >= 9);
            if (alternate is not null)
            {
                Assert.IsTrue(midMoveDenied);
                Assert.IsTrue(settledExit);
                Assert.IsTrue(crossedSwitch);
                Assert.IsFalse(last.Operations.Snapshot.Reservations.ContainsKey("alternate-exit"));
            }
            if (wallStep is null) { CheckContinuousClearance(firstPath, secondPath, stop); }
            return (first, second, count, Convert.ToHexString(hash.GetHashAndReset()));

            Vector3d Center(Train train) => (PlacedBody(train, train.Station - 3, 0).Pose.Position
                + PlacedBody(train, train.Station + 3, 0).Pose.Position) / 2;

            static void CheckContinuousClearance(List<ClearanceMotionKnot> first, List<ClearanceMotionKnot> second, double stop)
            {
                var extent = ClearanceEnvelope.Sphere(4); // 3 m to each car center, plus its 1 m fixture envelope.
                var train1 = new ClearanceMotion("one", extent, first);
                var train2 = new ClearanceMotion("two", extent, second);
                var pier = new ClearanceMotion("pier", ClearanceEnvelope.Sphere(1), [new(0, new(0, Radius, 0)), new(stop, new(0, Radius, 0))]);
                // At every force-held interval, |p''| <= 4 + 8^2 / 50. The chord error is
                // bounded by |p''| dt^2/8, with dt <= 5 ms. The deck's quintic acceleration
                // also fits the 5.28 m/s^2 bound. Add 1 um of evaluated-point allowance.
                double oneTrainError = (4 + Cruise * Cruise / Radius) * 0.005 * 0.005 / 8 + 1e-6;
                var settings = new ClearanceSettings(0.01, 2 * oneTrainError, 1e-8);
                Assert.AreEqual(ClearanceStatus.ResolvedClear, DynamicClearance.Screen(train1, train2, new(0, stop), settings, 1e-6).Status);
                Assert.AreEqual(ClearanceStatus.ResolvedClear, DynamicClearance.Screen(train1, pier, new(0, stop), settings, 1e-6).Status);
                Assert.AreEqual(ClearanceStatus.ResolvedClear, DynamicClearance.Screen(train2, pier, new(0, stop), settings, 1e-6).Status);
            }
        }

        private EngineeringStepAttempt<Model> Step(EngineeringStepContext<Model> context, CancellationToken cancellation)
        {
            cancellation.ThrowIfCancellationRequested();
            Model before = context.State;
            double start = context.StartTimeSeconds;
            double endpoint = context.EndLimitSeconds;
            if (start < SensorFaultTime) { endpoint = Bcl.Min(endpoint, SensorFaultTime); }
            else if (start < SensorRecoveryTime) { endpoint = Bcl.Min(endpoint, SensorRecoveryTime); }
            if (alternate is not null)
            {
                if (start < OperatingDeck.MoveStart) { endpoint = Bcl.Min(endpoint, OperatingDeck.MoveStart); }
                else if (start < OperatingDeck.MidMove) { endpoint = Bcl.Min(endpoint, OperatingDeck.MidMove); }
                else if (start < OperatingDeck.Settled) { endpoint = Bcl.Min(endpoint, OperatingDeck.Settled); }
            }
            var trials = new Trial[before.Trains.Length];
            for (int i = 0; i < trials.Length; i++)
            {
                Train train = before.Trains[i];
                trials[i] = Plan(train, start);
                endpoint = Bcl.Min(endpoint, trials[i].EventTime);
            }
            if (!(endpoint > start)) { return new(before, null, 1, "The nominal main-loop event did not advance time."); }
            double dt = endpoint - start;
            var accepted = new Train[trials.Length];
            string? failedSensor = endpoint == SensorFaultTime ? "one" : null;
            bool restored = endpoint == SensorRecoveryTime;
            bool deckMoves = alternate is not null && endpoint is >= OperatingDeck.MoveStart and <= OperatingDeck.Settled;
            bool observe = failedSensor is not null || restored || deckMoves;
            string? failedLaunch = null;
            for (int i = 0; i < trials.Length; i++)
            {
                var trial = trials[i];
                bool reached = trial.EventTime == endpoint;
                observe |= reached;
                double station = Bcl.FusedMultiplyAdd(0.5 * trial.Acceleration, dt, trial.Train.Speed) * dt + trial.Train.Station;
                double speed = Bcl.FusedMultiplyAdd(trial.Acceleration, dt, trial.Train.Speed);
                if (reached && trial.StationTarget is double target)
                {
                    Assert.AreEqual(target, station, 1e-8);
                    station = target;
                }
                double? ready = trial.Train.Ready;
                double nextStop = trial.Train.NextStop;
                if (reached && trial.Kind == Boundary.Stop)
                {
                    Assert.AreEqual(0, speed, 1e-8);
                    speed = 0;
                    ready = endpoint + Dwell;
                    nextStop += length;
                }
                if (reached && trial.Kind == Boundary.Cruise) { speed = Cruise; }
                if (reached && trial.Kind == Boundary.Dwell && trial.Train.Id == "one" && ready == SensorRecoveryTime + Dwell)
                {
                    failedLaunch = trial.Train.Id;
                    ready = endpoint + 0.5;
                }
                else if (restored && trial.Train.Id == "one")
                {
                    ready = endpoint + Dwell; // The explicit reset restarts station dwell.
                }
                bool onAlternate = trial.Train.Alternate && station - HalfExtent < alternate!.Merge;
                accepted[i] = trial.Train with
                {
                    Station = station, Speed = Bcl.Max(0, speed), Ready = ready, NextStop = nextStop, Alternate = onAlternate
                };
            }

            // The BCL trigonometric evaluation here is an independent exact-circle expression for the
            // nominal main route, with one kinematic body per fixed-offset car.
            var bodies = new List<EngineeringBodySample>();
            var air = new List<EngineeringAirSample>();
            foreach (Train train in accepted)
            {
                for (int j = 0; j < 2; j++)
                {
                    double station = train.Station + (j == 0 ? -3 : 3);
                    var body = PlacedBody(train, station, endpoint);
                    string id = $"{train.Id}/car-{j}";
                    bodies.Add(new(id, body.Pose.Position, body.Pose.Orientation, body.LinearVelocity, body.WorldAngularVelocity));
                    air.Add(new(id, EngineeringValue<Vector3d>.FromValue(body.LinearVelocity)));
                }
            }

            Model model = new(accepted, before.Operations);
            var events = new List<EngineeringEvent>();
            if (observe)
            {
                model = Observe(model, endpoint, dispatch: true, failedSensor, restored, deckMoves);
                foreach (var result in model.Operations.Snapshot.Events)
                {
                    string id = result.Event switch
                    {
                        RideLocalizationEvent located => located.TrainId,
                        RideReservationEvent reserved => reserved.TrainId,
                        RideBlockReservationEvent reserved => reserved.TrainId,
                        RideDispatchEvent dispatched => dispatched.TrainId,
                        RideTrackPoseEvent move => move.MovingEdgeId,
                        _ => "operations"
                    };
                    events.Add(new(endpoint, 0, EngineeringEventPhase.Outcome, events.Count, id,
                        $"{result.Event.GetType().Name}/{result.Status}"));
                    if (result is { Event: RideReservationEvent { RouteId: "alternate-exit", Release: false },
                        Status: RideEventStatus.Applied })
                    { events.Add(new(endpoint, 0, EngineeringEventPhase.Outcome, events.Count, id, "alternate-exit-reserved")); }
                }
            }
            if (before.Trains[1].Alternate && !accepted[1].Alternate)
            { events.Add(new(endpoint, 0, EngineeringEventPhase.Outcome, events.Count, "two", "alternate-route-merged")); }

            var devices = new List<EngineeringDeviceSample>();
            if (alternate is { } movingDeck)
            {
                var motion = movingDeck.Motion(endpoint);
                devices.Add(new("deck", default, default, EngineeringValue<bool>.FromValue(motion.State.Locked),
                    EngineeringValue<double>.FromValue((motion.State.Pose.Position - movingDeck.Upper.Pose.Position).Length)));
            }
            foreach (Train train in model.Trains)
            {
                if (train.Id == failedLaunch)
                {
                    events.Add(new(endpoint, 0, EngineeringEventPhase.Outcome, events.Count, train.Id, "launch-unavailable"));
                    devices.Add(new(train.Id + "/drive", EngineeringValue<double>.FromValue(9000),
                        EngineeringValue<double>.FromValue(0), EngineeringValue<bool>.FromValue(false), default));
                    continue;
                }
                var effort = Plan(train, endpoint);
                devices.Add(new(train.Id + "/drive", EngineeringValue<double>.FromValue(effort.RequestedForce),
                    EngineeringValue<double>.FromValue(effort.AchievedForce), EngineeringValue<bool>.FromValue(effort.AchievedForce != 0), default));
            }

            var snapshot = new EngineeringSnapshot(endpoint, 1, alternate is null ? EngineeringFidelity.LevelA : EngineeringFidelity.LevelB,
                bodies, devices: devices, air: air);
            return new(model, new(context.Sequence, start, snapshot, events), 1);
        }

        private Trial Plan(Train train, double time)
        {
            if (train.Alternate && time < OperatingDeck.Settled)
            { return new(train, 0, OperatingDeck.Settled, null, Boundary.Block); }
            if (train.Ready is double ready)
            { return new(train, 0, ready > time ? ready : double.PositiveInfinity, null, Boundary.Dwell); }
            double drag = 0;
            foreach (double offset in new[] { -3.0, 3.0 })
            {
                var body = PlacedBody(train, train.Station + offset, time);
                var sample = ParameterizedLoads.AerodynamicDrag(body, default, default, 1.2, 0.8, 1.2);
                drag += Vector3d.Dot(sample.Loads.Force, body.Pose.TransformDirection(Vector3d.UnitX));
            }
            double brakeAt = train.NextStop - Cruise * Cruise / (2 * 4);
            bool braking = train.Station >= brakeAt;
            double desired = braking ? -12000 - drag : train.Speed < Cruise ? 9000 - drag : -drag;
            double force = TrackDeviceForceLaws.ForceLimitedPropulsion(desired, 12000, 9000);
            double acceleration = (force + drag) / Mass;
            double eventTime = braking ? time - train.Speed / acceleration
                : acceleration > 0 ? time + (Cruise - train.Speed) / acceleration : double.PositiveInfinity;
            double? stationTarget = braking ? train.NextStop : null;
            var boundary = braking ? Boundary.Stop : Boundary.Cruise;
            if (!braking) { Consider(brakeAt, Boundary.Brake); }
            if (train.Alternate)
            {
                foreach (double station in new[] { alternate!.PocketStart, alternate.Merge })
                {
                    Consider(station - HalfExtent, Boundary.Block);
                    Consider(station + HalfExtent, Boundary.Block);
                }
            }
            double lap = Bcl.Floor(train.Station / length);
            for (int j = 0; j < boundaries.Length - 1; j++)
            {
                for (int side = -1; side <= 1; side += 2)
                {
                    double next = lap * length + boundaries[j] + side * HalfExtent;
                    if (next <= train.Station + 1e-9) { next += length; }
                    Consider(next, Boundary.Block);
                }
            }
            return new(train, acceleration, eventTime, stationTarget, boundary, desired, force);

            void Consider(double target, Boundary kind)
            {
                double distance = target - train.Station;
                double speed2 = train.Speed * train.Speed + 2 * acceleration * distance;
                if (!(distance > 0) || speed2 < 0) { return; }
                double arrival = time + 2 * distance / (train.Speed + Bcl.Sqrt(speed2));
                if (arrival >= eventTime) { return; }
                (eventTime, stationTarget, boundary) = (arrival, target, kind);
            }
        }

        private Model Observe(Model model, double time, bool dispatch, string? failedSensor = null, bool restored = false,
            bool deckMoves = false)
        {
            var journal = new List<RideOperationalEvent>();
            foreach (Train train in model.Trains)
            {
                journal.Add(new RideLocalizationEvent(time, journal.Count, train.Id,
                    train.Id == failedSensor ? null : Footprint(train)));
            }
            if (failedSensor is not null)
            {
                journal.Add(new RideFaultEvent(time, journal.Count, "station sensor unavailable"));
                journal.Add(new RideResetEvent(time, journal.Count));
                var faulted = model.Operations.Advance(time, journal);
                Assert.AreEqual("station sensor unavailable", faulted.Snapshot.FaultReason);
                Assert.AreEqual(BlockOccupancy.Unknown, faulted.Snapshot.Blocks.Single(block => block.BlockId == "station").Occupancy);
                Assert.AreEqual(RideEventStatus.UnknownOccupancy, faulted.Snapshot.Events[^1].Status);
                return new(model.Trains, faulted);
            }
            if (restored) { journal.Add(new RideResetEvent(time, journal.Count)); }
            if (deckMoves)
            {
                journal.Add(new RideTrackPoseEvent(time, journal.Count, "deck", alternate!.Motion(time).State));
                if (time is OperatingDeck.MidMove or OperatingDeck.Settled)
                { journal.Add(new RideReservationEvent(time, journal.Count, "two", "alternate-exit")); }
            }
            var desiredDispatches = new HashSet<string>(StringComparer.Ordinal);
            foreach (Train train in model.Trains)
            {
                if (train.Alternate && time < OperatingDeck.Settled) { continue; }
                var footprint = Footprint(train);
                var current = footprint.Spans.Select(span => span.Traversal.EdgeId).ToHashSet(StringComparer.Ordinal);
                var reserve = new HashSet<string>(current, StringComparer.Ordinal);
                string front = footprint.Spans[^1].Traversal.EdgeId;
                reserve.Add(front switch
                {
                    "deck" => "branch-pocket",
                    "branch-pocket" => "return",
                    _ => BlockIds[(Array.IndexOf(BlockIds, front) + 1) % BlockIds.Length]
                });
                var prior = model.Operations.Snapshot;
                if (!restored && prior.Reservations.TryGetValue("departure", out string? departing) && departing == train.Id
                    && !current.Contains("station"))
                { journal.Add(new RideReservationEvent(time, journal.Count, train.Id, "departure", Release: true)); }
                if (prior.Reservations.TryGetValue("alternate-exit", out string? exiting) && exiting == train.Id
                    && !train.Alternate && !current.Contains("return"))
                { journal.Add(new RideReservationEvent(time, journal.Count, train.Id, "alternate-exit", Release: true)); }
                foreach (string block in alternate is null ? BlockIds : [.. BlockIds, "deck", "branch-pocket"])
                {
                    string? owner = restored ? null : prior.Blocks.Single(item => item.BlockId == block).ReservedTrainId;
                    if (owner == train.Id && !reserve.Contains(block))
                    { journal.Add(new RideBlockReservationEvent(time, journal.Count, train.Id, block, Release: true)); }
                    else if (reserve.Contains(block) && owner != train.Id)
                    { journal.Add(new RideBlockReservationEvent(time, journal.Count, train.Id, block)); }
                }
                if (dispatch && train.Ready is double ready && ready <= time)
                {
                    desiredDispatches.Add(train.Id);
                    journal.Add(new RideDispatchEvent(time, journal.Count, train.Id, "station", "departure"));
                }
            }
            var stopped = deckMoves ? model.Trains.Where(train => train.Speed == 0).Select(train => train.Id)
                .ToHashSet(StringComparer.Ordinal) : null;
            var updated = model.Operations.Advance(time, journal, stopped);
            Assert.IsNull(updated.Snapshot.FaultReason, $"time {time:R}");
            Assert.IsTrue(updated.Snapshot.Blocks.All(block => block.OccupyingTrainIds.Count <= 1));
            foreach (var item in updated.Snapshot.Events)
            {
                if (item.Event is RideLocalizationEvent located)
                {
                    Assert.AreEqual(RideEventStatus.Applied, item.Status, $"time {time:R}, {located.TrainId}");
                    if (located.TrainId == "two" && alternate is not null && time < OperatingDeck.Settled) { continue; }
                    Assert.IsTrue(updated.Snapshot.Blocks.Where(block => block.OccupyingTrainIds.Contains(located.TrainId))
                        .All(block => block.ReservedTrainId == located.TrainId), $"Unreserved footprint at {time:R}");
                }
                if (item.Event is RideDispatchEvent departure)
                {
                    Assert.AreEqual(RideEventStatus.Applied, item.Status, $"time {time:R}, {departure.TrainId}");
                }
                if (item.Event is RideTrackPoseEvent)
                { Assert.AreEqual(RideEventStatus.Applied, item.Status, $"deck pose at {time:R}"); }
            }
            return new(model.Trains.Select(train => desiredDispatches.Contains(train.Id) ? train with { Ready = null } : train).ToArray(), updated);
        }

        private RideTrainLocation Footprint(Train train)
        {
            double station = train.Station;
            if (train.Alternate)
            { return alternate!.Path.Footprint(station - HalfExtent - alternate.DeckStart, station + HalfExtent - alternate.DeckStart); }
            int pass = (int)Bcl.Floor((station - HalfExtent) / length);
            double rear = station - HalfExtent - pass * length;
            double front = station + HalfExtent - pass * length;
            if (front <= length) { return geometry.Footprint(rear, front, pass); }
            return new(geometry.Footprint(rear, length, pass).Spans.Concat(geometry.Footprint(0, front - length, pass + 1).Spans), pass);
        }

        private RigidBodyState PlacedBody(Train train, double station, double time) =>
            train.Alternate && station < alternate!.Merge ? alternate.Body(station, train.Speed, time) : Body(station, train.Speed);

        private static RigidBodyState Body(double station, double speed)
        {
            double turn = station / Radius;
            var (sin, cos) = Bcl.SinCos(turn);
            var pose = new RigidPose3d(new(Radius * sin, Radius * (1 - cos), 0), Quaterniond.FromAxisAngle(Vector3d.UnitZ, turn));
            return new(pose, speed * new Vector3d(cos, sin, 0), new(0, 0, speed / Radius));
        }

        private sealed class OperatingDeck
        {
            internal const double MoveStart = 1, MidMove = 2, Settled = 3;
            private const double Offset = 1.5;
            private readonly Vector3d tangent, left;
            private readonly RideTrackPose lower;
            internal RideTrackPose Upper { get; }
            internal double DeckStart { get; }
            internal double PocketStart { get; }
            internal double Merge { get; }
            internal RideEdge[] Edges { get; }
            internal RideRoute Inlet { get; }
            internal RideRoute Exit { get; }
            internal RideMovingTrack Assembly { get; }
            internal RideDockConnection[] Docks { get; }
            internal GeometryBackedRoute Path { get; }

            internal OperatingDeck(double merge, DirectedTrackGeometry continuation)
            {
                Merge = merge;
                var end = NominalMainLoop.Body(merge, 0).Pose;
                tangent = end.TransformDirection(Vector3d.UnitX);
                left = end.TransformDirection(Vector3d.UnitY);
                var deck = Bind("deck", "deck-in", "deck-out", default, new(12, 0, 0));
                var pocket = Bind("branch-pocket", "pocket-in", continuation.Edge.StartNodeId,
                    end.Position - 20 * tangent, end.Position);
                PocketStart = merge - pocket.Edge.Occupancy.LengthMetres;
                DeckStart = PocketStart - deck.Edge.Occupancy.LengthMetres;
                var deckOrigin = end.Position - (merge - DeckStart) * tangent;
                Upper = new(new(deckOrigin, end.Orientation), "upper", true);
                lower = new(new(deckOrigin + Offset * left, end.Orientation), "lower", true);
                var approach = Bind("branch-approach", "approach-in", "approach-out", lower.Pose.Position - 20 * tangent, lower.Pose.Position);
                Assembly = new("deck", [new("lower", lower.Pose, 1e-4, 1e-4), new("upper", Upper.Pose, 1e-4, 1e-4)], lower);
                Docks = [new(new("branch-approach"), new("deck"), "deck", "lower"),
                    new(new("deck"), new("branch-pocket"), "deck", "upper")];
                Edges = [approach.Edge, deck.Edge, pocket.Edge];
                Inlet = new("alternate-inlet", [new("branch-approach"), new("deck")]);
                Exit = new("alternate-exit", [new("deck"), new("branch-pocket"), new(continuation.Edge.Id)]);
                Path = new(Exit, [deck, pocket, continuation]);
                RailJunctionMatch[] rails = [new("left", "left", 1, 1), new("right", "right", 1, 1)];
                RailJunctionTolerances tolerance = new(1e-4, 1e-4, 1e-4);
                Assert.AreEqual(RailJunctionStatus.Aligned, RailJunction.ValidateDock(approach, deck, Docks[0],
                    Assembly, new(lower), rails, tolerance).Status);
                Assert.AreEqual(RailJunctionStatus.Aligned, RailJunction.ValidateDock(deck, pocket, Docks[1],
                    Assembly, new(Upper), rails, tolerance).Status);
                Assert.AreEqual(RailJunctionStatus.Aligned, RailJunction.Validate(pocket, TrackTravelDirection.Forward,
                    continuation, TrackTravelDirection.Forward, rails, tolerance).Status);
            }

            internal RideTrackMotion Motion(double time)
            {
                if (time < MoveStart) { return new(lower); }
                if (time >= Settled) { return new(Upper); }
                double u = (time - MoveStart) / (Settled - MoveStart);
                double oneMinus = 1 - u;
                double shift = Offset * (1 - u * u * u * (10 + u * (-15 + 6 * u)));
                double rate = -Offset / (Settled - MoveStart) * 30 * u * u * oneMinus * oneMinus;
                double acceleration = -Offset / Bcl.Pow(Settled - MoveStart, 2) * 60 * u * oneMinus * (1 - 2 * u);
                return new(new(new(Upper.Pose.Position + shift * left, Upper.Pose.Orientation)), rate * left, acceleration * left);
            }

            internal RigidBodyState Body(double station, double speed, double time)
            {
                var motion = station < PocketStart ? Motion(time) : new(Upper);
                var carried = motion.Carry(new(new(new(station - DeckStart, 0, 0), Quaterniond.Identity), new(speed, 0, 0)));
                return new(carried.Pose, carried.LinearVelocityMetresPerSecond, default);
            }

            private static DirectedTrackGeometry Bind(string id, string from, string to, Vector3d start, Vector3d end)
            {
                const double domain = 32;
                var track = new HeartlineTrack(SplineCurve3d.Clamped([start, end], 1), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, domain));
                var section = new RailCrossSection([TrackProfiles.Circle(0.08)]);
                var rails = new RailGeometry(track, new([Rail("left", 0.6), Rail("right", -0.6)]),
                    new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));
                double length = rails.HeartlineLength;
                return new(new(id, from, to, length, [new(id, 0, length)]), rails, 1, 0, length);

                RailDefinition Rail(string name, double y) => new(name, TrackOffsetProfile.Constant(new(0, y, 0), domain),
                    section, ScalarFunctions.Constant(0, domain, 0));
            }
        }

        private sealed record Model(Train[] Trains, RideOperations.PhasedState Operations);
        private readonly record struct Train(string Id, double Station, double Speed, double NextStop, double? Ready, bool Alternate = false);
        private readonly record struct Trial(Train Train, double Acceleration, double EventTime, double? StationTarget, Boundary Kind,
            double RequestedForce = 0, double AchievedForce = 0);
        private enum Boundary { Dwell, Cruise, Brake, Stop, Block }
    }
}
