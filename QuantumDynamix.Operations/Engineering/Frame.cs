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


internal sealed record Accepted(PrescribedPathState State, EngineeringFrame Frame,
    RideOperations.SessionState Operations, int EventCount, int NextCommand, Dictionary<string, int> Branches, Dictionary<string, double> WheelOrigins);

/// <summary>Accepted observations sharing one time and run identity.</summary>
public sealed class EngineeringFrame
{
    private readonly Dictionary<(string, string?), MotionReading> readings = new();
    private readonly Dictionary<(string, string), KinematicWheelSample> wheels = new();
    /// <summary>Effective run, side and revision provenance.</summary>
    public ResultOrigin Source { get; private set; }
    /// <summary>Accepted simulation time.</summary>
    public TimePoint Time => Source.Time;
    /// <summary>Reference distance along the itinerary.</summary>
    public RoutePoint Position { get; }
    /// <summary>One edge binding before applying the traversal direction.</summary>
    public GeometryRoutePosition Visit { get; }
    /// <summary>Accumulated absolute travel including reversals.</summary>
    public double TravelledMetres { get; }
    /// <summary>Positive toward increasing route station.</summary>
    public double SignedSpeedMetresPerSecond { get; }
    /// <summary>Device evaluations at this frame.</summary>
    public IReadOnlyList<DeviceReading> Devices { get; }
    /// <summary>Physical block occupancy and reservations.</summary>
    public IReadOnlyList<RideBlockState> Blocks { get; }
    /// <summary>Operations processed at this boundary.</summary>
    public IReadOnlyList<RideEventResult> Operations { get; }
    /// <summary>Ordered observations for the accepted state.</summary>
    public IReadOnlyList<EngineeringEvent> Events { get; }
    /// <summary>Accepted interval ending here, absent at epoch.</summary>
    public AcceptedStepRecord? Interval { get; }
    /// <summary>Looks up world motion by car occurrence ID.</summary>
    public EngineeringResult<MotionReading> Chassis(string carId) => Read(carId, null);
    /// <summary>Looks up rigid sensor motion and local specific force by car and seat.</summary>
    public EngineeringResult<MotionReading> Seat(string carId, string seatId) => Read(carId, seatId ?? throw new ArgumentNullException(nameof(seatId)));
    private EngineeringResult<MotionReading> Read(string car, string? seat) => readings.TryGetValue((car, seat), out var value)
        ? new(value with { Source = Source }) : new(new EngineeringIssue(Problem.UnknownId, car + "/" + seat, "Unknown car or seat", null, null, null, 0));
    /// <summary>Looks up an independently guided wheel by bogie and wheel.</summary>
    public EngineeringResult<WheelReading> Wheel(string bogieId, string wheelId) => wheels.TryGetValue((bogieId, wheelId), out var sample)
        ? new(new WheelReading(Source, bogieId, wheelId, sample)) : new(new EngineeringIssue(Problem.UnknownId, wheelId, "Unknown wheel", null, null, null, 0));
    /// <summary>Reports unavailable contact evidence for Level A and B.</summary>
    public EngineeringResult<GroupReading> Resultant(string groupId) => new(new EngineeringIssue(Problem.Unavailable, groupId, "Contact loads require qualified physical contact.", null, null, null, 0));
    internal EngineeringFrame Fork(string id)
    {
        var copy = (EngineeringFrame)MemberwiseClone();
        copy.Source = Source with { RunId = id, ParentRunId = Source.RunId };
        return copy;
    }
    private static RigidPose3d Pose(CurveFrame f) => new(f.Position, HeartlineFrameMath.FromBasis(new(
        f.Forward.X, f.Left.X, f.Up.X, f.Forward.Y, f.Left.Y, f.Up.Y, f.Forward.Z, f.Left.Z, f.Up.Z)));
    private static RigidPose3d Compose(RigidPose3d parent, RigidPose3d local) =>
        new(parent.TransformPoint(local.Position), (parent.Orientation * local.Orientation).Normalized());
    private static RigidPose3d Inverse(RigidPose3d p) => new(p.InverseTransformPoint(default), p.Orientation.Conjugated());
    internal EngineeringFrame(EngineeringModel model, ResultOrigin source, PrescribedPathState state, double acceleration,
        EngineeringFrame? previous, IReadOnlyList<DeviceReading> devices, RideReplayResult replay, IReadOnlyList<RideEventResult> operations,
        Dictionary<string, int> branches, Dictionary<string, double> origins, string status, Meter meter, CancellationToken token)
    {
        Source = source;
        var d = model.Design;
        var plan = d.Placement;
        var train = d.Train;
        double station = state.StationMetres;
        Position = new(station);
        SignedSpeedMetresPerSecond = state.VelocityMetresPerSecond;
        TravelledMetres = previous == null ? 0 : previous.TravelledMetres + System.Math.Abs(station - previous.Position.Metres);
        Devices = devices;
        Blocks = replay.Blocks;
        Operations = operations;
        GeometryRoutePosition Locate(double s) => model.Route.Locate(s, s == 0 ? EvaluationSide.Right : s == model.Route.LengthMetres ? EvaluationSide.Left : source.Side);
        Visit = Locate(station);
        var bodies = new List<EngineeringBodySample>();
        var stations = train.Bogies.ToDictionary(b => b.Id, b => station + b.StationOffsetMetres);
        var solved = new HashSet<string>();
        var cars = new Dictionary<string, RigidPose3d>();
        foreach (var chord in plan.Chords)
        {
            token.ThrowIfCancellationRequested();
            var car = model.Cars[chord.CarId];
            double lead = stations[car.FrontBogie];
            var front = car.Design.FrontPinInCar.Position;
            var rear = car.Design.RearPinInCar.Position;
            Require(front.X > rear.X && front.Y == rear.Y && front.Z == rear.Z && solved.Add(car.RearBogie), car.Id, Problem.Unsupported);
            var ranges = new TrailingAxleBranch[chord.Branches.Count];
            for (int i = 0; i < ranges.Length; i++)
            {
                var branch = chord.Branches[i];
                ranges[i] = new(lead - branch.FarthestBehindMetres, lead - branch.NearestBehindMetres);
            }
            meter.Check(plan.MaximumChordEvaluations);
            var fit = ArticulatedPathPlacement.PlaceOnRoute(model.Route, lead, front.X - rear.X, ranges, plan.PositionToleranceMetres,
                plan.MaximumChordEvaluations, branches.TryGetValue(car.Id, out int index) ? index : chord.PreferredBranch, token);
            meter.Place(fit.Evaluations);
            token.ThrowIfCancellationRequested();
            Require(fit.Pose.HasValue, car.Id, Problem.Infeasible, fit.Status.ToString());
            var axle = fit.Pose.Value;
            branches[car.Id] = axle.BranchIndex;
            stations[car.RearBogie] = axle.TrailingStationMetres;
            var mid = Pose(axle.BodyFrame);
            cars[car.Id] = new(mid.TransformPoint(-(front + rear) * 0.5), mid.Orientation);
        }
        var bogies = new Dictionary<string, RigidPose3d>();
        if (model.Profile.Fidelity == EngineeringFidelity.LevelB)
            foreach (var b in train.Bogies)
            {
                double at = stations[b.Id];
                var loc = Locate(at);
                var frame = d.Route.Visits[loc.VisitIndex].Track.Heartline.Evaluate(loc.HeartlineStationMetres, LocalSide(loc)).BankedFrame;
                if (loc.Traversal.Direction == TrackTravelDirection.Reverse) frame = new(frame.Position, -frame.Forward, -frame.Left, frame.Up);
                var world = Compose(Pose(frame), Inverse(b.Design.PinInBogie));
                bogies.Add(b.Id, world);
                origins.TryAdd(b.Id, at);
                foreach (var wheel in b.Design.Wheels)
                {
                    meter.Wheel();
                    var value = model.Paths[(b.Id, wheel.Id)].Sample(at, origins[b.Id], wheel.InitialPhaseRadians, Compose(world, wheel.MountInBogie),
                        wheel.LocalTreadDirection, wheel.RadiusMetres, plan.PositionToleranceMetres, plan.AlignmentToleranceRadians);
                    Require(value.HasValue, wheel.Id, Problem.MissingGuide);
                    wheels.Add((b.Id, wheel.Id), value.Value);
                }
            }
        foreach (var j in plan.Joints)
        {
            var car = model.Cars[j.CarId];
            var parent = Compose(bogies[j.ParentBogieId], j.ParentAttachment);
            var guides = j.Guides.Select(g => new KinematicGuideTarget(g.PointInChildMetres, bogies[g.BogieId].TransformPoint(g.PointInBogieMetres))).ToArray();
            Require(guides.Length > 0, j.CarId, Problem.MissingGuide);
            meter.Check(plan.HingeOptions.MaximumEvaluations);
            var result = j.CloseSecondPin ?
                KinematicHingePlacement.FitBetweenPins(parent, j.ChildAttachment, new(car.Design.RearPinInCar.Position, Pin(car.RearBogie)), guides, j.MinimumRadians, j.MaximumRadians, j.SeedRadians, plan.PositionToleranceMetres, token) :
                KinematicHingePlacement.Fit(parent, j.ChildAttachment, guides, j.MinimumRadians, j.MaximumRadians, j.SeedRadians, plan.PositionToleranceMetres, plan.HingeOptions, token);
            meter.Place(result.Evaluations);
            token.ThrowIfCancellationRequested();
            Require(result.ChildWorldPose.HasValue, j.CarId, Problem.Infeasible, result.Status.ToString());
            cars.Add(j.CarId, result.ChildWorldPose.Value);
        }
        Vector3d Pin(string id) => bogies[id].TransformPoint(model.Bogies[id].Design.PinInBogie.Position);
        EvaluationSide LocalSide(GeometryRoutePosition loc) => loc.Traversal.Direction == TrackTravelDirection.Forward ? source.Side :
            source.Side == EvaluationSide.Left ? EvaluationSide.Right : EvaluationSide.Left;
        foreach (var car in train.Cars)
        {
            var loc = Locate(station + car.MassStationOffsetMetres);
            var track = d.Route.Visits[loc.VisitIndex].Track.Heartline;
            var side = LocalSide(loc);
            var sample = TrackOffsetGeometry.Evaluate(track, null, loc.HeartlineStationMetres, side);
            var basis = sample.Frame;
            int sign = (int)loc.Traversal.Direction;
            if (sign < 0) basis = new(basis.Position, -basis.Forward, -basis.Left, basis.Up);
            bool fitted = cars.TryGetValue(car.Id, out var pose);
            if (!fitted) pose = Pose(basis);
            else
            {
                Require((pose.TransformPoint(car.Design.FrontPinInCar.Position) - Pin(car.FrontBogie)).Length <= plan.PositionToleranceMetres, car.Id, Problem.Infeasible);
                if (plan.Chords.Any(c => c.CarId == car.Id) || plan.Joints.Any(j => j.CarId == car.Id && j.CloseSecondPin))
                    Require((pose.TransformPoint(car.Design.RearPinInCar.Position) - Pin(car.RearBogie)).Length <= plan.PositionToleranceMetres, car.Id, Problem.Infeasible);
            }
            var jet = track.Heartline.Evaluate(sample.Parameter, side);
            var bank = track.Banking.Evaluate(loc.HeartlineStationMetres, side);
            bool known = (!fitted || model.Straight) && jet.DerivativeOrder >= 3 && bank.DerivativeOrder >= 2;
            Vector3d velocity = default, omega = default, linear = default, alpha = default;
            if (known)
            {
                var curve = CurveGeometry.Evaluate(jet);
                double v = sign * SignedSpeedMetresPerSecond, a = sign * acceleration;
                velocity = curve.Tangent * v;
                linear = curve.Tangent * a + curve.CurvatureVector * (v * v);
                omega = sample.FrameAngularRate * v;
                var rate = Vector3d.Cross(curve.Tangent, curve.CurvatureStationDerivative!.Value) + curve.CurvatureVector * bank.FirstDerivative + curve.Tangent * bank.SecondDerivative;
                alpha = sample.FrameAngularRate * a + rate * (v * v);
                bodies.Add(new(car.Id, pose.Position, pose.Orientation, velocity, omega));
            }
            EngineeringValue<Vector3d> Channel(Vector3d value) => known ? EngineeringValue<Vector3d>.FromValue(value, EngineeringEvidence.Sampled) :
                new(EngineeringValidity.Unavailable, null, reason: "Pose derivatives unavailable");
            void Add(string? seat, RigidPose3d local)
            {
                var point = known ? PointTelemetry.Evaluate(new(pose, velocity, omega), new(velocity, default, linear, alpha), new(local),
                    model.Profile.WorldGravityMetresPerSecondSquared, new(Time.Seconds, station)) : default;
                readings.Add((car.Id, seat), new(source, car.Id, seat, loc, known ? point.WorldPose : Compose(pose, local),
                    Channel(point.WorldVelocity), Channel(omega), Channel(point.WorldCoordinateAcceleration), Channel(alpha), Channel(point.LocalSpecificForce)));
            }
            Add(null, RigidPose3d.Identity);
            foreach (var seat in car.Design.Seats) Add(seat.Id, seat.SensorInCar);
        }
        Events = Copy(operations.Select(x => x.Event.GetType().Name).Prepend(status).Select((kind, i) =>
            new EngineeringEvent(Time.Seconds, 0, EngineeringEventPhase.ProtectedState, i, train.Id, kind)));
        if (previous != null) Interval = new(source.Sequence, previous.Time.Seconds, new(Time.Seconds, d.Revision.Topology, model.Profile.Fidelity, bodies), Events);
    }
}
