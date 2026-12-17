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


/// <summary>Immutable prepared route and vehicle ready for independent sessions.</summary>
public sealed class EngineeringModel
{
    internal IReadOnlyDictionary<string, CarUse> Cars { get; }
    internal IReadOnlyDictionary<string, BogieUse> Bogies { get; }
    internal ModelDesign Design { get; }
    /// <summary>Identity of the accepted input.</summary>
    public Revisions Revision => Design.Revision;
    /// <summary>Effective numerical and operating configuration.</summary>
    public RunProfile Profile => Design.Profile;
    /// <summary>Directed geometry indexed by visit.</summary>
    public GeometryBackedRoute Route { get; }
    internal RideRouteGraph Graph { get; }
    internal TrackDeviceSet Devices { get; }
    internal Dictionary<(string, string), KinematicWheelPath> Paths { get; } = new();
    internal IReadOnlyList<TrackStamp> Stamps { get; }
    internal double[] Boundaries { get; }
    internal bool Identity { get; }
    internal bool Straight { get; }
    /// <summary>Freezes and validates route, train, placement and service inputs.</summary>
    public static EngineeringResult<EngineeringModel> Prepare(ModelDesign design, CancellationToken token = default)
        => Attempt("model", () => new EngineeringModel(design, token));
    /// <summary>Freezes and validates route, train, placement and service inputs.</summary>
    public static EngineeringResult<EngineeringModel> Prepare(RoutePlan route, Consist train, ServicePlan service, RunProfile profile,
        PlacementPlan? placement = null, CancellationToken token = default)
        => Prepare(new(new(1, 1), route, train, placement ?? PlacementPlan.Reference, service, profile), token);
    private EngineeringModel(ModelDesign d, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var t = d.Train;
        var p = d.Placement;
        var s = d.Service;
        var v = Copy(d.Route.Visits);
        var cars = Copy(t.Cars.Select(c => c with { Design = c.Design with { Seats = Copy(c.Design.Seats) } }));
        var bogies = Copy(t.Bogies.Select(b => b with { Design = b.Design with { Wheels = Copy(b.Design.Wheels) } }));
        t = t with { Cars = cars, Bogies = bogies };
        p = p with
        {
            Chords = Copy(p.Chords.Select(c => c with { Branches = Copy(c.Branches) })),
            Joints = Copy(p.Joints.Select(j => j with { Guides = Copy(j.Guides) })),
            Wheels = Copy(p.Wheels.Select(w => w with { RailIdsByVisit = Copy(w.RailIdsByVisit) }))
        };
        s = s with { Devices = Copy(s.Devices), Stations = Copy(s.Stations), Events = Copy(s.Events.OrderBy(e => e.TimeSeconds).ThenBy(e => e.Order)) };
        Design = d with { Train = t, Placement = p, Service = s, Route = d.Route with { Visits = v, Seams = Copy(d.Route.Seams.Select(x => x with { Rails = Copy(x.Rails) })) } };
        Require(Revision.Model >= 0 && Revision.Topology >= 0 && Profile.Version >= 0 && !string.IsNullOrWhiteSpace(Profile.Id) && Profile.MaximumEvents > 0 && Profile.RecordingCapacity >= 0 && Profile.NominalStepSeconds > 0 && double.IsFinite(Profile.NominalStepSeconds) && double.IsFinite(Profile.WorldGravityMetresPerSecondSquared.Length), "profile");
        Require(Profile.Fidelity is EngineeringFidelity.LevelA or EngineeringFidelity.LevelB, "fidelity", Problem.Unsupported);
        Require(v.Count > 0 && Design.Route.Seams.Count == v.Count - 1, "seams");
        Require(Enum.IsDefined(s.Entry) && Enum.IsDefined(s.Reverse) && s.Events.All(e => e is RideReservationEvent or RideBlockReservationEvent or RideDispatchEvent or RideFaultEvent or RideResetEvent && e.TimeSeconds >= Profile.Epoch.Seconds && e.Order >= 0), "service");
        Require(Profile.Epoch.Seconds >= 0 && double.IsFinite(Profile.Epoch.Seconds) && double.IsFinite(t.RearExtentMetres + t.FrontExtentMetres), "epoch or footprint");
        Require(s.Events.All(e => double.IsFinite(e.TimeSeconds)) && s.Events.Select(e => (e.TimeSeconds, e.Order)).Distinct().Count() == s.Events.Count, "event order");
        foreach (var b in bogies)
        {
            Require(b.StationOffsetMetres >= -t.RearExtentMetres && b.StationOffsetMetres <= t.FrontExtentMetres, b.Id);
            b.Design.PinInBogie.Validate(b.Id);
        }
        Unique(cars.Select(c => c.Id), "cars");
        Unique(bogies.Select(b => b.Id), "bogies");
        Require(cars.Count > 0 && t.RearExtentMetres >= 0 && t.FrontExtentMetres >= 0 && t.RearExtentMetres + t.FrontExtentMetres > 0, t.Id);
        foreach (var car in cars)
        {
            car.Design.FrontPinInCar.Validate(car.Id);
            car.Design.RearPinInCar.Validate(car.Id);
            foreach (var seat in car.Design.Seats) seat.SensorInCar.Validate(seat.Id);
            Unique(car.Design.Seats.Select(x => x.Id), car.Id);
            Require(car.Design.MassKilograms > 0 && double.IsFinite(car.Design.MassKilograms) && car.MassStationOffsetMetres >= -t.RearExtentMetres && car.MassStationOffsetMetres <= t.FrontExtentMetres, car.Id);
            Require(car.FrontBogie != car.RearBogie && bogies.Any(b => b.Id == car.FrontBogie) && bogies.Any(b => b.Id == car.RearBogie), car.Id, Problem.MissingGuide);
        }
        Cars = cars.ToDictionary(c => c.Id);
        Bogies = bogies.ToDictionary(b => b.Id);
        var drivers = p.Chords.Select(c => c.CarId).Concat(p.Joints.Select(j => j.CarId)).Order();
        Require(Profile.Fidelity == EngineeringFidelity.LevelA ? !drivers.Any() && p.Wheels.Count == 0 :
            drivers.SequenceEqual(cars.Select(c => c.Id).Order()) && p.PositionToleranceMetres > 0 && double.IsFinite(p.PositionToleranceMetres), "placement", Problem.Unsupported);
        var resolved = new HashSet<string>();
        foreach (var chord in p.Chords)
        {
            var car = cars.Single(c => c.Id == chord.CarId);
            Require(!resolved.Contains(car.RearBogie) && chord.Branches.Count > 0 && p.MaximumChordEvaluations > 0, car.Id, Problem.Unsupported);
            resolved.Add(car.FrontBogie);
            resolved.Add(car.RearBogie);
        }
        foreach (var joint in p.Joints)
        {
            var car = cars.Single(c => c.Id == joint.CarId);
            Require(joint.ParentBogieId == car.FrontBogie && joint.Guides.Count > 0 && joint.Guides.All(g => bogies.Any(b => b.Id == g.BogieId)), car.Id, Problem.MissingGuide);
        }
        var bindings = new Dictionary<string, DirectedTrackGeometry>();
        var visits = new List<DirectedTrackGeometry>();
        double start = 0;
        var cuts = new List<double>();
        Identity = true;
        foreach (var visit in v)
        {
            token.ThrowIfCancellationRequested();
            var edge = visit.Edge;
            if (!bindings.TryGetValue(edge.Id, out var binding))
                bindings.Add(edge.Id, binding = new(edge, visit.Track.Rails, visit.Track.Revision, visit.Start.Metres, visit.End.Metres));
            else Require(binding.Edge == edge && binding.Rails == visit.Track.Rails && binding.StartHeartlineMetres == visit.Start.Metres && binding.EndHeartlineMetres == visit.End.Metres, edge.Id);
            Identity &= visit.Track == v[0].Track && visit.Direction == TrackTravelDirection.Forward && visit.Start.Metres == start;
            if (visits.Count > 0)
            {
                var seam = Design.Route.Seams[visits.Count - 1];
                var result = RailJunction.Validate(visits[^1], v[visits.Count - 1].Direction, binding, visit.Direction, seam.Rails, seam.Tolerances);
                Require(result.Status == RailJunctionStatus.Aligned, edge.Id, Problem.InvalidGeometry, result.ToString());
            }
            visits.Add(binding);
            double length = edge.Occupancy.LengthMetres;
            cuts.Add(start);
            foreach (var block in edge.Occupancy.Blocks)
                foreach (double x in new[] { block.StartStationMetres, block.EndStationMetres })
                    cuts.Add(start + (visit.Direction == TrackTravelDirection.Forward ? x : length - x));
            start += length;
        }
        cuts.Add(start);
        Boundaries = cuts.SelectMany(x => new[] { x, x + t.RearExtentMetres, x - t.FrontExtentMetres })
            .Concat(s.Devices.SelectMany(x => new[] { x.StartStationMetres, x.EndStationMetres })).Distinct().Order().ToArray();
        var route = new RideRoute(d.Route.Id, v.Select(x => new RideTraversal(x.Edge.Id, x.Direction)));
        Route = new(route, visits);
        Graph = new(bindings.Values.Select(x => x.Edge), [route], s.Stations, [new(t.Id, cars.Sum(c => c.Design.Seats.Count))]);
        Stamps = Copy(v.Select(x => new TrackStamp(x.Track.Id, x.Track.Revision)));
        Straight = Identity && v[0].Track.Heartline.Heartline.ControlPoints.Count == 2 && v[0].Track.Design.BankRadians == null;
        Require(s.Devices.All(x => TrackEditor.Stable(x.Profile) && x.StartStationMetres >= 0 && x.EndStationMetres <= start), "device", Problem.Unsupported);
        Devices = new(s.Devices, s.Overlap);
        // Sharing is scoped to this frozen route, quadrature and seam tolerance.
        var guides = new List<(IReadOnlyList<string> Rails, KinematicWheelPath Path)>();
        foreach (var w in p.Wheels)
        {
            token.ThrowIfCancellationRequested();
            Require(bogies.Any(b => b.Id == w.BogieId && b.Design.Wheels.Any(a => a.Id == w.WheelId)), w.WheelId, Problem.MissingGuide);
            var path = guides.FirstOrDefault(g => g.Rails.SequenceEqual(w.RailIdsByVisit)).Path;
            if (path == null)
            {
                path = new(Route, w.RailIdsByVisit, p.PositionToleranceMetres, p.WheelLength);
                guides.Add((w.RailIdsByVisit, path));
            }
            Paths.Add((w.BogieId, w.WheelId), path);
        }
        foreach (var b in bogies)
        {
            Unique(b.Design.Wheels.Select(w => w.Id), b.Id);
            foreach (var w in b.Design.Wheels) Require(Paths.ContainsKey((b.Id, w.Id)), w.Id, Problem.MissingGuide);
        }
    }
    /// <summary>Creates a session only after validating its initial frame.</summary>
    public EngineeringResult<EngineeringSession> Start(RunPlan run, CancellationToken token = default)
        => Attempt(run.RunId, () => new EngineeringSession(this, run, null, token));
    /// <summary>Forks a saved state from this exact prepared model into a new run.</summary>
    public EngineeringResult<EngineeringSession> Restore(SessionCheckpoint checkpoint, string newRunId, CancellationToken token = default)
        => Attempt(newRunId, () =>
        {
            Require(checkpoint.Model == this, "checkpoint", Problem.StaleRevision);
            Require(newRunId != checkpoint.SourceRunId, newRunId);
            return new EngineeringSession(this, checkpoint.Run with { RunId = newRunId }, checkpoint, token);
        });
}
