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


internal sealed class Meter(int limit)
{
    internal WorkCounts Counts;
    internal int Used;
    internal void Check(int count) => Require(count >= 0 && count <= limit - Used, "budget", Problem.WorkExhausted);
    internal void Step() { Check(1); Used++; Counts = Counts with { StepAttempts = Counts.StepAttempts + 1 }; }
    internal void Events(int n) { Check(n); Used += n; Counts = Counts with { EventEvaluations = Counts.EventEvaluations + n }; }
    internal void Place(int n) { Check(n); Used += n; Counts = Counts with { PlacementEvaluations = Counts.PlacementEvaluations + n }; }
    internal void Wheel() { Check(1); Used++; Counts = Counts with { WheelEvaluations = Counts.WheelEvaluations + 1 }; }
    internal void Boundary() { Check(1); Used++; Counts = Counts with { BoundaryEvaluations = Counts.BoundaryEvaluations + 1 }; }
}
/// <summary>In-memory continuation including branch choices and operations.</summary>
public sealed class SessionCheckpoint
{
    internal EngineeringModel Model { get; }
    internal RunPlan Run { get; }
    internal EngineeringClockCheckpoint<Accepted> Clock { get; }
    internal bool Paused { get; }
    internal SessionCheckpoint(EngineeringModel model, RunPlan run, EngineeringClockCheckpoint<Accepted> clock, bool paused)
        => (Model, Run, Clock, Paused) = (model, run, clock, paused);
    /// <summary>Run that produced the saved state.</summary>
    public string SourceRunId => Run.RunId;
    /// <summary>Identity of the accepted input.</summary>
    public Revisions Revision => Model.Revision;
    /// <summary>Accepted simulation time.</summary>
    public TimePoint Time => new(Clock.AcceptedTimeSeconds);
    /// <summary>Sequence number for the next accepted interval.</summary>
    public long NextSequence => Clock.NextSequence;
}
/// <summary>Single-writer simulation with immutable accepted frames.</summary>
public sealed class EngineeringSession
{
    private readonly EngineeringModel model;
    private readonly RunPlan run;
    private readonly EngineeringSimulationClock<Accepted> clock;
    private readonly System.Runtime.CompilerServices.ConditionalWeakTable<AcceptedStepRecord, EngineeringFrame> recorded = new();
    private readonly PrescribedPathSimulation? path;
    private readonly Dictionary<string, TrackDeviceControl> controls;
    private readonly string? parent;
    private volatile bool paused;
    /// <summary>Most recent accepted frame, including the initial state.</summary>
    public EngineeringFrame Latest => clock.Capture().State.Frame;
    /// <summary>Whether advancement is suspended.</summary>
    public bool IsPaused => paused;
    /// <summary>Requests suspension at an accepted step boundary.</summary>
    public void Pause() { clock.Pause(); paused = true; }
    /// <summary>Allows future advances.</summary>
    public void Resume() { clock.Resume(); paused = false; }
    /// <summary>Captures an accepted continuation without the output queue.</summary>
    public SessionCheckpoint Capture() => new(model, run, clock.Capture(), paused);
    /// <summary>Starts again at the original epoch with fresh state.</summary>
    public EngineeringResult<EngineeringSession> Restart(string newRunId, CancellationToken token = default)
        => model.Start(run with { RunId = newRunId }, token);
    /// <summary>Drains one accepted interval from the bounded FIFO if enabled.</summary>
    public bool TryRead([NotNullWhen(true)] out EngineeringFrame? frame)
    {
        frame = null;
        if (!clock.TryRead(out var record) || record == null) return false;
        return recorded.TryGetValue(record, out frame);
    }
    internal EngineeringSession(EngineeringModel m, RunPlan input, SessionCheckpoint? saved, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        model = m;
        run = input with { Controls = Copy(input.Controls) };
        ArgumentException.ThrowIfNullOrWhiteSpace(run.RunId);
        var d = m.Design;
        var profile = m.Profile;
        controls = run.Controls.ToDictionary(c => c.Id, c => c.Control);
        Require(controls.Count == m.Devices.Devices.Count && m.Devices.Devices.All(x => controls.ContainsKey(x.Id)), "controls");
        var start = run.Motion.Initial with { TimeSeconds = profile.Epoch.Seconds };
        if (run.Motion.Timeline is { } timeline)
        {
            Require(timeline.Profile.Domain == ProfileDomain.Time && timeline.Profile.Start == 0, "trajectory", Problem.Unsupported);
            foreach (var region in timeline.Profile.Regions)
                Require(TrackEditor.Stable(region.Region.Channels[region.ChannelId]), region.ChannelId, Problem.Unsupported);
            start = Sample(start.TimeSeconds, start.Direction).state;
        }
        else
        {
            Require(m.Identity, "path", Problem.Unsupported);
            path = new(d.Route.Visits[0].Track.Heartline, d.Train.Cars.Select(c => new PrescribedPathCar(c.MassStationOffsetMetres, c.Design.MassKilograms)),
                profile.WorldGravityMetresPerSecondSquared, m.Devices, m.Boundaries);
        }
        if (saved != null)
        {
            parent = saved.SourceRunId;
            var state = saved.Clock.State;
            clock = new(saved.Clock with { State = state with { Frame = state.Frame.Fork(run.RunId) } }, profile.RecordingCapacity);
            if (saved.Paused) Pause();
        }
        else clock = new(start.TimeSeconds, profile.NominalStepSeconds, Accept(start, null, -1, "Start", new(int.MaxValue), token), profile.RecordingCapacity);
    }
    private (PrescribedPathState state, double acceleration) Sample(double time, TrackTravelDirection atRest)
    {
        var s = run.Motion.Timeline!.Sample(time - model.Profile.Epoch.Seconds);
        double v = s.HeartlineVelocityMetresPerSecond;
        return (new(time, s.HeartlineStationMetres, v, v == 0 ? atRest : v > 0 ? TrackTravelDirection.Forward : TrackTravelDirection.Reverse), s.LongitudinalAccelerationMetresPerSecondSquared);
    }
    private Accepted Accept(PrescribedPathState state, Accepted? before, long sequence, string status, Meter meter, CancellationToken token)
    {
        var d = model.Design;
        var t = d.Train;
        double x = state.StationMetres, time = state.TimeSeconds;
        var side = state.Direction == TrackTravelDirection.Forward ? EvaluationSide.Right : EvaluationSide.Left;
        var location = model.Route.Footprint(x - t.RearExtentMetres, x + t.FrontExtentMetres);
        if (state.Direction == TrackTravelDirection.Reverse)
            Require(d.Service.Reverse == ReverseRule.AllowOnEnabledEdges && location.Spans.All(span => d.Route.Visits.First(v => v.Edge.Id == span.Traversal.EdgeId).Edge.AllowsReverse), "reverse", Problem.EntryDenied);
        var commands = d.Service.Events;
        bool retain = commands.Count != 0 || d.Service.Stations.Count != 0;
        int first = before?.NextCommand ?? 0;
        int next = first;
        while (next < commands.Count && commands[next].TimeSeconds == time) next++;
        // Charge the full logical replay even though its accepted prefix is frozen.
        long count = (retain ? before?.EventCount ?? 0 : 0) + 1L + (next - first);
        Require(count <= d.Profile.MaximumEvents, "events", Problem.WorkExhausted);
        meter.Events((int)count);
        var operations = new RideOperations.SessionState(model.Graph, retain ? before?.Operations : null,
            new(time, -1, t.Id, location), commands, first, next, token);
        token.ThrowIfCancellationRequested();
        var replay = operations.Result;
        var latest = replay.Events;
        Require(replay.Status == RideReplayStatus.Complete && latest.All(e => e.Status == RideEventStatus.Applied), "operations", Problem.EntryDenied, latest.FirstOrDefault(e => e.Status != RideEventStatus.Applied).Status.ToString());
        Require(replay.FaultReason == null || state.VelocityMetresPerSecond == 0, "fault", Problem.EntryDenied);
        foreach (var block in replay.Blocks)
            Require(block.Occupancy != BlockOccupancy.Unknown && (block.Occupancy != BlockOccupancy.Occupied ||
                (block.OccupyingTrainIds.All(id => id == t.Id) && (d.Service.Entry != EntryRule.RequireReservationAndClear || block.ReservedTrainId == t.Id))), block.BlockId, Problem.EntryDenied);
        double mass = t.Cars.Sum(c => c.Design.MassKilograms);
        double gravity, acceleration;
        if (path != null)
        {
            var f = path.EvaluateForces(state, run.Motion.Other, id => controls[id]);
            Require(!f.DeviceOverlapConflict, "devices", Problem.Conflict);
            gravity = f.GravityNewtons;
            acceleration = f.AccelerationMetresPerSecondSquared;
        }
        else
        {
            acceleration = Sample(time, state.Direction).acceleration;
            gravity = 0;
            foreach (var car in t.Cars)
            {
                var loc = model.Route.Locate(x + car.MassStationOffsetMetres, side);
                var track = d.Route.Visits[loc.VisitIndex].Track.Heartline;
                gravity += car.Design.MassKilograms * (int)loc.Traversal.Direction * Vector3d.Dot(track.Evaluate(loc.HeartlineStationMetres).BankedFrame.Forward, d.Profile.WorldGravityMetresPerSecondSquared);
            }
        }
        var effort = model.Devices.Evaluate(new TrackDeviceInput(time, x, state.VelocityMetresPerSecond, state.Direction, mass, gravity, run.Motion.Other, side, EvaluationSide.Right), id => controls[id]);
        Require(!effort.HasOverlapConflict, "devices", Problem.Conflict);
        var branches = before == null ? new Dictionary<string, int>() : new(before.Branches);
        var origins = before == null ? new Dictionary<string, double>() : new(before.WheelOrigins);
        var origin = new ResultOrigin(run.RunId, parent, d.Revision, d.Route.Id, model.Stamps, d.Profile, sequence, new(time), side);
        var frame = new EngineeringFrame(model, origin, state, acceleration, before?.Frame, Copy(effort.Devices.Select(e => new DeviceReading(e, path == null))),
            replay, latest, branches, origins, status, meter, token);
        token.ThrowIfCancellationRequested();
        return new(state, frame, operations, (int)count, next, branches, origins);
    }
    /// <summary>Advances toward the requested time within a positive work limit.</summary>
    public AdvanceReport AdvanceTo(TimePoint target, int workLimit, CancellationToken token = default) => Advance(target, workLimit, false, token);
    /// <summary>Advances complete nominal intervals through the horizon.</summary>
    public AdvanceReport AdvancePacedThrough(TimePoint target, int workLimit, CancellationToken token = default) => Advance(target, workLimit, true, token);
    private AdvanceReport Advance(TimePoint target, int limit, bool paced, CancellationToken token)
    {
        var meter = new Meter(limit);
        EngineeringIssue? failure = null;
        EngineeringStepAttempt<Accepted> Trial(EngineeringStepContext<Accepted> c, CancellationToken ct)
        {
            int prior = meter.Used;
            meter.Step();
            var result = Attempt("advance", () =>
            {
                var state = c.State.State;
                double end = c.EndLimitSeconds;
                var commands = model.Design.Service.Events;
                if (c.State.NextCommand < commands.Count)
                    end = System.Math.Min(end, commands[c.State.NextCommand].TimeSeconds);
                PrescribedPathState next;
                string status;
                if (path != null)
                {
                    var step = path.Step(state, end - state.TimeSeconds, run.Motion.Other, id => controls[id]);
                    next = step.State;
                    status = step.Status.ToString();
                }
                else
                {
                    var profile = run.Motion.Timeline!.Profile;
                    end = System.Math.Min(end, profile.End + model.Profile.Epoch.Seconds);
                    foreach (double b in profile.Breakpoints)
                        if (b + model.Profile.Epoch.Seconds > state.TimeSeconds) { end = System.Math.Min(end, b + model.Profile.Epoch.Seconds); break; }
                    Require(end > state.TimeSeconds, "trajectory end", Problem.Infeasible);
                    double from = state.TimeSeconds - model.Profile.Epoch.Seconds;
                    double to = end - model.Profile.Epoch.Seconds;
                    var binding = profile.Regions.First(r => r.Region.Start <= from && r.Region.End >= to);
                    var bound = FunctionDiagnostics.Enclose(binding.Region.Channels[binding.ChannelId], from, to);
                    Require(bound.HasValue && (bound.Value.Lower >= 0 || bound.Value.Upper <= 0), "timed monotonicity", Problem.Unsupported);
                    next = Sample(end, state.Direction).state;
                    Require(state.VelocityMetresPerSecond * next.VelocityMetresPerSecond >= 0, "unresolved reversal", Problem.Unsupported);
                    int sign = (int)next.Direction;
                    foreach (double b in sign > 0 ? model.Boundaries.AsEnumerable() : model.Boundaries.Reverse())
                    {
                        if ((b - state.StationMetres) * sign <= 0 || (next.StationMetres - b) * sign <= 0) continue;
                        double lo = state.TimeSeconds, hi = end;
                        while (true)
                        {
                            ct.ThrowIfCancellationRequested();
                            meter.Boundary();
                            double mid = lo + (hi - lo) / 2;
                            Require(mid > lo && mid < hi, "crossing", Problem.Ambiguous);
                            next = Sample(mid, state.Direction).state;
                            if (next.StationMetres == b)
                            {
                                Require(run.Motion.Timeline.Sample(mid - model.Profile.Epoch.Seconds).EstimatedAbsoluteError.StationMetres == 0, "crossing uncertainty", Problem.Ambiguous);
                                break;
                            }
                            if ((next.StationMetres - b) * sign < 0) lo = mid; else hi = mid;
                        }
                        break;
                    }
                    status = "Timed";
                }
                Require(next.TimeSeconds > state.TimeSeconds && next.TimeSeconds <= end, "motion", Problem.Infeasible, status);
                return Accept(next, c.State, c.Sequence, status, meter, ct);
            });
            if (!result.TryGet(out var accepted))
            {
                failure = result.Failure! with { WorkUsed = meter.Used };
                return new(c.State, null, meter.Used - prior, failure.Detail);
            }
            if (model.Profile.RecordingCapacity > 0) recorded.Add(accepted.Frame.Interval!, accepted.Frame);
            return new(accepted, accepted.Frame.Interval, meter.Used - prior);
        }
        var report = paced ? clock.AdvancePacedThrough(target.Seconds, limit, Trial, token) : clock.AdvanceTo(target.Seconds, limit, Trial, token);
        if (failure?.Code == Problem.WorkExhausted) report = report with { Status = EngineeringAdvanceStatus.WorkLimit };
        return new(report, failure, meter.Counts);
    }
}
