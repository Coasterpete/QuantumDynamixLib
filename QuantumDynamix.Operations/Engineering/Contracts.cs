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

/// <summary>Absolute accepted clock coordinate in seconds.</summary>
public readonly record struct TimePoint(double Seconds);
/// <summary>Distance in metres along the ordered visits.</summary>
public readonly record struct RoutePoint(double Metres);
/// <summary>Arc distance in metres along one authored heartline.</summary>
public readonly record struct HeartlinePoint(double Metres);
/// <summary>Model and topology identities supplied by the caller.</summary>
public readonly record struct Revisions(long Model, long Topology);
/// <summary>Reason an engineering request could not be admitted.</summary>
public enum Problem
{
    /// <summary>Invalid Input.</summary>
    InvalidInput,
    /// <summary>Unsupported.</summary>
    Unsupported,
    /// <summary>Stale Revision.</summary>
    StaleRevision,
    /// <summary>Invalid Geometry.</summary>
    InvalidGeometry,
    /// <summary>Missing Guide.</summary>
    MissingGuide,
    /// <summary>Infeasible.</summary>
    Infeasible,
    /// <summary>Ambiguous.</summary>
    Ambiguous,
    /// <summary>Conflict.</summary>
    Conflict,
    /// <summary>Entry Denied.</summary>
    EntryDenied,
    /// <summary>Unavailable.</summary>
    Unavailable,
    /// <summary>Cancelled.</summary>
    Cancelled,
    /// <summary>Work Exhausted.</summary>
    WorkExhausted,
    /// <summary>Recording Full.</summary>
    RecordingFull,
    /// <summary>Numerical Failure.</summary>
    NumericalFailure,
    /// <summary>Unknown Id.</summary>
    UnknownId,
    /// <summary>Invalid State.</summary>
    InvalidState
}
/// <summary>Request path, kernel detail and work used at refusal.</summary>
public sealed record EngineeringIssue(Problem Code, string Path, string Detail, string? KernelStatus,
    double? Residual, string? ResidualUnit, long WorkUsed);


/// <summary>Named heartline distance with explicit evaluation side.</summary>
public sealed record Marker(string Id, HeartlinePoint Station, EvaluationSide Side);
/// <summary>Continuous spline with bank in radians and offsets in metres.</summary>
public sealed partial record TrackDesign(string Id, SplineCurve3d Heartline, Vector3d InitialUp,
    TrackOffsetProfile SpineOffsets, IScalarFunction? BankRadians,
    RailArrangement Rails, IReadOnlyList<Marker> Markers);
/// <summary>Integration, frame and stationary rail validation controls.</summary>
public sealed record GeometrySettings(QuadratureSettings Length, double FrameToleranceRadians,
    RailValidationSettings RailChecks, bool Closed);

/// <summary>Heartline and all rail samples at one station.</summary>
public sealed record SectionSample(HeartlineTrackSample Track, IReadOnlyList<RailSample> Rails);

/// <summary>One edge binding before applying the traversal direction.</summary>
public sealed record Visit(RideEdge Edge, PreparedTrack Track, HeartlinePoint Start,
    HeartlinePoint End, TrackTravelDirection Direction);
/// <summary>Ordered rail correspondence and geometric admission tolerances.</summary>
public sealed record Seam(IReadOnlyList<RailJunctionMatch> Rails, RailJunctionTolerances Tolerances);
/// <summary>Finite itinerary with one seam per adjacent pair.</summary>
public sealed partial record RoutePlan(string Id, IReadOnlyList<Visit> Visits, IReadOnlyList<Seam> Seams);

/// <summary>Sensor frame relative to its car, in metres.</summary>
public sealed record SeatDesign(string Id, RigidPose3d SensorInCar);
/// <summary>Unspun wheel mount with local tread direction and rolling radius.</summary>
public sealed record WheelDesign(string Id, RigidPose3d MountInBogie,
    Vector3d LocalTreadDirection, double RadiusMetres, double InitialPhaseRadians);
/// <summary>Reusable truck with local pivot and mounted wheels.</summary>
public sealed record BogieDesign(string Id, RigidPose3d PinInBogie, IReadOnlyList<WheelDesign> Wheels);
/// <summary>Reusable car with positive mass, attachment frames and sensors.</summary>
public sealed record CarDesign(string Id, double MassKilograms, RigidPose3d FrontPinInCar,
    RigidPose3d RearPinInCar, IReadOnlyList<SeatDesign> Seats);
/// <summary>Named occurrence with longitudinal mass offset in metres.</summary>
public sealed record CarUse(string Id, CarDesign Design, string FrontBogie, string RearBogie,
    double MassStationOffsetMetres);
/// <summary>Named placement shared by cars referring to the same ID.</summary>
public sealed record BogieUse(string Id, BogieDesign Design, double StationOffsetMetres);
/// <summary>Train with conservative rear and front extents about its reference.</summary>
public sealed partial record Consist(string Id, IReadOnlyList<CarUse> Cars, IReadOnlyList<BogieUse> Bogies,
    double RearExtentMetres, double FrontExtentMetres);
/// <summary>Caller-owned catalog of reusable rails and vehicle components.</summary>
public sealed record CoasterStyle(string Id, RailArrangement Rails,
    IReadOnlyList<CarDesign> Cars, IReadOnlyList<BogieDesign> Bogies);
/// <summary>Single-crossing interval measured backwards from the leading station.</summary>
public readonly record struct AxleSearch(double NearestBehindMetres, double FarthestBehindMetres);
/// <summary>Branch selection for fitting one rigid car between guides.</summary>
public sealed record Chord(string CarId, IReadOnlyList<AxleSearch> Branches,
    int? PreferredBranch);
/// <summary>Child point constrained to a point on a named bogie.</summary>
public sealed record Guide(Vector3d PointInChildMetres, string BogieId, Vector3d PointInBogieMetres);
/// <summary>Bounded attachment rotation about local X with optional second pin.</summary>
public sealed record JointFit(string CarId, string ParentBogieId, RigidPose3d ParentAttachment,
    RigidPose3d ChildAttachment, bool CloseSecondPin, IReadOnlyList<Guide> Guides,
    double MinimumRadians, double MaximumRadians, double SeedRadians);
/// <summary>Rail identifiers in visit order for one wheel.</summary>
public sealed record WheelGuide(string BogieId, string WheelId, IReadOnlyList<string> RailIdsByVisit);
/// <summary>Kinematic constraints and explicit numerical budgets.</summary>
public sealed partial record PlacementPlan(IReadOnlyList<Chord> Chords, IReadOnlyList<JointFit> Joints,
    IReadOnlyList<WheelGuide> Wheels, double PositionToleranceMetres,
    double AlignmentToleranceRadians, int MaximumChordEvaluations,
    NonlinearOptimizationOptions HingeOptions, QuadratureSettings WheelLength);

/// <summary>Required evidence before admitting an occupied block.</summary>
public enum EntryRule
{
    /// <summary>Require Known Clear.</summary>
    RequireKnownClear,
    /// <summary>Require Reservation And Clear.</summary>
    RequireReservationAndClear
}
/// <summary>Policy for decreasing route distance.</summary>
public enum ReverseRule
{
    /// <summary>Forbid.</summary>
    Forbid,
    /// <summary>Allow On Enabled Edges.</summary>
    AllowOnEnabledEdges
}
/// <summary>Operating regions, engagement rules and authored commands.</summary>
public sealed partial record ServicePlan(IReadOnlyList<RideStation> Stations,
    IReadOnlyList<TrackDeviceDefinition> Devices, TrackDeviceOverlap Overlap,
    EntryRule Entry, ReverseRule Reverse, IReadOnlyList<RideOperationalEvent> Events);
/// <summary>Run-local availability and activation.</summary>
public sealed record DeviceSwitch(string Id, TrackDeviceControl Control);

/// <summary>Identified motion and complete device control set.</summary>
public sealed partial record RunPlan(string RunId, MotionPlan Motion, IReadOnlyList<DeviceSwitch> Controls);

/// <summary>Effective model level, gravity in world axes, clock and capacity.</summary>
public sealed partial record RunProfile(string Id, long Version, EngineeringFidelity Fidelity,
    Vector3d WorldGravityMetresPerSecondSquared, TimePoint Epoch,
    double NominalStepSeconds, int RecordingCapacity, int MaximumEvents);
/// <summary>Complete model inputs frozen when prepared.</summary>
public sealed record ModelDesign(Revisions Revision, RoutePlan Route, Consist Train,
    PlacementPlan Placement, ServicePlan Service, RunProfile Profile);


/// <summary>Attempted operations including rejected trials.</summary>
public readonly record struct WorkCounts(long StepAttempts, long EventEvaluations,
    long BoundaryEvaluations, long PlacementEvaluations, long WheelEvaluations);
/// <summary>Accepted clock coverage, interruption and attempted work.</summary>
public sealed record AdvanceReport(EngineeringAdvanceResult Clock, EngineeringIssue? Interruption, WorkCounts Work);


/// <summary>Binding identity for a single visit.</summary>
public readonly record struct TrackStamp(string TrackId, long Revision);
/// <summary>Run lineage, itinerary revisions and accepted side.</summary>
public sealed record ResultOrigin(string RunId, string? ParentRunId, Revisions Revision,
    string RouteId, IReadOnlyList<TrackStamp> Visits, RunProfile Profile,
    long Sequence, TimePoint Time, EvaluationSide Side);
/// <summary>World motion in SI units and specific force in local sensor axes.</summary>
public sealed record MotionReading(ResultOrigin Source, string BodyId, string? SeatId,
    GeometryRoutePosition Location, RigidPose3d WorldPose,
    EngineeringValue<Vector3d> WorldVelocityMetresPerSecond,
    EngineeringValue<Vector3d> WorldAngularVelocityRadiansPerSecond,
    EngineeringValue<Vector3d> WorldAccelerationMetresPerSecondSquared,
    EngineeringValue<Vector3d> WorldAngularAccelerationRadiansPerSecondSquared,
    EngineeringValue<Vector3d> LocalSpecificForceMetresPerSecondSquared);
/// <summary>Guide travel and rotation for an identified wheel.</summary>
public sealed record WheelReading(ResultOrigin Source, string BogieId, string WheelId, KinematicWheelSample Sample);
/// <summary>Grouped contact evidence at its declared datum.</summary>
public sealed record GroupReading(ResultOrigin Source, EngineeringContactResultant Sample);
/// <summary>Device evaluation, with demand only for timed motion.</summary>
public sealed record DeviceReading(TrackDeviceSample Sample, bool DemandOnly);


/// <summary>Validated reference value or a structured refusal.</summary>
public sealed class EngineeringResult<T> where T : class
{
    /// <summary>Accepted value, absent on failure.</summary>
    public T? Value { get; }
    /// <summary>Refusal details, absent on success.</summary>
    public EngineeringIssue? Failure { get; }
    internal EngineeringResult(T value) => Value = value;
    internal EngineeringResult(EngineeringIssue issue) => Failure = issue;
    /// <summary>Gets the accepted value when the request succeeded.</summary>
    public bool TryGet([NotNullWhen(true)] out T? value) => (value = Value) != null;
}

internal sealed class Refusal(EngineeringIssue issue) : Exception(issue.Detail)
{
    internal EngineeringIssue Issue => issue;
}

internal static class Admission
{
    internal static IReadOnlyList<T> Copy<T>(IEnumerable<T> items) => Array.AsReadOnly(items.ToArray());
    internal static void Require([DoesNotReturnIf(false)] bool condition, string path, Problem code = Problem.InvalidInput, string? detail = null)
    {
        if (!condition) throw new Refusal(new(code, path, detail ?? $"{code} at {path}", detail, null, null, 0));
    }
    internal static void Unique(IEnumerable<string> ids, string path)
    {
        var seen = new HashSet<string>();
        foreach (var id in ids) Require(!string.IsNullOrWhiteSpace(id) && seen.Add(id), path + "." + id);
    }
    internal static EngineeringResult<T> Attempt<T>(string path, Func<T> action) where T : class
    {
        try { return new(action()); }
        catch (Refusal e) { return new(e.Issue); }
        catch (Exception e) when (e is ArgumentException or ArithmeticException or OperationCanceledException or InvalidOperationException or NumericalConvergenceException or RailGeometryException or KeyNotFoundException)
        {
            return new(new EngineeringIssue(e is OperationCanceledException ? Problem.Cancelled : e is ArgumentException ? Problem.InvalidInput : Problem.NumericalFailure, path, e.Message, e.GetType().Name, null, null, 0));
        }
    }
}

public sealed partial record Consist
{
    /// <summary>Builds a centered two-pin car named car with the reference at the front pin.</summary>
    public static Consist SingleCar(string id, double massKilograms, double wheelbaseMetres, params SeatDesign[] seats)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(wheelbaseMetres);
        var half = wheelbaseMetres / 2;
        var bogie = new BogieDesign("truck", RigidPose3d.Identity, []);
        var car = new CarDesign("body", massKilograms, new(new(half, 0, 0), Quaterniond.Identity), new(new(-half, 0, 0), Quaterniond.Identity), Copy(seats));
        return new(id, [new("car", car, "front", "rear", -half)], [new("front", bogie, 0), new("rear", bogie, -wheelbaseMetres)], wheelbaseMetres, 0);
    }
}

public sealed partial record PlacementPlan
{
    /// <summary>Selects path-frame placement for Level A.</summary>
    public static PlacementPlan Reference => new([], [], [], 0, 0, 0, new(), new());
    /// <summary>Fits the single car using a trailing search interval in metres.</summary>
    public static PlacementPlan SingleChord(double searchBehindMetres, double toleranceMetres, int maximumEvaluations = 128)
        => Reference with { Chords = [new("car", [new(0, searchBehindMetres)], null)], PositionToleranceMetres = toleranceMetres, MaximumChordEvaluations = maximumEvaluations };
}

public sealed partial record RoutePlan
{
    /// <summary>Creates one full-length visit and a main block when none are supplied.</summary>
    public static RoutePlan Forward(PreparedTrack track, bool allowsReverse = false, params BlockSection[] blocks)
    {
        double length = track.Rails.HeartlineLength;
        var edge = new RideEdge(track.Id, "start", "end", length, blocks.Length == 0 ? [new("main", 0, length)] : blocks, allowsReverse);
        return new(track.Id, [new(edge, track, new(0), new(length), TrackTravelDirection.Forward)], []);
    }
}

public sealed partial record ServicePlan
{
    /// <summary>Creates a forward service that rejects simultaneous engagement.</summary>
    public static ServicePlan Exclusive(params TrackDeviceDefinition[] devices) =>
        new([], Copy(devices), TrackDeviceOverlap.Exclusive, EntryRule.RequireKnownClear, ReverseRule.Forbid, []);
    /// <summary>Defines a constant device acceleration over a route interval with a force limit.</summary>
    public static TrackDeviceDefinition Drive(string id, TrackDeviceKind kind, RoutePoint start, RoutePoint end,
        double accelerationMetresPerSecondSquared, double maximumForceNewtons, TrackDeviceDirections directions = TrackDeviceDirections.Forward)
        => new(id, kind, start.Metres, end.Metres, directions, ScalarTimeline.FromKeyframes(ProfileDomain.Distance,
        [new(start.Metres, accelerationMetresPerSecondSquared), new(end.Metres, accelerationMetresPerSecondSquared)]),
        TrackDeviceRequest.DeviceAcceleration, maximumForceNewtons);
}

/// <summary>Prescribed path dynamics or independent timed kinematics.</summary>
public sealed class MotionPlan
{
    internal PrescribedPathState Initial { get; }
    internal double Other { get; }
    internal LongitudinalTrajectory? Timeline { get; }
    private MotionPlan(PrescribedPathState initial, double other, LongitudinalTrajectory? timeline)
        => (Initial, Other, Timeline) = (initial, other, timeline);
    /// <summary>Starts force-held motion at a route distance and signed speed in m/s.</summary>
    public static MotionPlan OnPath(RoutePoint start, double signedSpeedMetresPerSecond,
        TrackTravelDirection departure, double otherForceNewtons = 0) => new(new(0, start.Metres, signedSpeedMetresPerSecond, departure), otherForceNewtons, null);
    /// <summary>Starts force-held motion at a route distance and signed speed in m/s.</summary>
    public static MotionPlan OnPath(RoutePoint start, double signedSpeedMetresPerSecond) =>
        OnPath(start, signedSpeedMetresPerSecond, signedSpeedMetresPerSecond < 0 ? TrackTravelDirection.Reverse : TrackTravelDirection.Forward);
    /// <summary>Samples an existing time-domain trajectory beginning at elapsed zero.</summary>
    public static MotionPlan Timed(LongitudinalTrajectory timeTrajectory, TrackTravelDirection departure) =>
        new(new(0, 0, 0, departure), 0, timeTrajectory ?? throw new ArgumentNullException(nameof(timeTrajectory)));
}

public sealed partial record RunPlan
{
    /// <summary>Activates each authored device in a new run.</summary>
    public static RunPlan Enabled(string id, MotionPlan motion, ServicePlan service) =>
        new(id, motion, Copy(service.Devices.Select(x => new DeviceSwitch(x.Id, new(true, true)))));
    /// <summary>Copies the run with one device deactivated.</summary>
    public RunPlan WithoutDevice(string id, string newRunId)
    {
        if (!Controls.Any(c => c.Id == id)) throw new ArgumentException(nameof(id));
        return this with { RunId = newRunId, Controls = Copy(Controls.Select(c => c.Id == id ? new DeviceSwitch(id, new(c.Control.Available, false)) : c)) };
    }
}

