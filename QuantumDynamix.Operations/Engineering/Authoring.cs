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


public sealed partial record TrackDesign
{
    /// <summary>Creates an X-directed line in metres with Z up.</summary>
    public static TrackDesign Straight(string id, double lengthMetres, RailArrangement rails)
        => new(id, SplineCurve3d.Clamped([default, new(lengthMetres, 0, 0)], 1), Vector3d.UnitZ, TrackOffsetProfile.Constant(default, lengthMetres), null, rails, []);
    /// <summary>Uses constant bank-frame offsets and zero section roll.</summary>
    public static RailDefinition FixedRail(string id, Vector3d offsetMetres, double lengthMetres, RailCrossSection section)
        => new(id, TrackOffsetProfile.Constant(offsetMetres, lengthMetres), section, ScalarFunctions.Constant(0, lengthMetres, 0));
}
/// <summary>Validated stationary geometry pinned to a single revision.</summary>
public sealed class PreparedTrack
{
    internal TrackDesign Design { get; }
    internal GeometrySettings Settings { get; }
    /// <summary>Ordinal track identifier.</summary>
    public string Id => Design.Id;
    /// <summary>Identity of the accepted input.</summary>
    public long Revision { get; }
    /// <summary>Continuous banked path and its station map.</summary>
    public HeartlineTrack Heartline => Rails.Track;
    /// <summary>Prepared rail geometry and cross sections.</summary>
    public RailGeometry Rails { get; }
    /// <summary>Validated distance features.</summary>
    public IReadOnlyList<Marker> Markers => Design.Markers;
    internal PreparedTrack(long revision, TrackDesign design, GeometrySettings settings, RailGeometry rails)
        => (Revision, Design, Settings, Rails) = (revision, design, settings, rails);
    /// <summary>Samples all rails and the track on the requested side.</summary>
    public EngineeringResult<SectionSample> At(HeartlinePoint station, EvaluationSide side = EvaluationSide.Automatic)
        => Attempt(Id, () => new SectionSample(Heartline.Evaluate(station.Metres, side), Copy(Rails.Arrangement.Rails.Select(r => Rails.Evaluate(r.Id, station.Metres, side)))));
}
/// <summary>Publishes complete geometry revisions for one track.</summary>
public sealed class TrackEditor
{
    private readonly object gate = new();
    private long newest = -1;
    private volatile PreparedTrack? current;
    /// <summary>Last successfully published geometry.</summary>
    public PreparedTrack? Current => current;
    /// <summary>Validates the supplied definitions and returns a frozen result or a refusal.</summary>
    public EngineeringResult<PreparedTrack> Build(TrackDesign design, GeometrySettings settings, CancellationToken token = default)
        => Apply(null, 1, design, settings, token);
    internal static bool Stable(IScalarFunction f) => !ScalarFunctions.External(f);
    private static bool Stable(TrackOffsetProfile p) => p.IsBuiltInConstant || TrackOffsetGeometry.Functions(p).All(Stable);
    /// <summary>Submits a newer revision against the expected current revision.</summary>
    public EngineeringResult<PreparedTrack> Apply(long? expectedRevision, long nextRevision, TrackDesign design, GeometrySettings settings, CancellationToken token = default)
        => Attempt(design.Id, () =>
        {
            token.ThrowIfCancellationRequested();
            PreparedTrack? old;
            lock (gate)
            {
                old = current;
                Require(old?.Revision == expectedRevision && nextRevision > newest && (old == null || old.Id == design.Id), design.Id, Problem.StaleRevision);
                newest = nextRevision;
            }
            ArgumentException.ThrowIfNullOrWhiteSpace(design.Id);
            var d = design with { Markers = Copy(design.Markers) };
            Unique(d.Markers.Select(m => m.Id), "markers");
            Require(Stable(d.SpineOffsets) && (d.BankRadians == null || Stable(d.BankRadians)) && d.Rails.Rails.All(r => Stable(r.Offsets) && Stable(r.SectionRoll)) && d.Rails.Spacings.All(x => Stable(x.Expected)), d.Id, Problem.Unsupported, "Mutable or external profile");
            var reuse = old != null && old.Settings == settings && old.Design with { Markers = d.Markers, Rails = d.Rails } == d;
            var heart = reuse ? old!.Heartline : new HeartlineTrack(d.Heartline, d.InitialUp, d.SpineOffsets, d.BankRadians, lengthSettings: settings.Length, frameAngularTolerance: settings.FrameToleranceRadians);
            token.ThrowIfCancellationRequested();
            var rails = reuse && old!.Design.Rails == d.Rails ? old.Rails : new RailGeometry(heart, d.Rails, settings.RailChecks);
            if (rails != old?.Rails && rails.Validate(settings.Closed).FirstOrDefault() is { } failure)
                throw new Refusal(new(Problem.InvalidGeometry, d.Id, failure.ToString(), failure.Code.ToString(), null, null, 0));
            foreach (var m in d.Markers) heart.Evaluate(m.Station.Metres, m.Side);
            lock (gate)
            {
                token.ThrowIfCancellationRequested();
                Require(newest == nextRevision, d.Id, Problem.StaleRevision);
                return current = new PreparedTrack(nextRevision, d, settings, rails);
            }
        });
}
