using System;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class TrackMeshSessionTests
{
    private static readonly TrackMeshSettings Settings = new(new(0.01), 1, 0.02);
    private static readonly TrackGeometryRegion[] Regions = [new("a", 0, 5), new("b", 5, 10)];

    [TestMethod]
    public void SweepsPhysicalRailsAndSpineAndPlacesTiesOnOneGlobalLattice()
    {
        var track = Track();
        var rail = new TrackSweepComponent("left", "L");
        var spine = new TrackSweepComponent("spine", profile: TrackProfiles.Box(0.4, 0.6));
        var tie = new TrackRepeatedComponent("ties", Tie(), 2, localOffset: new(0, 0, -0.5));
        var outcome = new TrackMeshSession().Build(1, track, new([rail, spine], [tie]), Regions, Settings);
        Assert.AreEqual(TrackMeshStatus.Published, outcome.Status, outcome.Diagnostic);
        Assert.IsNotNull(outcome.Snapshot);
        Assert.HasCount(6, outcome.Snapshot.Chunks);
        var left = outcome.Snapshot.Chunks.Where(x => x.Id.Component == "left").ToArray();
        Assert.AreEqual(0, left[0].Mesh!.Bounds!.Value.Minimum.X, 1e-13);
        Assert.AreEqual(5, left[0].Mesh!.Bounds!.Value.Maximum.X, 1e-13);
        Assert.AreEqual(1.1, left[0].Mesh!.Bounds!.Value.Maximum.Y, 1e-13);
        Assert.AreEqual(5, left[1].Mesh!.Bounds!.Value.Minimum.X, 1e-13);
        Assert.IsTrue(left[0].Mesh!.Validate().IsValidOpenMesh);
        Assert.AreEqual(0, left[0].ObservedDeviation, 0.01);
        Assert.IsTrue(left[0].UnresolvedSweepCells.Count > 0);
        CollectionAssert.AreEqual(new double[] { 0, 2, 4, 6, 8, 10 }, outcome.Snapshot.Chunks.SelectMany(x => x.Instances)
            .Select(x => x.StationMetres).ToArray());
        var placement = outcome.Snapshot.Chunks.SelectMany(x => x.Instances).First(x => x.StationMetres == 4);
        TestMath.Near(new(4, 0, -0.5), placement.Placement.TransformPoint(default), 1e-13);
        Assert.AreSame(tie.Mesh, placement.Geometry);
    }

    [TestMethod]
    public void SectionTransitionKeepsRailsAndRepeatedComponentsIndependent()
    {
        var track = Track();
        var spine = new TrackSweepComponent("spine", profile: TrackProfiles.Box(0.4, 0.6),
            endProfile: TrackProfiles.Box(0.8, 0.6), transitionStations: new(3, 7));
        var result = new TrackMeshSession().Build(1, track, new([spine]), Regions, Settings);
        Assert.AreEqual(TrackMeshStatus.Published, result.Status, result.Diagnostic);
        var meshes = result.Snapshot!.Chunks.Select(x => x.Mesh!).ToArray();
        Assert.AreEqual(0.2, meshes[0].Vertices.Where(v => v.Position.X == 0).Max(v => v.Position.Y), 1e-12);
        Assert.AreEqual(0.3, meshes[0].Vertices.Where(v => v.Position.X == 5).Max(v => v.Position.Y), 1e-12);
        Assert.AreEqual(0.4, meshes[1].Vertices.Where(v => v.Position.X == 10).Max(v => v.Position.Y), 1e-12);
    }

    [TestMethod]
    public void PartialRegenerationMatchesFullGenerationAndPreservesPublishedBuffers()
    {
        var track = Track();
        var left = new TrackSweepComponent("left", "L");
        var original = new TrackSweepComponent("spine", profile: TrackProfiles.Box(0.3, 0.4));
        var changed = new TrackSweepComponent("spine", profile: TrackProfiles.Box(0.7, 0.4));
        var session = new TrackMeshSession();
        var first = session.Build(1, track, new([left, original]), Regions, Settings, immutableInputRevision: 10);
        var edited = session.Build(2, track, new([left, changed]), Regions, Settings, immutableInputRevision: 10);
        var full = new TrackMeshSession().Build(2, track, new([left, changed]), Regions, Settings, immutableInputRevision: 10);
        Assert.AreEqual(TrackMeshStatus.Published, edited.Status, edited.Diagnostic);
        Assert.AreEqual(2, edited.ReusedChunks);
        Assert.IsTrue(edited.ReusedFrames > 0);
        Assert.AreSame(first.Snapshot!.Chunks[0], edited.Snapshot!.Chunks[0]);
        for (int i = 0; i < edited.Snapshot.Chunks.Count; i++)
        {
            CollectionAssert.AreEqual(full.Snapshot!.Chunks[i].Mesh!.Vertices.ToArray(), edited.Snapshot.Chunks[i].Mesh!.Vertices.ToArray());
            CollectionAssert.AreEqual(full.Snapshot.Chunks[i].Mesh!.Triangles.ToArray(), edited.Snapshot.Chunks[i].Mesh!.Triangles.ToArray());
        }
        Assert.AreEqual(0.15, first.Snapshot.Chunks[1].Mesh!.Bounds!.Value.Maximum.Y, 1e-13);
        var changedSource = session.Build(3, Track(), new([left, changed]), Regions, Settings, immutableInputRevision: 10);
        Assert.AreEqual(0, changedSource.ReusedChunks);
    }

    [TestMethod]
    public void SupersededAndCancelledBuildsCannotReplaceNewerPublication()
    {
        var track = Track();
        var style = new TrackMeshDefinition([new("spine", profile: TrackProfiles.Box(0.5, 0.6))]);
        var session = new TrackMeshSession();
        bool first = true;
        var blocking = new TrackMeshSettings(new(0.01), 1, 0.02, _ =>
        {
            if (first)
            {
                first = false;
                Assert.AreEqual(TrackMeshStatus.Published, session.Build(2, track, style, Regions, Settings).Status);
            }
            return 1e-12;
        });
        var result = session.Build(1, track, style, Regions, blocking);
        Assert.AreEqual(TrackMeshStatus.Superseded, result.Status);
        Assert.AreEqual(2L, session.Current!.Revision);
        var stopped = session.Build(3, track, style, Regions, Settings, cancellationToken: new CancellationToken(true));
        Assert.AreEqual(TrackMeshStatus.Cancelled, stopped.Status);
        Assert.AreEqual(2L, session.Current!.Revision);
    }

    [TestMethod]
    public void CallerBoundCertifiesStraightRectangularSweepAndBudgetPreservesPrior()
    {
        var track = Track();
        var style = new TrackMeshDefinition([new("spine", profile: TrackProfiles.Box(0.5, 0.6))]);
        var settings = new TrackMeshSettings(new(0.01), 1, 0.02, _ => 1e-12);
        var session = new TrackMeshSession();
        var result = session.Build(1, track, style, Regions, settings);
        Assert.AreEqual(TrackMeshStatus.Published, result.Status, result.Diagnostic);
        Assert.AreEqual(1e-12, result.Snapshot!.Chunks[0].CertifiedDeviationUpperBound);
        Assert.IsEmpty(result.Snapshot.Chunks[0].UnresolvedSweepCells);
        var stopped = session.Build(2, track, style, Regions, settings, budget: new GeometryBudget(1));
        Assert.AreEqual(TrackMeshStatus.WorkLimit, stopped.Status);
        Assert.AreSame(result.Snapshot, stopped.Snapshot);
    }

    private static TriangleMesh3d Tie() => new([new(new Vector3d(0, -1.3, 0)), new(new Vector3d(0, 1.3, 0)),
        new(new Vector3d(0.2, 0, 0))], [new(0, 1, 2)]);

    private static RailGeometry Track() => RailTestFixtures.Straight(
        RailTestFixtures.Rail("L", new(0, 1, 0), 10, new RailCrossSection([TrackProfiles.Circle(0.1)])),
        RailTestFixtures.Rail("R", new(0, -1, 0), 10, new RailCrossSection([TrackProfiles.Circle(0.1)])));
}
