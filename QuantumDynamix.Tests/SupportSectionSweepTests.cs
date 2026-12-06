using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Supports;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class SupportSectionSweepTests
{
    [TestMethod]
    public void TaperedBoxHasExpectedWindingAndFiniteContinuousBounds()
    {
        var result = SupportSectionSweep.Build(default, new(4, 0, 0), Vector3d.UnitZ,
            TrackProfiles.Box(2, 2), 1, 0.5, new(1e-3));
        Assert.AreEqual(GeometryStop.Complete, result.Stop);
        TriangleMesh3d mesh = result.Mesh!;
        Assert.AreEqual(8, mesh.Vertices.Count);
        Assert.AreEqual(8, mesh.Triangles.Count);
        Assert.AreEqual(8, mesh.Validate().BoundaryEdges);
        AxisAlignedBox3d bounds = result.ConservativeBounds!.Value;
        Assert.IsTrue(bounds.Contains(new(0, -1, -1)));
        Assert.IsTrue(bounds.Contains(new(4, 0.5, 0.5)));
        Assert.AreEqual(-1, bounds.Minimum.Y, 1e-12);
        Assert.AreEqual(1, bounds.Maximum.Y, 1e-12);
        MeshTriangle first = mesh.Triangles[0];
        Vector3d a = mesh.Vertices[first.A].Position, b = mesh.Vertices[first.B].Position, c = mesh.Vertices[first.C].Position;
        Assert.IsTrue(Vector3d.Cross(b - a, c - a).Y > 0);
    }

    [TestMethod]
    public void FoundationOffsetIsAppliedToTerrainInWorldZ()
    {
        RailGeometry rails = RailTestFixtures.Straight(RailTestFixtures.Rail("rail", default, 10));
        SupportMemberSample member = SupportMemberGeometry.EvaluateFromTerrain(rails, "rail", "positive", 5,
            4, 2, -0.5, (x, y) => x - 2 * y - 3);
        Assert.AreEqual(new Vector3d(4, 2, -3.5), member.FoundationPoint);
        TestMath.Near(new Vector3d(5, 0.1, 0), member.RailAttachmentPoint, 1e-10);
    }
}
