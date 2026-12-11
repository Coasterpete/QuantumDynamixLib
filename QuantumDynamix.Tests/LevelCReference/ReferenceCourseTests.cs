using System;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math;
using Bcl = System.Math;

namespace QuantumDynamix.Tests.LevelCReference;

[TestClass]
public sealed class ReferenceCourseTests
{
    [TestMethod]
    public void RefinesCenterlineAndTransportIndependentlyOfTheSdkTrack()
    {
        var coarse = new ReferenceCourse(24);
        var medium = new ReferenceCourse(48);
        var fine = new ReferenceCourse(192);
        TestMath.Near(new(8, 0, 0), fine.Centerline(8), 1e-13);
        Assert.AreEqual(0, fine.Centerline(28).Z, 1e-11);
        Assert.IsTrue(fine.Centerline(19).Z > 0.10);
        TestMath.Near(new(8 * Bcl.Cos(0.12), 8 * Bcl.Sin(0.12), 0), fine.Centerline(36) - fine.Centerline(28), 1e-12);
        const double probe = 22;
        Vector3d reference = fine.Centerline(probe);
        double coarseError = (coarse.Centerline(probe) - reference).Length;
        double mediumError = (medium.Centerline(probe) - reference).Length;
        Assert.IsTrue(mediumError < coarseError / 8, $"{coarseError:R}, {mediumError:R}");
        var a = coarse.Rail(probe, -1, 0.7);
        var b = medium.Rail(probe, -1, 0.7);
        var c = fine.Rail(probe, -1, 0.7);
        Assert.IsTrue((b.SectionUp - c.SectionUp).Length < (a.SectionUp - c.SectionUp).Length / 8);
        Assert.AreEqual(0, Vector3d.Dot(c.Forward, c.SectionLeft), 1e-13);
        Assert.AreEqual(0, Vector3d.Dot(c.SectionUp, c.SectionLeft), 1e-13);
        var (bounded, radius) = ReferenceCourse.EncloseCenterline(probe, 0.02, 1e-9);
        Assert.IsTrue((bounded - reference).Length < radius);
    }

    [TestMethod]
    [DataRow(12.0, 0.0, 13.0, 11.0, 25.0)]
    [DataRow(24.0, 11.0, 25.0, 23.0, 36.0)]
    public void OverlappingAxialChartsFindTheSameCircularRailWitness(double station, double aStart, double aEnd,
        double bStart, double bEnd)
    {
        var course = new ReferenceCourse(144);
        var rail = course.Rail(station, 1, Bcl.PI / 2);
        var wheel = new ReferenceWheel(rail.Position + 0.182 * rail.SectionUp, rail.SectionLeft, 0.180, 0.024, 0.1);
        var first = new ReferenceChart(1, "running", aStart, aEnd, Bcl.PI / 2 - 0.3, Bcl.PI / 2 + 0.3);
        var second = first with { Start = bStart, End = bEnd };
        var a = ReferenceChartSearch.Find(course, first, wheel);
        var b = ReferenceChartSearch.Find(course, second, wheel);
        Assert.AreEqual(ReferenceChartStatus.InteriorCandidate, a.Status);
        Assert.AreEqual(ReferenceChartStatus.InteriorCandidate, b.Status);
        Assert.IsTrue(ReferenceChartSearch.SameWitness(a.Witness!.Value, b.Witness!.Value, 1e-5));
        Assert.AreEqual(station, a.Witness.Value.Station, 1e-5);
        Assert.AreEqual(0.002, a.Witness.Value.Gap, 1e-9);
        Assert.IsFalse(ReferenceChartSearch.SameWitness(a.Witness.Value, b.Witness.Value with { MaterialBranch = "other" }, 1e-5));
        Assert.IsFalse(ReferenceChartSearch.ExcludedOverInterval(first, wheel, 0.003, 1e-9));
        var distant = first with { Start = 1, End = 2 };
        Assert.IsTrue(ReferenceChartSearch.ExcludedOverInterval(distant, wheel, 0.003, 1e-9));
        Assert.IsFalse(ReferenceChartSearch.ExcludedOverInterval(distant, wheel, 0.003, null));
        var coverage = ReferenceChartSearch.ScreenCharts(course, [first, second, distant], wheel, 0.003, 1e-9);
        Assert.AreEqual(1, coverage.Candidates.Length);
        CollectionAssert.AreEqual(new[] { first, second }, coverage.Unresolved);
        Assert.AreEqual(1, coverage.ExcludedCount);
        Assert.AreEqual(station == 12 ? 1 : 2, ReferenceChartSearch.OwnerAt(station));
        Assert.AreEqual(coverage.Candidates[0].MaterialBranch, ReferenceChartSearch.Find(course, second, wheel).Witness!.Value.MaterialBranch);
    }

    [TestMethod]
    public void TrimmedChartBoundaryDoesNotEstablishSeparation()
    {
        var course = new ReferenceCourse(36);
        var wheel = new ReferenceWheel(new(5, 0.6, 0.26), Vector3d.UnitY, 0.18, 0.024, 0.1);
        var chart = new ReferenceChart(1, "running", 5, 5.5, Bcl.PI / 2 - 0.3, Bcl.PI / 2 + 0.3);
        Assert.IsFalse(ReferenceChartSearch.ExcludedOverInterval(chart, wheel, 0.005, 1e-9));
        Assert.AreEqual(ReferenceChartStatus.Unresolved, ReferenceChartSearch.Find(course, chart, wheel).Status);
    }

    [TestMethod]
    public void MaterialSubdivisionExcludesSeparatedSectionWithoutHidingPossibleContact()
    {
        var course = new ReferenceCourse(36);
        var wheel = new ReferenceWheel(new(6, 0.6, 0.26), Vector3d.UnitY, 0.18, 0.024, 0.1);
        var underside = new ReferenceChart(1, "upstop", 5.75, 6.25, -Bcl.PI / 2 - 0.2, -Bcl.PI / 2 + 0.2);
        var top = underside with { MaterialBranch = "running", MinimumAngle = Bcl.PI / 2 - 0.2, MaximumAngle = Bcl.PI / 2 + 0.2 };
        Assert.IsFalse(ReferenceChartSearch.ExcludedOverInterval(underside, wheel, 0.005, 1e-9));
        Assert.IsTrue(ReferenceChartSearch.ExcludedByMaterialSubdivision(course, underside, wheel, 0.005, 1e-9, 64));
        Assert.IsFalse(ReferenceChartSearch.ExcludedByMaterialSubdivision(course, top, wheel, 0.005, 1e-9, 64));
        Assert.IsFalse(ReferenceChartSearch.ExcludedByMaterialSubdivision(course, underside, wheel, 0.005, null, 64));
        Assert.IsFalse(ReferenceChartSearch.ExcludedByMaterialSubdivision(course, underside, wheel, 0.005, 1e-9, 1));
    }
}
