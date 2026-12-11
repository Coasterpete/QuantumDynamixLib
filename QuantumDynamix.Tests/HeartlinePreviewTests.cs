using System;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.FVD;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;
using static QuantumDynamix.Tests.HeartlineReconstructionFixtures;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class HeartlinePreviewTests
{
    [TestMethod]
    public void PublicWindowReportsCoverageSidesWithoutExposingCheckpoints()
    {
        var request = Request([Targets(0, 10, 0)], Distance(0, 10, 20));
        var session = new FvdPreviewSession();
        var publication = session.Submit(new(0, request, Settings(), new(0, 10), 1_000_000));

        Assert.AreSame(publication, session.Current);
        Assert.AreEqual(FvdPreviewStatus.Complete, publication.Status);
        Assert.AreEqual(new FvdPreviewCoverage(new(0, 10), false, false), publication.Coverage!.Value);
        Assert.AreEqual(FvdPreviewQueryStatus.SideUnavailable, publication.TryEvaluate(0, EvaluationSide.Left, out _));
        Assert.AreEqual(FvdPreviewQueryStatus.SideUnavailable, publication.TryEvaluate(10, EvaluationSide.Right, out _));
        Assert.AreEqual(FvdPreviewQueryStatus.OutsideCoverage, publication.TryEvaluate(11, EvaluationSide.Automatic, out _));
        Assert.AreEqual(FvdPreviewQueryStatus.InvalidInput, publication.TryEvaluate(double.NaN, EvaluationSide.Automatic, out _));
        Assert.AreEqual(FvdPreviewQueryStatus.Sampled, publication.TryEvaluate(10, EvaluationSide.Automatic, out var end));
        Assert.AreEqual(10, end.StationMetres);
        Assert.AreEqual(0.5, end.Motion.ElapsedSeconds, 1e-12);

        var narrow = session.Submit(new(1, request, Settings(), new(2, 6), 1_000_000));
        Assert.AreEqual(new FvdPreviewCoverage(new(2, 6), true, true), narrow.Coverage!.Value);
        Assert.AreEqual(FvdPreviewQueryStatus.Sampled, narrow.TryEvaluate(6, EvaluationSide.Right, out var inner));
        Assert.AreEqual(6, inner.StationMetres);
        Assert.AreEqual(FvdPreviewQueryStatus.OutsideCoverage, narrow.TryEvaluate(7, EvaluationSide.Automatic, out _));

        var invalid = session.Submit(new(2, request, Settings(), new(0, 11), 1_000_000));
        Assert.AreEqual(FvdPreviewStatus.InvalidInput, invalid.Status);
        Assert.AreEqual(FvdPreviewQueryStatus.NoCoverage, invalid.TryEvaluate(0, EvaluationSide.Automatic, out _));
        Assert.AreSame(narrow, session.Current);
        var cancelled = session.Submit(new(3, request, Settings(), new(0, 10), 1_000_000), new(true));
        Assert.AreEqual(FvdPreviewStatus.Cancelled, cancelled.Status);
        Assert.AreSame(narrow, session.Current);
        Assert.AreEqual(FvdPreviewStatus.Superseded,
            session.Submit(new(1, request, Settings(), new(0, 10), 1_000_000)).Status);
    }

    [TestMethod]
    public void ARegionEditKeepsOnlyTheValidatedUpstreamPrefix()
    {
        var settings = Settings(work: 8_000_000);
        var motion = Distance(0, 50, 20);
        var regions = Enumerable.Range(0, 5).Select(i => Bump(10 * i, 10 * i + 10, 1)).ToArray();
        var session = new HeartlinePreviewSession();
        var first = session.Submit(new(0, Request(regions, motion), settings, new(0, 50), 20_000_000, true));
        Assert.AreEqual(PreviewStop.Complete, first.Stop);
        Assert.AreEqual(50, first.Checkpoint!.State.Station);

        regions[3] = Bump(30, 40, 2);
        var next = Request(regions, motion);
        var result = session.Submit(new(1, next, settings, new(15, 50), 20_000_000, true, first.Checkpoint));
        Assert.AreEqual(PreviewStop.Complete, result.Stop);
        Assert.AreEqual(20, result.ReusedThrough);
        Assert.AreEqual(CheckpointRejection.BeyondUnchangedPrefix, result.Rejection);
        Assert.AreSame(result, session.Latest);
        Assert.AreNotEqual(first.Evaluate(49).UnbankedFrame, result.Evaluate(49).UnbankedFrame);
        var full = HeartlineReconstructor.Reconstruct(next, settings);
        foreach (double station in new[] { 15, 20, System.Math.BitDecrement(30), 30, System.Math.BitIncrement(30), 36, 40, 49, 50 })
        {
            Assert.AreEqual(full.Evaluate(station), result.Evaluate(station));
            if (station < 50)
            {
                Assert.AreEqual(full.Evaluate(station, EvaluationSide.Left), result.Evaluate(station, EvaluationSide.Left));
                Assert.AreEqual(full.Evaluate(station, EvaluationSide.Right), result.Evaluate(station, EvaluationSide.Right));
            }
        }
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => result.Evaluate(50, EvaluationSide.Right));

        var warm = session.Submit(new(2, next, settings, new(17, 26), 20_000_000, true));
        Assert.AreEqual(50, warm.ReusedThrough);
        Assert.IsTrue(warm.WorkUsed < result.WorkUsed);
        Assert.AreEqual(full.Evaluate(25.123), warm.Evaluate(25.123));
    }

    [TestMethod]
    public void BankingChangesRewindAndMotionChangesRestart()
    {
        var motion = Distance(0, 40, 20);
        var regions = new[] { Targets(0, 10, 1), Targets(10, 20, 1), Targets(20, 30, 1), Targets(30, 40, 1) };
        var settings = Settings();
        var session = new HeartlinePreviewSession();
        var segments = new IScalarFunction[] { FunctionSegment.Transition(0, 20, 0, 0), FunctionSegment.Transition(20, 40, 0, 0) };
        var first = session.Submit(new(0, Request(regions, motion, new(ProfileDomain.Distance, segments)), settings, new(0, 40), 10_000_000));
        Assert.AreEqual(PreviewStop.Complete, first.Stop);
        segments[1] = FunctionSegment.Transition(20, 40, 0, 0.1);
        var bank = new ScalarTimeline(ProfileDomain.Distance, segments);
        var changed = session.Submit(new(1, Request(regions, motion, bank), settings, new(20, 40), 10_000_000));
        Assert.AreEqual(PreviewStop.Complete, changed.Stop);
        Assert.AreEqual(10, changed.ReusedThrough);
        Assert.AreNotEqual(first.Evaluate(35).BankedFrame, changed.Evaluate(35).BankedFrame);
        var full = HeartlineReconstructor.Reconstruct(Request(regions, motion, bank), settings);
        Assert.AreEqual(full.Evaluate(35), changed.Evaluate(35));
        var newMotion = session.Submit(new(2, Request(regions, Distance(0, 40, 22), bank), settings, new(20, 40), 10_000_000));
        Assert.AreEqual(PreviewStop.Complete, newMotion.Stop);
        Assert.AreEqual(0, newMotion.ReusedThrough);
        Assert.AreEqual(22, newMotion.Evaluate(35).Motion.HeartlineVelocityMetresPerSecond);
    }

    [TestMethod]
    public void AnImplicitDistanceRegionEditResumesAtTheValidatedIncomingSeam()
    {
        var settings = Settings(work: 8_000_000);
        var motion = Distance(0, 50, 20);
        var regions = Enumerable.Range(0, 5).Select(i => Bump(10 * i, 10 * i + 10, 1)).ToArray();
        var session = new HeartlinePreviewSession();
        var prepared = session.Submit(new(0, Request(regions, motion), settings, new(0, 50), 20_000_000, true));
        Assert.AreEqual(PreviewStop.Complete, prepared.Stop);

        regions[3] = Bump(30, 40, 2);
        var next = Request(regions, motion);
        var result = session.Submit(new(1, next, settings, new(30, 40), 20_000_000, true));
        Assert.AreEqual(PreviewStop.Complete, result.Stop);
        Assert.AreEqual(30, result.ReusedThrough);
        var full = HeartlineReconstructor.Reconstruct(next, settings);
        Assert.AreEqual(full.Evaluate(30, EvaluationSide.Left), result.Evaluate(30, EvaluationSide.Left));
        Assert.AreEqual(full.Evaluate(30, EvaluationSide.Right), result.Evaluate(30, EvaluationSide.Right));
        Assert.AreEqual(full.Evaluate(39), result.Evaluate(39));
    }

    [TestMethod]
    public void TimeAuthoredEditUsesResolvedStationAndPropagatesThroughLaterRegions()
    {
        var motion = Time(Constant(ProfileDomain.Time, 0, 4, 0.2), 0, 16);
        double length = motion.Sample(4).HeartlineStationMetres;
        var regions = Enumerable.Range(0, 4).Select(i => TimeBump(i, 1)).ToArray();
        var settings = Settings();
        var session = new HeartlinePreviewSession();
        var initial = session.Submit(new(0, Request(regions, motion), settings, new(0, length), 20_000_000, true));
        Assert.AreEqual(PreviewStop.Complete, initial.Stop);
        regions[2] = TimeBump(2, 1.5);
        var request = Request(regions, motion);
        // Equivalent independently allocated settings are safe to reuse.
        var edited = session.Submit(new(1, request, Settings(), new(33, length), 20_000_000, true));
        Assert.AreEqual(PreviewStop.Complete, edited.Stop);
        Assert.AreEqual(motion.Sample(1).HeartlineStationMetres, edited.ReusedThrough);
        var full = HeartlineReconstructor.Reconstruct(request, settings);
        Assert.AreEqual(full.Evaluate(60), edited.Evaluate(60));
        Assert.AreNotEqual(initial.Evaluate(60).UnbankedFrame, edited.Evaluate(60).UnbankedFrame);

        static Region TimeBump(int start, double magnitude) => Targets(
            Function(ProfileDomain.Time, start, start + 1, t =>
            {
                double s = System.Math.Sin(System.Math.PI * (t - start));
                return new(magnitude * s * s, derivativeOrder: 0);
            }),
            Constant(ProfileDomain.Time, start, start + 1, 0));
    }

    [DataRow(0.0)]
    [DataRow(0.2)]
    [TestMethod]
    public void PublicBuiltInTimeEditReusesTheExactMappedIncomingSeam(double acceleration)
    {
        var motion = Time(Constant(ProfileDomain.Time, 0, 4, acceleration), 0, 16);
        double length = motion.Sample(4).HeartlineStationMetres;
        double seam = motion.Sample(2).HeartlineStationMetres;
        var settings = Settings();
        var regions = Enumerable.Range(0, 4).Select(i => TimePolynomial(i, 0.5)).ToArray();
        var session = new FvdPreviewSession();
        var before = session.Submit(new(0, Request(regions, motion), settings, new(0, length), 20_000_000));
        Assert.AreEqual(FvdPreviewStatus.Complete, before.Status);
        regions[2] = TimePolynomial(2, 1);
        var revised = Request(regions, motion);
        var edited = session.Submit(new(1, revised, settings, new(seam, length), 20_000_000));
        var cold = new FvdPreviewSession().Submit(new(1, revised, settings, new(seam, length), 20_000_000));
        Assert.AreEqual(FvdPreviewStatus.Complete, edited.Status);
        Assert.AreEqual(FvdPreviewStatus.Complete, cold.Status);
        Assert.AreEqual(seam, edited.ReusedThroughMetres);
        Assert.IsTrue(edited.WorkUsed < cold.WorkUsed);
        Assert.AreEqual(FvdPreviewQueryStatus.Sampled, cold.TryEvaluate(seam, EvaluationSide.Left, out var incoming));
        Assert.AreEqual(FvdPreviewQueryStatus.Sampled, edited.TryEvaluate(seam, EvaluationSide.Left, out var reused));
        Assert.AreEqual(incoming, reused);
        for (int i = 0; i <= 400; i++)
        {
            double station = i == 400 ? length : seam + (length - seam) * i / 400;
            Assert.AreEqual(FvdPreviewQueryStatus.Sampled, cold.TryEvaluate(station, EvaluationSide.Automatic, out var reference));
            Assert.AreEqual(FvdPreviewQueryStatus.Sampled, edited.TryEvaluate(station, EvaluationSide.Automatic, out var sample));
            Assert.AreEqual(reference, sample);
        }

        static Region TimePolynomial(int start, double magnitude) => Targets(
            new ScalarTimeline(ProfileDomain.Time, [ScalarFunctions.Compose(
                ScalarFunctions.Polynomial(0, 1, [0, 0, magnitude, -2 * magnitude, magnitude]),
                ScalarFunctions.Polynomial(start, start + 1, [0, 1]))]),
            new ScalarTimeline(ProfileDomain.Time, [ScalarFunctions.Constant(start, start + 1, 0)]));
    }

    [TestMethod]
    public void AFailedNumericalRevisionCannotReplacePriorCoverage()
    {
        var motion = Distance(0, 10, 20);
        var settings = Settings();
        var session = new HeartlinePreviewSession();
        var initial = session.Submit(new(0, Request([Targets(0, 10, 0)], motion), settings, new(0, 10), 1_000_000));
        Region bad = Targets(Function(ProfileDomain.Distance, 0, 10, _ => throw new ArithmeticException()),
            Constant(ProfileDomain.Distance, 0, 10, 0));
        var failed = session.Submit(new(1, Request([bad], motion), settings, new(0, 10), 1_000_000, true));
        Assert.AreEqual(PreviewStop.NumericalFailure, failed.Stop);
        Assert.AreEqual(HeartlineFailureCode.EvaluationFailed, failed.Failure!.Code);
        Assert.IsNull(failed.Coverage);
        Assert.AreSame(initial, session.Latest);
    }

    [TestMethod]
    public void ExhaustedWorkReportsOnlyAcceptedCoverageAndRejectsForeignCheckpoints()
    {
        var motion = Distance(0, 30, 20);
        var request = Request([Targets(0, 10, 0), Targets(10, 20, 0), Targets(20, 30, 0)], motion);
        var settings = Settings();
        var original = new HeartlinePreviewSession().Submit(new(0, request, settings, new(0, 30), 10_000_000));
        Assert.AreEqual(PreviewStop.Complete, original.Stop);
        var session = new HeartlinePreviewSession();
        int limit = original.WorkUsed / 2;
        var partial = session.Submit(new(0, request, settings, new(0, 30), limit, checkpoint: original.Checkpoint));
        Assert.AreEqual(PreviewStop.BudgetExhausted, partial.Stop);
        Assert.AreEqual(CheckpointRejection.ForeignSession, partial.Rejection);
        Assert.AreEqual(limit, partial.WorkUsed);
        Assert.IsTrue(partial.Coverage!.Value.Interval.End is > 0 and < 30);
        Assert.AreEqual(false, partial.Coverage.Value.RightAtEnd);
        double end = partial.Coverage.Value.Interval.End;
        Assert.AreEqual(original.Evaluate(end).UnbankedFrame, partial.Evaluate(end).UnbankedFrame);
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => partial.Evaluate(System.Math.BitIncrement(end)));

        var none = session.Submit(new(1, request, settings, new(20, 30), 1));
        Assert.AreEqual(PreviewStop.BudgetExhausted, none.Stop);
        Assert.IsNull(none.Coverage);
        Assert.AreSame(partial, session.Latest);
    }

    [TestMethod]
    public void CancellationInterruptsNestedMotionIntegrationWithoutPublication()
    {
        using var cancellation = new CancellationTokenSource();
        bool duringPreview = false;
        var profile = MotionProfile(Function(ProfileDomain.Distance, 0, 10, s =>
        {
            if (duringPreview && s > 0 && s < 10) { cancellation.Cancel(); }
            return new(0.1);
        }));
        var motion = profile.IntegrateDistance(12, new(1e-9, 1e-9, 32, 100_000), (_, _, _) => new(0.1, 0.1));
        duringPreview = true;
        var session = new HeartlinePreviewSession();
        var request = Request([Targets(0, 10, 0)], motion);
        var result = session.Submit(new(0, request, Settings(), new(0, 10), 5_000_000, true), cancellation.Token);
        Assert.IsTrue(cancellation.IsCancellationRequested);
        Assert.AreEqual(PreviewStop.Cancelled, result.Stop);
        Assert.IsNull(result.Coverage);
        Assert.IsNull(session.Latest);
    }

    [TestMethod]
    public async Task ANewRevisionSupersedesWorkThatIsAlreadyRunning()
    {
        using var entered = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        var settings = Settings();
        var motion = Distance(0, 10);
        var slow = Targets(Function(ProfileDomain.Distance, 0, 10, s =>
        {
            if (s > 0 && s < 10)
            {
                entered.Set();
                if (!release.Wait(TimeSpan.FromSeconds(10))) { throw new TimeoutException(); }
            }
            return new(0);
        }), Constant(ProfileDomain.Distance, 0, 10, 0));
        var session = new HeartlinePreviewSession();
        var old = Task.Run(() => session.Submit(new(0, Request([slow], motion), settings, new(0, 10), 1_000_000, true)));
        HeartlinePreviewResult newer;
        var request = Request([Targets(0, 10, 0)], motion);
        try
        {
            Assert.IsTrue(entered.Wait(TimeSpan.FromSeconds(10)));
            newer = session.Submit(new(1, request, settings, new(0, 10), 1_000_000));
        }
        finally { release.Set(); }
        Assert.AreEqual(PreviewStop.Complete, newer.Stop);
        Assert.AreEqual(PreviewStop.Superseded, (await old).Stop);
        Assert.AreEqual(PreviewStop.Superseded, session.Submit(new(1, request, settings, new(0, 10), 1_000_000)).Stop);
        Assert.AreSame(newer, session.Latest);
    }

    [TestMethod]
    public void ACallbackSnapshotRequiresAnExplicitImmutableCaptureContract()
    {
        var session = new HeartlinePreviewSession();
        var request = Request([Bump(0, 10, 1)], Distance(0, 10));
        var invalid = session.Submit(new(0, request, Settings(), new(0, 10), 1_000_000));
        Assert.AreEqual(PreviewStop.InvalidInput, invalid.Stop);
        Assert.IsNull(session.Latest);
    }

    [TestMethod]
    public void AdaptiveSeedsLeaveTheArcMapAuthoritativeAndUseTheOriginalFallback()
    {
        var curve = SplineCurve3d.Clamped([new(0, 0, 0), new(1, 8, 0), new(2, -5, 0), new(3, 8, 1), new(4, 0, 0), new(5, 0, 0)],
            5, [1, 0.2, 2, 0.3, 1.5, 1]);
        var tolerance = new QuadratureSettings(1e-9, 0);
        var reference = new ArcLengthMap(curve, tolerance);
        var experimental = new ArcLengthMap(curve, tolerance, true);
        Assert.AreEqual(reference.Integration, experimental.Integration);
        Assert.IsTrue(reference.Integration.Subintervals > 1);
        CollectionAssert.AreEqual(reference.Nodes.ToArray(), experimental.Nodes.ToArray());
        int seeded = 0;
        for (int i = 1; i < 200; i++)
        {
            double station = reference.Length * i / 200;
            ArcLengthInversion answer = experimental.InvertSeeded(station, out bool used);
            if (used) { seeded++; }
            Assert.IsTrue(System.Math.Abs(answer.StationResidual) + answer.EstimatedLengthError <= tolerance.AbsoluteTolerance);
            Assert.AreEqual(reference.StationAt(answer.Parameter), experimental.StationAt(answer.Parameter));
            Assert.AreEqual(station, reference.StationAt(answer.Parameter), tolerance.AbsoluteTolerance);
        }
        Assert.IsGreaterThan(0, seeded);
        Assert.AreEqual(reference.Invert(0), experimental.InvertSeeded(0, out bool atAnchor));
        Assert.IsFalse(atAnchor);
        var noSeeds = new ArcLengthMap(curve, tolerance);
        double query = reference.Length * 0.41;
        Assert.AreEqual(reference.Invert(query), noSeeds.InvertSeeded(query, out bool usedFallback));
        Assert.IsFalse(usedFallback);
        var original = Assert.ThrowsExactly<NumericalConvergenceException>(() => reference.Invert(query, 1));
        var afterFallback = Assert.ThrowsExactly<NumericalConvergenceException>(() => experimental.InvertSeeded(query, out _, 1));
        Assert.AreEqual(original.Message, afterFallback.Message);
    }

    internal static Region Bump(double start, double end, double amplitude) =>
        Targets(Function(ProfileDomain.Distance, start, end, s =>
        {
            double wave = System.Math.Sin(System.Math.PI * ((s - start) / (end - start)));
            return new(amplitude * wave * wave, derivativeOrder: 0);
        }), Constant(ProfileDomain.Distance, start, end, 0));

    internal static HeartlineReconstructionRequest Request(Region[] regions, LongitudinalTrajectory motion,
        ScalarTimeline? bank = null) => new(regions, "lateral", "vertical", motion, RigidPose3d.Identity, bank);
}
