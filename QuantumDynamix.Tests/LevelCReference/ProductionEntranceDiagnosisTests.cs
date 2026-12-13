using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;
using Bcl = System.Math;

namespace QuantumDynamix.Tests.LevelCReference;

[TestClass]
public sealed class ProductionEntranceDiagnosisTests
{
    public TestContext TestContext { get; set; } = null!;

    [DataRow(false)]
    [DataRow(true)]
    [TestMethod]
    public void CompareIndependentSolverOnOriginalProductionRows(bool eccentric)
    {
        const double step = 0.001, mu = 0.20;
        var (system, state) = BetaContactEntranceTests.Entrance(eccentric);
        var settings = new ContactSolverSettings(0.02, 0.1, 1e-5, 1e-5, geometry: new(positionTolerance: 1e-10));
        RigidBodyLoads[] gravity = system.Dynamics.Bodies.Select(body => new RigidBodyLoads(new(0, 0, -9.81 * body.Mass), default)).ToArray();
        long timer = System.Diagnostics.Stopwatch.GetTimestamp(), memory = GC.GetAllocatedBytesForCurrentThread();
        _ = WheelRailContactGeometry.Query(system, state, settings.Geometry);
        TestContext.WriteLine($"Geometry {System.Diagnostics.Stopwatch.GetElapsedTime(timer).TotalMilliseconds:F3} ms {GC.GetAllocatedBytesForCurrentThread()-memory} bytes");
        timer = System.Diagnostics.Stopwatch.GetTimestamp();
        memory = GC.GetAllocatedBytesForCurrentThread();
        var frozen = ContactMultibodyIntegrator.AssembleFrozenImpulse(system, state, 0, step, (_, _) => gravity, settings);

        TestContext.WriteLine($"Assembly including geometry and normal solve {System.Diagnostics.Stopwatch.GetElapsedTime(timer).TotalMilliseconds:F3} ms {GC.GetAllocatedBytesForCurrentThread()-memory} bytes");
        if (Environment.GetEnvironmentVariable("QD_B2_ARCHIVE") is { } archive)
        { ReplayArchive(archive, eccentric, system.Dynamics, settings); }

        var scaling = new ReferenceEntranceMass(system.Dynamics, state);
        double[] free = scaling.ScaleRawVelocity(frozen.Free);
        ReferenceBilateral[] bilateral = Enumerable.Range(0, frozen.Equalities)
            .Select(i => new ReferenceBilateral(scaling.ScaleRawRow(frozen.Rows, i), frozen.Lower[i])).ToArray();
        ReferenceContact[] contacts = Enumerable.Range(0, frozen.Contacts.Count)
            .Select(i => new ReferenceContact(scaling.ScaleRawRow(frozen.Rows, frozen.Equalities + i),
                scaling.ScaleRawRow(frozen.Tangents, 2 * i), scaling.ScaleRawRow(frozen.Tangents, 2 * i + 1),
                frozen.Lower[frozen.Equalities + i], mu)).ToArray();
        var approximate = ReferenceCoulomb.Solve(free, bilateral, contacts, tolerance: 1e-11);
        Assert.AreEqual(ReferenceSolveStatus.CandidateVerified, approximate.Status, $"{approximate.ProjectionResidual:R}, {approximate.PhysicalResidual:R}");
        Assert.AreEqual(123, approximate.BilateralRank);
        Assert.AreEqual(16.79472, contacts.Select((_, i) => approximate.Impulses![3 * i]).Sum(), 1e-8);

        var bBasis = new ReferenceOrthogonalBasis(bilateral.Select(item => item.Row).ToArray());
        var running = frozen.Contacts.Select((item, i) => (item, i)).Where(item => item.item.WheelId.EndsWith("running", StringComparison.Ordinal)).ToArray();
        var nBasis = new ReferenceOrthogonalBasis(running.Select(item => bBasis.Perpendicular(contacts[item.i].Normal)).ToArray());
        var idealBilateral = ReferenceCoulombTests.Bilaterals(system.Dynamics, state, scaling);
        var wheelDefinitions = system.Wheels.ToDictionary(wheel => wheel.Id, StringComparer.Ordinal);
        var idealContacts = frozen.Contacts.Select(item =>
        {
            bool supports = item.WheelId.EndsWith("running", StringComparison.Ordinal);
            bool guides = item.WheelId.EndsWith("guide", StringComparison.Ordinal);
            RigidBodyState wheel = state.Bodies[item.BodyIndex];
            Vector3d n = supports ? Vector3d.UnitZ : guides ? Bcl.Sign(wheel.Pose.Position.Y) * Vector3d.UnitY : -Vector3d.UnitZ;
            Vector3d local = wheel.Pose.InverseTransformDirection(-wheelDefinitions[item.WheelId].Tread.Radius * n);
            return new ReferenceContact(scaling.PointRow(item.BodyIndex, local, n),
                scaling.PointRow(item.BodyIndex, local, Vector3d.UnitX),
                scaling.PointRow(item.BodyIndex, local, Vector3d.Cross(n, Vector3d.UnitX)),
                -(supports ? 0 : guides ? 0.002 : 0.003) / step, mu);
        }).ToArray();
        double normalDifference = idealContacts.Select((item, i) => MaximumDifference(item.Normal, contacts[i].Normal)).Max();
        double tangentPlaneDifference = idealContacts.Select((item, i) =>
        {
            var basis = new ReferenceOrthogonalBasis([contacts[i].Tangent1, contacts[i].Tangent2]);
            return Bcl.Max(ReferenceOrthogonalBasis.Norm(basis.Perpendicular(item.Tangent1)),
                ReferenceOrthogonalBasis.Norm(basis.Perpendicular(item.Tangent2)));
        }).Max();
        double targetDifference = idealContacts.Select((item, i) => Bcl.Abs(item.MinimumNormalSpeed - contacts[i].MinimumNormalSpeed)).Max();
        TestContext.WriteLine($"eccentric={eccentric}, scaled bilateral rank={bBasis.Rank}, running normal rank={nBasis.Rank}, candidate pivot={frozen.Candidate.MinimumPivot:R}, physical residual={approximate.PhysicalResidual:R}");
        TestContext.WriteLine($"bilateral selected pivot spread={bBasis.PivotLengths.Max() / bBasis.PivotLengths.Min():R}, normal selected pivot spread={nBasis.PivotLengths.Max() / nBasis.PivotLengths.Min():R}");
        TestContext.WriteLine($"independent versus production scaled free velocity max difference={MaximumDifference(free, scaling.Velocity(new(0, 0, -9.81 * step))):R}");
        TestContext.WriteLine($"ideal/production (unmatched row order/sign) bilateral scaled row span defect={idealBilateral.Max(row => ReferenceOrthogonalBasis.Norm(bBasis.Perpendicular(row.Row))):R}, largest production target={bilateral.Max(row => Bcl.Abs(row.TargetSpeed)):R}");
        TestContext.WriteLine($"ideal/production mass-scaled contact normal maximum component difference={normalDifference:R}, tangent span defect={tangentPlaneDifference:R}, normal target difference={targetDifference:R}");
        Assert.AreEqual(5, nBasis.Rank); // The articulation ties one vertical pin velocity between the two cars.

        string? directory = Environment.GetEnvironmentVariable("QD_FROZEN_DIAGNOSTIC_DIRECTORY");
        if (directory is null) { return; }

        // Only the opt-in qualification run captures exact failed-witness fractions and raw matrices.
        ExactNormalWitness[]? normal = null, sticking = null;
        var verifier = new ExactCoulombCertificate(15_000_000);
        _ = verifier.Verify(system.Dynamics, frozen.Free, frozen.Rows, frozen.Tangents, frozen.Equalities,
            frozen.Lower, frozen.Candidate.Multipliers, mu, settings, inspect: result => normal = result);
        string? firstDiagnostic = verifier.Diagnostic;
        if (verifier.MayTrySticking)
        {
            _ = verifier.Verify(system.Dynamics, frozen.Free, frozen.Rows, frozen.Tangents, frozen.Equalities,
                frozen.Lower, frozen.Candidate.Multipliers, mu, settings, trySticking: true, inspect: result => sticking = result);
        }
        var regimes = new List<string>();
        long clock = System.Diagnostics.Stopwatch.GetTimestamp(), allocated = GC.GetAllocatedBytesForCurrentThread();
        int previous = 0;
        void Measure(string phase, int work)
        {
            double ms = System.Diagnostics.Stopwatch.GetElapsedTime(clock).TotalMilliseconds;
            long bytes = GC.GetAllocatedBytesForCurrentThread() - allocated;
            TestContext.WriteLine($"{phase}: {ms:F3} ms, {bytes} bytes, {work - previous} units");
            previous = work;
            clock = System.Diagnostics.Stopwatch.GetTimestamp();
            allocated = GC.GetAllocatedBytesForCurrentThread();
        }
        var recovery = new ExactCoulombCertificate(5_000_000) { Measure = Measure };
        var recovered = recovery.Recover(system.Dynamics, frozen.Free, frozen.Rows, frozen.Tangents, frozen.Equalities,
            frozen.Lower, frozen.Candidate.Multipliers, mu, settings, regimes.Add, frozen.Candidate.Values);
        Assert.IsTrue(recovered.HasValue, recovery.Diagnostic);
        Assert.IsNotNull(recovered.Value.Resultant);
        Directory.CreateDirectory(directory);
        var report = new
        {
            Eccentric = eccentric, Step = step, Friction = mu,
            VelocityColumns = "Per body world linear XYZ, then body-local angular XYZ",
            MassBlocks = system.Dynamics.Bodies.Select(body => new
            {
                LinearDiagonal = body.Mass, Angular = new[]
                {
                    new[] { body.BodyInertia.M11, body.BodyInertia.M12, body.BodyInertia.M13 },
                    new[] { body.BodyInertia.M21, body.BodyInertia.M22, body.BodyInertia.M23 },
                    new[] { body.BodyInertia.M31, body.BodyInertia.M32, body.BodyInertia.M33 }
                }
            }),
            frozen.Equalities, frozen.Free, frozen.Lower, Rows = Jagged(frozen.Rows), Tangents = Jagged(frozen.Tangents),
            NumericVelocity = frozen.Candidate.Values, NumericRowImpulses = frozen.Candidate.Multipliers,
            NumericPivot = frozen.Candidate.MinimumPivot, BilateralPivots = bBasis.PivotLengths, RunningPivots = nBasis.PivotLengths,
            IndependentVelocityMassScaled = approximate.Velocity, IndependentImpulses = approximate.Impulses,
            approximate.PhysicalResidual, IdealFreeVelocityMassScaled = scaling.Velocity(new(0, 0, -9.81 * step)),
            IdealBilateral = idealBilateral, IdealContacts = idealContacts, NormalDifference = normalDifference,
            TangentPlaneDifference = tangentPlaneDifference, TargetDifference = targetDifference,
            FirstDiagnostic = firstDiagnostic, SecondDiagnostic = verifier.Diagnostic, verifier.WorkUsed,
            RecoveryRegimes = regimes, RecoveryWork = recovery.WorkUsed, RecoveryProof = recovered, RecoveryDiagnostic = recovery.Diagnostic,
            Contacts = frozen.Contacts.Select((contact, i) => new
            {
                contact.WheelId, contact.PatchId, contact.Gap,
                ApproximateSlack = ReferenceOrthogonalBasis.Dot(contacts[i].Normal, approximate.Velocity!) - contacts[i].MinimumNormalSpeed,
                NormalOnly = normal?[i], Sticking = sticking?[i]
            })
        };
        string path = Path.Combine(directory, eccentric ? "eccentric.json" : "symmetric.json");
        File.WriteAllText(path, JsonSerializer.Serialize(report, new JsonSerializerOptions { WriteIndented = true }));

        static double[][] Jagged(double[,] matrix) => Enumerable.Range(0, matrix.GetLength(0))
            .Select(i => Enumerable.Range(0, matrix.GetLength(1)).Select(j => matrix[i, j]).ToArray()).ToArray();
        static double MaximumDifference(double[] a, double[] b) => a.Zip(b, (left, right) => Bcl.Abs(left - right)).Max();
    }

    private void ReplayArchive(string directory, bool eccentric, MultibodySystem dynamics, ContactSolverSettings settings)
    {
        byte[] bytes = File.ReadAllBytes(Path.Combine(directory, eccentric ? "eccentric.json" : "symmetric.json"));
        Assert.AreEqual(eccentric
            ? "DF585B8B5492B577F449E05320FD794A441CAD4D22AE1F90A68C36EFFEFBFB55"
            : "0014143CE1026AE909BE6E241F2860D74BAF1DD8B03B9C0AF4061B789D8B9A3B",
            Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(bytes)));
        using var document = JsonDocument.Parse(bytes);
        var data = document.RootElement;
        double[] Vector(string key) => data.GetProperty(key).Deserialize<double[]>()!;
        static double[,] Matrix(JsonElement element)
        {
            double[][] values = element.Deserialize<double[][]>()!;
            var result = new double[values.Length, values[0].Length];
            for (int i = 0; i < values.Length; i++)
            for (int j = 0; j < values[i].Length; j++) { result[i, j] = values[i][j]; }
            return result;
        }
        var blocks = data.GetProperty("MassBlocks");
        Assert.AreEqual(dynamics.Bodies.Count, blocks.GetArrayLength());
        for (int i = 0; i < dynamics.Bodies.Count; i++)
        {
            var m = dynamics.Bodies[i];
            Assert.AreEqual(m.Mass, blocks[i].GetProperty("LinearDiagonal").GetDouble());
            double[,] a = Matrix(blocks[i].GetProperty("Angular"));
            Assert.AreEqual(m.BodyInertia, new Matrix3x3d(a[0,0], a[0,1], a[0,2], a[1,0], a[1,1], a[1,2], a[2,0], a[2,1], a[2,2]));
        }
        var verifier = new ExactCoulombCertificate(5_000_000);
        var proof = verifier.Recover(dynamics, Vector("Free"), Matrix(data.GetProperty("Rows")),
            Matrix(data.GetProperty("Tangents")), data.GetProperty("Equalities").GetInt32(), Vector("Lower"),
            Vector("NumericRowImpulses"), data.GetProperty("Friction").GetDouble(), settings,
            approximateVelocity: Vector("NumericVelocity"));
        Assert.IsTrue(proof.HasValue, verifier.Diagnostic);
        var value = proof.Value;
        Assert.IsFalse(value.Unique);
        Assert.AreEqual(CoulombReactionEvidence.Unresolved, value.Reactions);
        Assert.IsTrue(2 * value.ResultantUncertainty <= settings.ImpulseTolerance);
        TestMath.Near(new(0, 0, 16.79472), value.Resultant!.Value, 1e-7);
        TestContext.WriteLine($"Archive eccentric={eccentric} work={verifier.WorkUsed} radii={value.LinearDeviation:R} {value.AngularDeviation:R} {value.ResultantUncertainty:R}");
    }
}
