using System;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text.Json;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;

namespace QuantumDynamix.Tests.LevelCReference;

[TestClass]
public sealed class FrozenEntrancePoseTests
{
    [DataRow(false)]
    [DataRow(true)]
    [TestMethod]
    public void CapturePoseFromStartStateAndBindToFrozenEquations(bool eccentric)
    {
        const double step = 0.001, friction = 0.20;
        var (system, state) = BetaContactEntranceTests.Entrance(eccentric);
        var settings = new ContactSolverSettings(0.02, 0.1, 1e-5, 1e-5, geometry: new(positionTolerance: 1e-10));
        var loads = system.Dynamics.Bodies.Select(body => new RigidBodyLoads(new(0, 0, -9.81 * body.Mass), default)).ToArray();
        var frozen = ContactMultibodyIntegrator.AssembleFrozenImpulse(system, state, 0, step, (_, _) => loads, settings);
        Assert.AreEqual(123, frozen.Equalities);
        Assert.AreEqual(24, frozen.Contacts.Count);

        // Bind the independently captured poses to bitwise-identical original equations.
        using var stream = new MemoryStream();
        using var writer = new BinaryWriter(stream);
        writer.Write(step);
        writer.Write(friction);
        writer.Write(frozen.Equalities);
        foreach (var body in system.Dynamics.Bodies)
        {
            var m = body.BodyInertia;
            foreach (double value in new[] { body.Mass, m.M11, m.M12, m.M13, m.M21, m.M22, m.M23, m.M31, m.M32, m.M33 })
            { writer.Write(value); }
        }
        foreach (double value in frozen.Free.Concat(frozen.Lower).Concat(frozen.Rows.Cast<double>()).Concat(frozen.Tangents.Cast<double>()))
        { writer.Write(value); }

        string digest = Convert.ToHexString(SHA256.HashData(stream.ToArray())).ToLowerInvariant();
        // These hashes identify the M4.S.1 geometry revision. Archived B2 inputs
        // have separate hashes and are replayed directly from their captures.
        Assert.AreEqual(eccentric
            ? "91cb468405dbbc96191b00a44da38c4bb2f58d4c5b8997c4c700ad524e424f34"
            : "f4cd45eebc6fd8221f36cdfe318b34dab9e87047a350e3e95191cc5ef4de754a", digest);
        // The existing entrance check uses this rail-center datum for both payloads.
        var datum = new Vector3d(state.Bodies[0].Pose.Position.X, 0, 0);
        var report = new
        {
            EquationSha256 = digest,
            WorldMomentDatum = Coordinates(datum),
            Bodies = state.Bodies.Select(body => new
            {
                Position = Coordinates(body.Pose.Position),
                OrientationWxyz = new[] { body.Pose.Orientation.W, body.Pose.Orientation.X, body.Pose.Orientation.Y, body.Pose.Orientation.Z }
            }),
            Contacts = frozen.Contacts.Select(contact => new
            {
                contact.WheelId, contact.PatchId, contact.BodyIndex, WheelPoint = Coordinates(contact.WheelPoint)
            })
        };

        string? directory = Environment.GetEnvironmentVariable("QD_B2_POSE_DIRECTORY");
        if (directory is null) { return; }
        Directory.CreateDirectory(directory);
        string path = Path.Combine(directory, eccentric ? "eccentric-pose.json" : "symmetric-pose.json");
        using var output = new FileStream(path, FileMode.CreateNew, FileAccess.Write);
        JsonSerializer.Serialize(output, report, new JsonSerializerOptions { WriteIndented = true, NewLine = "\n" });

        static double[] Coordinates(Vector3d value) => [value.X, value.Y, value.Z];
    }
}
