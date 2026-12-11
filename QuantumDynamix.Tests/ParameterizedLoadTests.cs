using System;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Physics;
using QuantumDynamix.Track;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class ParameterizedLoadTests
{
    [TestMethod]
    public void PassengerAggregationRotatesCentroidalInertiaAndShiftsBothCenters()
    {
        var empty = new RigidBodyMassProperties(100, Matrix3x3d.Diagonal(20, 30, 40));
        Vector3d datum = new(100, -20, 5);
        var loaded = FixedPassengerLoads.Combine(empty, datum,
            [new(25, new(datum + new Vector3d(2, 0, 0), Quaterniond.FromAxisAngle(Vector3d.UnitZ, System.Math.PI / 2)),
                Matrix3x3d.Diagonal(2, 3, 4))]);

        Assert.AreEqual(125, loaded.Body.Mass);
        TestMath.Near(datum + new Vector3d(0.4, 0, 0), loaded.CenterInCar, 1e-13);
        TestMath.Near(new(-0.4, 0, 0), loaded.ToCenterRelative(datum), 1e-13);
        Matrix3x3d inertia = loaded.Body.BodyInertia;
        Assert.AreEqual(23, inertia.M11, 1e-12);
        Assert.AreEqual(112, inertia.M22, 1e-12);
        Assert.AreEqual(124, inertia.M33, 1e-12);
        Assert.AreEqual(0, inertia.M12, 1e-12);
        Assert.AreSame(empty, FixedPassengerLoads.Combine(empty, datum, []).Body);
    }

    [TestMethod]
    public void EccentricFixturePassengerMassPreservesTheCarDatum()
    {
        var empty = new RigidBodyMassProperties(460, Matrix3x3d.Diagonal(100, 270, 320));
        var loaded = FixedPassengerLoads.Combine(empty, new(0, 0, 0.4),
            [Passenger(95, 0.45, 0.4), Passenger(55, 0.45, -0.4),
             Passenger(90, -0.45, 0.4), Passenger(60, -0.45, -0.4)]);
        Assert.AreEqual(760, loaded.Body.Mass);
        TestMath.Near(new(0, 28.0 / 760, 379.0 / 760), loaded.CenterInCar, 1e-14);

        static FixedPassengerLoad Passenger(double m, double x, double y) => new(m, new(new(x, y, 0.65), Quaterniond.Identity));
    }

    [TestMethod]
    public void DragUsesPointVelocityAndSeparatesAirRelativePowerFromWorldWork()
    {
        var state = new RigidBodyState(RigidPose3d.Identity, new(10, 0, 0), new(0, 0, 2));
        Vector3d arm = new(0, 1, 0);
        var sample = ParameterizedLoads.AerodynamicDrag(state, arm, new(3, 0, 0), 1.2, 0.5, 2);
        Assert.AreEqual(new Vector3d(5, 0, 0), sample.BodyPointVelocityRelativeToAir);
        TestMath.Near(new(-15, 0, 0), sample.Loads.Force, 1e-12);
        TestMath.Near(new(0, 0, 15), sample.Loads.Torque, 1e-12);
        Assert.AreEqual(-75, sample.AirRelativePowerWatts, 1e-12);
        Assert.AreEqual(-120, sample.BodyPowerWatts, 1e-12);
        Assert.AreEqual(sample.BodyPowerWatts, Vector3d.Dot(sample.Loads.Force, state.LinearVelocity)
            + Vector3d.Dot(sample.Loads.Torque, state.WorldAngularVelocity), 1e-12);
        Assert.AreEqual(default, ParameterizedLoads.AerodynamicDrag(state, arm, new(8, 0, 0), 1.2, 0.5, 2).Loads);
        var tailwind = ParameterizedLoads.AerodynamicDrag(state, arm, new(12, 0, 0), 1.2, 0.5, 2);
        Assert.IsGreaterThan(0, tailwind.BodyPowerWatts);
        Assert.IsLessThan(0, tailwind.AirRelativePowerWatts);
        var crosswind = ParameterizedLoads.AerodynamicDrag(state, arm, new(8, 6, 0), 1.2, 0.5, 2);
        TestMath.Near(new(0, 21.6, 0), crosswind.Loads.Force, 1e-12);
    }

    [TestMethod]
    public void IndependentResistanceAndDeviceLawsHonorDirectionCapacityAndPower()
    {
        var coefficient = ScalarFunctions.Constant(0, 10, 0.01);
        var curve = ScalarFunctions.Polynomial(0, 10, [0, 2]);
        Assert.AreEqual(-20, ParameterizedLoads.RollingResistance(4, 2_000, coefficient), 1e-12);
        Assert.AreEqual(20, ParameterizedLoads.RollingResistance(-4, 2_000, coefficient), 1e-12);
        Assert.AreEqual(0, ParameterizedLoads.RollingResistance(4, 0, coefficient));
        double bearing = ParameterizedLoads.BearingResistance(3, curve);
        Assert.AreEqual(-18, bearing * 3, 1e-12);
        Assert.AreEqual(-8, TrackDeviceForceLaws.MagneticBrake(4, curve));
        Assert.AreEqual(12, TrackDeviceForceLaws.MagneticBrake(-6, curve));
        Assert.AreEqual(0, TrackDeviceForceLaws.MagneticBrake(0, curve));
        Assert.AreEqual(-3, TrackDeviceForceLaws.ForceLimitedPropulsion(-5, 3, 4));
        Assert.AreEqual(4, TrackDeviceForceLaws.ForceLimitedPropulsion(5, 3, 4));
        Assert.AreEqual(new AntiRollbackReaction(6_000, true, false),
            TrackDeviceForceLaws.AntiRollback(true, TrackTravelDirection.Forward, 0, -6_000, 10_000));
        Assert.AreEqual(new AntiRollbackReaction(10_000, true, true),
            TrackDeviceForceLaws.AntiRollback(true, TrackTravelDirection.Forward, 0, -12_000, 10_000));
        Assert.AreEqual(new AntiRollbackReaction(-6_000, true, false),
            TrackDeviceForceLaws.AntiRollback(true, TrackTravelDirection.Reverse, 0, 6_000, 10_000));
        Assert.AreEqual(default, TrackDeviceForceLaws.AntiRollback(true, TrackTravelDirection.Reverse, -1, 6_000, 10_000));
        Assert.ThrowsExactly<ArgumentOutOfRangeException>(() => TrackDeviceForceLaws.MagneticBrake(11, curve));
    }
}
