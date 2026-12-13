using System;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;

namespace QuantumDynamix.Physics;

/// <summary>Aerodynamic sample showing the load, relative air velocity, and power in both frames.</summary>
/// <param name="WorldApplicationPoint">Point of application in world metres.</param>
/// <param name="BodyPointVelocityRelativeToAir">World-axis body-point velocity minus air velocity, in m/s.</param>
/// <param name="Loads">World force and COM torque.</param>
/// <param name="BodyPowerWatts">Force dotted with world body-point velocity. Wind can supply positive body power.</param>
/// <param name="AirRelativePowerWatts">Force dotted with relative velocity. Nonpositive for passive drag.</param>
public readonly record struct AerodynamicDragSample(Vector3d WorldApplicationPoint,
    Vector3d BodyPointVelocityRelativeToAir, RigidBodyLoads Loads, double BodyPowerWatts, double AirRelativePowerWatts);

/// <summary>Opt-in fixed-parameter loads for a rigid vehicle or a prescribed path.</summary>
public static class ParameterizedLoads
{
    /// <summary>Evaluates quasi-steady drag at an application point measured from the COM in body metres.</summary>
    /// <remarks>For world relative velocity v = body-point velocity minus air velocity, F = -0.5*rho*Cd*A*|v|*v.
    /// Density is in kg/m^3, Cd is dimensionless, and reference area is in m^2. Use a coefficient and area
    /// defined together for the modeled vehicle. A caller can sample its own wind and density field at the point.</remarks>
    public static AerodynamicDragSample AerodynamicDrag(RigidBodyState state, Vector3d bodyApplicationPoint,
        Vector3d worldAirVelocity, double airDensity, double dragCoefficient, double referenceArea)
    {
        NonnegativeFinite(airDensity, nameof(airDensity));
        NonnegativeFinite(dragCoefficient, nameof(dragCoefficient));
        NonnegativeFinite(referenceArea, nameof(referenceArea));
        state.Validate(nameof(state));
        Vector3d arm = state.Pose.TransformDirection(bodyApplicationPoint);
        Vector3d point = state.Pose.Position + arm;
        Vector3d pointVelocity = state.LinearVelocity + Vector3d.Cross(state.WorldAngularVelocity, arm);
        Vector3d relative = pointVelocity - worldAirVelocity;
        if (airDensity == 0 || dragCoefficient == 0 || referenceArea == 0 || relative == Vector3d.Zero)
        { return new(point, relative, default, 0, 0); }

        Vector3d force = relative * (-0.5 * airDensity * dragCoefficient * referenceArea * relative.Length);
        return new(point, relative, new(force, Vector3d.Cross(arm, force)),
            Vector3d.Dot(force, pointVelocity), Vector3d.Dot(force, relative));
    }

    /// <summary>Signed rolling-resistance force (N) from a dimensionless coefficient versus speed magnitude (m/s).</summary>
    /// <remarks>Supply an accepted nonnegative normal load. Zero speed and unloaded contact return zero.
    /// Use the path force or its equivalent rolling torque for a given wheel, and attribute tread and bearing losses separately.</remarks>
    public static double RollingResistance(double signedSpeed, double normalLoadNewtons, IScalarFunction coefficient)
    {
        ArgumentNullException.ThrowIfNull(coefficient);
        Check.Finite(signedSpeed, nameof(signedSpeed));
        NonnegativeFinite(normalLoadNewtons, nameof(normalLoadNewtons));
        if (signedSpeed == 0 || normalLoadNewtons == 0) { return 0; }
        double force = normalLoadNewtons * CurveValue(coefficient, System.Math.Abs(signedSpeed));
        if (!double.IsFinite(force)) { throw new ArithmeticException("Rolling force exceeds finite range."); }
        return -System.Math.CopySign(force, signedSpeed);
    }

    /// <summary>Signed torque on the wheel (N*m), from torque magnitude versus relative spin magnitude (rad/s).</summary>
    /// <remarks>The carrier receives the opposite torque about the same axis. The combined bearing power is
    /// wheel torque times signed wheel-minus-carrier spin. The law returns zero at rest.</remarks>
    public static double BearingResistance(double relativeSpin, IScalarFunction torqueMagnitude) =>
        OpposingCurveValue(relativeSpin, torqueMagnitude);

    internal static double OpposingCurveValue(double signedRate, IScalarFunction magnitude)
    {
        ArgumentNullException.ThrowIfNull(magnitude);
        Check.Finite(signedRate, nameof(signedRate));
        return signedRate == 0 ? 0 : -System.Math.CopySign(CurveValue(magnitude, System.Math.Abs(signedRate)), signedRate);
    }

    private static double CurveValue(IScalarFunction curve, double argument)
    {
        Check.Argument(argument, curve.Minimum, curve.Maximum, EvaluationSide.Automatic);
        double magnitude = curve.Evaluate(argument).Value;
        if (magnitude < 0 || !double.IsFinite(magnitude))
        { throw new InvalidOperationException("A resistance curve must supply a finite nonnegative magnitude."); }
        return magnitude;
    }

    internal static void NonnegativeFinite(double value, string parameter)
    {
        Check.Finite(value, parameter);
        ArgumentOutOfRangeException.ThrowIfNegative(value, parameter);
    }
}
