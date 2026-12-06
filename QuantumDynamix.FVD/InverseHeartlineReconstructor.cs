using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Timelines;

namespace QuantumDynamix.FVD;

/// <summary>Reconstructs ideal-point heartline motion from rider specific force and an independent roll prescription.</summary>
public static class InverseHeartlineReconstructor
{
    /// <summary>Integrates the positive-speed inverse problem using adaptive RK4 step doubling.</summary>
    /// <param name="request">Force profiles, banked initial pose, forward speed, and constant gravity.</param>
    /// <param name="settings">Error targets, step limits, and evaluation budget.</param>
    /// <param name="cancellationToken">Cooperative cancellation observed between profile evaluations.</param>
    /// <returns>An immutable sample sequence with the resolved prefix and any termination diagnostic.</returns>
    /// <remarks>Custom profiles should be deterministic and declare their nonsmooth points. Local error estimates and sampled consistency checks are numerical estimates. Choose a maximum step that resolves the variation of custom profiles.</remarks>
    public static InverseHeartlineResult Reconstruct(InverseHeartlineRequest request, InverseHeartlineSettings settings,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(request);
        ArgumentNullException.ThrowIfNull(request.Profiles);
        ArgumentNullException.ThrowIfNull(settings);
        request.InitialRiderPose.Validate(nameof(request));
        if (!double.IsFinite(request.InitialBankRadians)) { throw new ArgumentOutOfRangeException(nameof(request)); }
        settings.Validate();
        return new Integration(request, settings, cancellationToken).Run();
    }

    private sealed class Integration(InverseHeartlineRequest request, InverseHeartlineSettings settings,
        CancellationToken cancellationToken)
    {
        private readonly InverseHeartlineProfiles profiles = request.Profiles;
        private readonly bool timeDomain = request.Profiles.Domain == ProfileDomain.Time;
        private readonly List<InverseHeartlineSample> samples = [];
        private int evaluations;

        internal InverseHeartlineResult Run()
        {
            double coordinate = profiles.Start;
            if (!double.IsFinite(request.InitialSpeedMetresPerSecond)
                || request.InitialSpeedMetresPerSecond <= settings.MinimumForwardSpeedMetresPerSecond)
            {
                return Result(InverseHeartlineStatus.InvalidInitialSpeed, coordinate,
                    "Initial speed must be finite and strictly above the configured speed floor.");
            }

            try
            {
                double speed = request.InitialSpeedMetresPerSecond;
                double speedState = timeDomain ? speed : speed * speed;
                if (!double.IsFinite(speedState) || speedState <= 0)
                { throw new ArithmeticException("Initial speed cannot be represented in the authored domain."); }

                State state = new(Vector3d.Zero, request.InitialRiderPose.Orientation, speedState, 0,
                    request.InitialBankRadians);
                samples.Add(Sample(coordinate, state, EvaluationSide.Right));
                double step = settings.MaximumStep;
                double span = profiles.End - profiles.Start;

                foreach (double boundary in profiles.Boundaries.AsSpan(1))
                {
                    while (coordinate < boundary)
                    {
                        double remaining = boundary - coordinate;
                        double end = remaining <= step ? boundary : coordinate + System.Math.Min(step, remaining / 2);
                        double width = end - coordinate;
                        double mid = coordinate + width / 2;
                        if (!(coordinate < mid && mid < end))
                        { throw new ArithmeticException("The integration step cannot be resolved on the authored coordinate axis."); }

                        State coarse;
                        State first;
                        State fine;
                        try
                        {
                            if (!TryStep(coordinate, end, state, out coarse)
                                || !TryStep(coordinate, mid, state, out first)
                                || !TryStep(mid, end, first, out fine))
                            {
                                step = width / 2;
                                continue;
                            }
                            _ = CheckedSpeed(end, fine);
                            _ = CheckedSpeed(end, coarse);
                        }
                        catch (SpeedBoundaryException failure)
                        {
                            if (width <= settings.SpeedEventCoordinateTolerance)
                            {
                                return Result(InverseHeartlineStatus.ForwardSpeedLimit, failure.Coordinate,
                                    "The trial reached the forward-speed floor. The accepted samples end before the unresolved stop or reversal.");
                            }
                            step = width / 2;
                            continue;
                        }

                        double fraction = width / span;
                        double error = RelativeError(coarse, fine) / (15 * fraction);
                        if (!(error <= 1))
                        {
                            step = width / 2;
                            continue;
                        }

                        InverseHeartlineSample midpoint = Sample(mid, first, EvaluationSide.Automatic);
                        InverseHeartlineSample endpoint = Sample(end, fine,
                            end == boundary ? EvaluationSide.Left : EvaluationSide.Automatic);
                        if (!(samples[^1].ElapsedSeconds < midpoint.ElapsedSeconds && midpoint.ElapsedSeconds < endpoint.ElapsedSeconds
                            && samples[^1].StationMetres < midpoint.StationMetres && midpoint.StationMetres < endpoint.StationMetres))
                        { throw new ArithmeticException("Time or station increments cannot be recovered from the integrated state."); }

                        samples.Add(midpoint);
                        samples.Add(endpoint);
                        coordinate = end;
                        state = fine;
                        step = error < 0.05 ? System.Math.Min(settings.MaximumStep, 2 * width) : width;
                    }

                    if (coordinate != profiles.End)
                    { samples.Add(Sample(coordinate, state, EvaluationSide.Right)); }
                }

                return Result(InverseHeartlineStatus.Completed, coordinate, "The authored interval is complete.");
            }
            catch (IntegrationFailure failure)
            {
                return Result(failure.Status, failure.Coordinate, failure.Message, failure.Residual);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                return Result(InverseHeartlineStatus.Cancelled, coordinate, "The reconstruction was cancelled.");
            }
            catch (Exception failure) when (failure is ArithmeticException or ArgumentOutOfRangeException)
            {
                return Result(InverseHeartlineStatus.NumericalFailure, coordinate, failure.Message);
            }
        }

        private bool TryStep(double start, double end, State state, out State result)
        {
            double width = end - start;
            double mid = start + width / 2;
            if (!(start < mid && mid < end))
            { throw new ArithmeticException("A refined step cannot be resolved on the authored coordinate axis."); }
            Rate a = EvaluateRate(start, state, EvaluationSide.Right);
            result = default;
            if (a.AngularSpeed * width > 0.5) { return false; }
            Rate b = EvaluateRate(mid, state.Advance(a, mid - start), EvaluationSide.Automatic);
            if (b.AngularSpeed * width > 0.5) { return false; }
            Rate c = EvaluateRate(mid, state.Advance(b, mid - start), EvaluationSide.Automatic);
            if (c.AngularSpeed * width > 0.5) { return false; }
            Rate d = EvaluateRate(end, state.Advance(c, width), EvaluationSide.Left);
            if (d.AngularSpeed * width > 0.5) { return false; }
            result = state.Advance(a + b * 2 + c * 2 + d, width / 6);
            return true;
        }

        private Rate EvaluateRate(double coordinate, State state, EvaluationSide side)
        {
            double speed = CheckedSpeed(coordinate, state);
            Kinematics k = Evaluate(coordinate, state, speed, side);
            double timeRate = timeDomain ? 1 : 1 / speed;
            return new(k.Tangent * (timeDomain ? speed : 1),
                HeartlineRotationPiece.Rate(state.Rotation, k.LocalOmega) * timeRate,
                (timeDomain ? 1 : 2) * k.TangentialAcceleration,
                timeDomain ? speed : timeRate, k.Roll * timeRate, k.LocalOmega.Length * timeRate);
        }

        private InverseHeartlineSample Sample(double coordinate, State state, EvaluationSide side)
        {
            double speed = CheckedSpeed(coordinate, state);
            Kinematics k = Evaluate(coordinate, state, speed, side);
            if (k.ConsistencyResidual > settings.LongitudinalConsistencyToleranceMetresPerSecondSquared)
            {
                throw new IntegrationFailure(InverseHeartlineStatus.InconsistentLongitudinalTargets, coordinate,
                    "Specific force and coordinate acceleration disagree in the forward component.", k.ConsistencyResidual);
            }

            Vector3d worldPosition = request.InitialRiderPose.Position + state.Position;
            if (((worldPosition - request.InitialRiderPose.Position) - state.Position).Length > settings.PositionToleranceMetres)
            { throw new ArithmeticException("World-coordinate rounding exceeds the requested position tolerance."); }
            Vector3d omega = state.Rotation.Rotate(k.LocalOmega);
            Vector3d worldAcceleration = state.Rotation.Rotate(k.LocalAcceleration);
            double authoredRate = timeDomain ? 1 : speed;
            Vector3d? riderOnset = k.SpecificForceDerivative is Vector3d slope ? slope * authoredRate : null;
            Vector3d? worldJerk = null;
            Vector3d? angularAcceleration = null;
            if (riderOnset is Vector3d onset)
            {
                if (profiles.LongitudinalSpecificForce is null)
                {
                    // In the rotating rider axes, d(g_local)/dt = -omega_local x g_local.
                    Vector3d gravityRate = Vector3d.Cross(k.LocalOmega, k.LocalGravity);
                    onset = new(onset.X + gravityRate.X, onset.Y, onset.Z);
                    riderOnset = onset;
                }

                Vector3d jerk = state.Rotation.Rotate(onset) + Vector3d.Cross(omega, worldAcceleration - request.WorldGravity);
                worldJerk = jerk;
                if (k.RollProfileDerivative is double rollSlope)
                {
                    double rollDot = rollSlope * authoredRate;
                    if (profiles.Banking is not null)
                    {
                        rollDot *= authoredRate;
                        if (!timeDomain) { rollDot += k.BankSlope * k.TangentialAcceleration; }
                    }

                    Vector3d tangentRate = state.Rotation.Rotate(k.LocalPerpendicularAcceleration / speed);
                    Vector3d bendingRate = omega - k.Tangent * k.Roll;
                    angularAcceleration = Vector3d.Cross(tangentRate, worldAcceleration / speed)
                        + Vector3d.Cross(k.Tangent, jerk / speed) - bendingRate * (k.TangentialAcceleration / speed)
                        + rollDot * k.Tangent + k.Roll * tangentRate;
                }
            }

            double elapsed = timeDomain ? coordinate - profiles.Start : state.OtherAxis;
            double station = timeDomain ? state.OtherAxis : coordinate - profiles.Start;
            return new(coordinate, side, elapsed, station, new RigidPose3d(worldPosition, state.Rotation), speed,
                k.AuthoredBank ?? state.Bank, k.Roll, state.Rotation.Rotate(k.LocalPerpendicularAcceleration / speed / speed),
                worldAcceleration, k.SpecificForce, omega, angularAcceleration, worldJerk, riderOnset);
        }

        private Kinematics Evaluate(double coordinate, State state, double speed, EvaluationSide side)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (evaluations >= settings.MaximumEvaluations)
            {
                throw new IntegrationFailure(InverseHeartlineStatus.BudgetExceeded, coordinate,
                    "The profile-evaluation budget was exhausted.");
            }
            evaluations++;

            ScalarJet lateral = profiles.LateralSpecificForce.Evaluate(coordinate, side);
            ScalarJet vertical = profiles.VerticalSpecificForce.Evaluate(coordinate, side);
            ScalarJet? longitudinal = profiles.LongitudinalSpecificForce?.Evaluate(coordinate, side);
            ScalarJet? coordinateAcceleration = profiles.TangentialCoordinateAcceleration?.Evaluate(coordinate, side);
            Vector3d localGravity = state.Rotation.Conjugated().Rotate(request.WorldGravity);
            double forwardForce = longitudinal?.Value ?? coordinateAcceleration!.Value.Value - localGravity.X;
            Vector3d force = new(forwardForce, lateral.Value, vertical.Value);
            Vector3d localAcceleration = new(longitudinal is null ? coordinateAcceleration!.Value.Value : forwardForce + localGravity.X,
                lateral.Value + localGravity.Y, vertical.Value + localGravity.Z);
            double residual = coordinateAcceleration is ScalarJet redundant
                ? System.Math.Abs(localAcceleration.X - redundant.Value) : 0;

            ScalarJet? bank = profiles.Banking?.Evaluate(coordinate, side);
            ScalarJet? authoredRate = profiles.RollRate?.Evaluate(coordinate, side);
            if (bank is ScalarJet angle && angle.DerivativeOrder < 1)
            {
                throw new IntegrationFailure(InverseHeartlineStatus.InvalidProfile, coordinate,
                    "The bank angle does not supply a first derivative on the required side.");
            }
            double bankSlope = bank?.FirstDerivative ?? 0;
            double roll = authoredRate?.Value ?? bankSlope * (timeDomain ? 1 : speed);
            double? rollDerivative = bank is ScalarJet bankJet ? bankJet.DerivativeOrder >= 2 ? bankJet.SecondDerivative : null
                : authoredRate is ScalarJet rollJet ? rollJet.DerivativeOrder >= 1 ? rollJet.FirstDerivative : null : 0;

            ScalarJet longitudinalDerivative = longitudinal ?? coordinateAcceleration!.Value;
            Vector3d? slope = lateral.DerivativeOrder > 0 && vertical.DerivativeOrder > 0 && longitudinalDerivative.DerivativeOrder > 0
                ? new(longitudinalDerivative.FirstDerivative, lateral.FirstDerivative, vertical.FirstDerivative) : null;
            Vector3d localOmega = new(roll, -localAcceleration.Z / speed, localAcceleration.Y / speed);
            return new(state.Rotation.Rotate(Vector3d.UnitX), localAcceleration, localGravity, force, localOmega, roll,
                bank?.Value, bankSlope, rollDerivative, slope, residual);
        }

        private double RelativeError(State coarse, State fine)
        {
            double position = (fine.Position - coarse.Position).Length / settings.PositionToleranceMetres;
            double rotation = HeartlineFrameMath.PrincipalAngle(coarse.Rotation, fine.Rotation)
                / settings.OrientationToleranceRadians;
            double speed = System.Math.Abs(Speed(fine) - Speed(coarse)) / settings.SpeedToleranceMetresPerSecond;
            double clock = System.Math.Abs(fine.OtherAxis - coarse.OtherAxis)
                / (timeDomain ? settings.PositionToleranceMetres : settings.TimeToleranceSeconds);
            double bank = profiles.Banking is null
                ? System.Math.Abs(fine.Bank - coarse.Bank) / settings.OrientationToleranceRadians : 0;
            return System.Math.Max(System.Math.Max(position, rotation), System.Math.Max(bank, System.Math.Max(speed, clock)));
        }

        private double Speed(State state) => timeDomain ? state.SpeedState : System.Math.Sqrt(state.SpeedState);

        private double CheckedSpeed(double coordinate, State state)
        {
            double speed = Speed(state);
            if (!double.IsFinite(state.SpeedState)) { throw new ArithmeticException("The forward speed exceeds finite range."); }
            if (!(speed > settings.MinimumForwardSpeedMetresPerSecond)) { throw new SpeedBoundaryException(coordinate); }
            return speed;
        }

        private InverseHeartlineResult Result(InverseHeartlineStatus status, double coordinate, string message,
            double? residual = null) => new(status, samples, evaluations, coordinate, residual, message);
    }

    private readonly record struct Kinematics(Vector3d Tangent, Vector3d LocalAcceleration, Vector3d LocalGravity,
        Vector3d SpecificForce, Vector3d LocalOmega, double Roll, double? AuthoredBank, double BankSlope,
        double? RollProfileDerivative, Vector3d? SpecificForceDerivative, double ConsistencyResidual)
    {
        internal double TangentialAcceleration => LocalAcceleration.X;
        internal Vector3d LocalPerpendicularAcceleration => new(0, LocalAcceleration.Y, LocalAcceleration.Z);
    }

    private readonly record struct State(Vector3d Position, Quaterniond Rotation, double SpeedState, double OtherAxis, double Bank)
    {
        internal State Advance(Rate rate, double step)
        {
            double otherAxis = OtherAxis + step * rate.OtherAxis;
            double bank = Bank + step * rate.Bank;
            if (!double.IsFinite(otherAxis) || !double.IsFinite(bank))
            { throw new ArithmeticException("The integrated time, station, or bank exceeds finite range."); }
            return new(Position + rate.Position * step, (Rotation + rate.Rotation * step).Normalized(),
                SpeedState + step * rate.Speed, otherAxis, bank);
        }
    }

    private readonly record struct Rate(Vector3d Position, Quaterniond Rotation, double Speed, double OtherAxis, double Bank,
        double AngularSpeed)
    {
        public static Rate operator +(Rate a, Rate b) =>
            new(a.Position + b.Position, a.Rotation + b.Rotation, a.Speed + b.Speed, a.OtherAxis + b.OtherAxis,
                a.Bank + b.Bank, System.Math.Max(a.AngularSpeed, b.AngularSpeed));

        public static Rate operator *(Rate a, double scale) =>
            new(a.Position * scale, a.Rotation * scale, a.Speed * scale, a.OtherAxis * scale, a.Bank * scale, a.AngularSpeed);
    }

    private sealed class SpeedBoundaryException(double coordinate) : ArithmeticException
    {
        internal double Coordinate { get; } = coordinate;
    }

    private sealed class IntegrationFailure(InverseHeartlineStatus status, double coordinate, string message, double? residual = null)
        : InvalidOperationException(message)
    {
        internal InverseHeartlineStatus Status { get; } = status;
        internal double Coordinate { get; } = coordinate;
        internal double? Residual { get; } = residual;
    }
}
