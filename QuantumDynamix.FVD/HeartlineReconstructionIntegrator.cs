using System;
using System.Collections.Generic;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;

namespace QuantumDynamix.FVD;

internal sealed class HeartlineReconstructionIntegrator(HeartlineReconstructionInputs inputs,
    HeartlineReconstructionSettings settings, ReconstructionWork work)
{
    // Fixed pages avoid repeated large-array growth. Only the final compact
    // snapshot escapes the integrator, including on a partial preview.
    private const int PageSize = 128;
    private readonly List<HeartlineIntegratedPiece[]> pages = new();
    private int used;

    private void Append(in HeartlineIntegratedPiece piece)
    {
        int slot = used % PageSize;
        if (slot == 0) pages.Add(new HeartlineIntegratedPiece[PageSize]);
        pages[^1][slot] = piece;
        used++;
    }
    private HeartlinePieceBuffer retained;
    private double positionError;
    private double angularError;
    private double curvatureResidual;
    private double rollResidual;
    private double maximumOutputRounding;
    private double station;

    internal ReconstructedHeartline Integrate(RigidPose3d initial)
    {
        Advance(initial, inputs.Motion.Length);
        return Snapshot(initial.Position, false);
    }

    internal double AcceptedStation => station;
    private int PieceCount => retained.Pieces.Length + used;

    internal void Advance(RigidPose3d initial, double through, CheckpointState? checkpoint = null,
        HeartlinePieceBuffer prefix = default, Action<CheckpointState>? save = null)
    {
        double length = inputs.Motion.Length;
        double angularBudget = System.Math.Min(settings.FrameAngleToleranceRadians, settings.PositionToleranceMetres / length / 4);
        Quaterniond rotation = initial.Orientation;
        Vector3d offset = default;
        double rotationRoundoff = 16 * (System.Math.BitIncrement(1.0) - 1);
        double step = settings.MaximumStepMetres;
        HeartlineMotionMap.MotionQuery? retryStartMotion = null;

        int nextBoundary = 1;
        if (checkpoint is CheckpointState prior)
        {
            (station, rotation, offset, step) = (prior.Station, prior.Rotation, prior.Offset, prior.NextStep);
            (positionError, angularError) = (prior.PositionError, prior.AngularError);
            (curvatureResidual, rollResidual, maximumOutputRounding) = (prior.CurvatureResidual, prior.RollResidual, prior.OutputRounding);
            work.StationError = System.Math.Max(work.StationError, prior.StationError);
            work.TimeError = System.Math.Max(work.TimeError, prior.TimeError);
            nextBoundary = Array.BinarySearch(inputs.Boundaries, station) + 1;
            retained = prefix;
        }

        foreach (double boundary in inputs.Boundaries.AsSpan(nextBoundary))
        {
            if (station >= through) { break; }
            while (station < boundary)
            {
                work.Charge(station);
                double remaining = boundary - station;
                // Share a final interval between two trials when a full step would leave a short tail.
                double end = remaining <= step ? boundary
                    : station + (remaining / 2 <= step ? remaining / 2 : step);
                if (end - station > settings.MaximumStepMetres) { end = System.Math.BitDecrement(end); }
                double width = end - station;
                double mid = station + width / 2;
                double quarter = station + (mid - station) / 2;
                double thirdQuarter = mid + (end - mid) / 2;
                double fraction = width / length;
                double quadratureBudget = settings.PositionToleranceMetres * fraction / 32;
                if (!(quarter > station && mid > quarter && thirdQuarter > mid && end > thirdQuarter)
                    || !(quadratureBudget > 0 && angularBudget * fraction > 0))
                {
                    throw work.Fail(HeartlineFailureCode.NumericalBudgetExceeded,
                        "The integration step or its local tolerance is no longer representable.", (station, end));
                }

                double localAngle = double.PositiveInfinity;
                double localPosition = double.PositiveInfinity;
                double localCurvature = double.PositiveInfinity;
                double localRoll = double.PositiveInfinity;
                try
                {
                    Vector3d a = inputs.Target(station, EvaluationSide.Right, work, ref retryStartMotion).AngularVelocity;
                    Vector3d b = Omega(quarter);
                    Vector3d c = Omega(mid);
                    Vector3d d = Omega(thirdQuarter);
                    Vector3d e = Omega(end, EvaluationSide.Left);
                    double rate = System.Math.Max(System.Math.Max(a.Length, b.Length),
                        System.Math.Max(c.Length, System.Math.Max(d.Length, e.Length)));
                    if (width * rate <= 1)
                    {
                        Quaterniond coarseEnd = Rk4(width, a, c, e);
                        Quaterniond firstEnd = Rk4(mid - station, a, b, c);
                        Quaterniond secondEnd = Rk4(end - mid, c, d, e);
                        var coarse = new HeartlineRotationPiece(station, end, rotation, coarseEnd, a, e);
                        var first = new HeartlineRotationPiece(station, mid, rotation, firstEnd, a, c);
                        var second = new HeartlineRotationPiece(mid, end, first.EndRotation, secondEnd, c, e);
                        // Compare in the step's relative basis so a short step is not limited
                        // by cancellation between two nearly equal world orientations.
                        localAngle = System.Math.Max(HeartlineFrameMath.PrincipalAngle(coarseEnd, firstEnd * secondEnd),
                            HeartlineFrameMath.PrincipalAngle(coarse.RelativeOrientation(mid), firstEnd));
                        if (localAngle <= angularBudget * fraction)
                        {
                            Probe(first, second, out localCurvature, out localRoll);
                            if (localCurvature <= settings.CurvatureTolerancePerMetre
                                && localRoll <= settings.UnbankedRollRateToleranceRadiansPerMetre)
                            {
                                var (dx, ex) = first.Displacement(mid, quadratureBudget, work);
                                var (dy, ey) = second.Displacement(end, quadratureBudget, work);
                                var (whole, wholeError) = coarse.Displacement(end, quadratureBudget, work);
                                var (coarseHalf, halfError) = coarse.Displacement(mid, quadratureBudget, work);
                                localPosition = System.Math.Max((dx + dy - whole).Length + wholeError,
                                    (dx - coarseHalf).Length + halfError) + ex + ey;
                                if (localPosition <= settings.PositionToleranceMetres * fraction / 2)
                                {
                                    Vector3d midOffset = offset + dx;
                                    Vector3d endOffset = midOffset + dy;
                                    double angleIncrement = localAngle + (rate == 0 ? 0 : rotationRoundoff);
                                    positionError += localPosition + width * (angularError + angleIncrement)
                                        + ((midOffset - offset) - dx).Length + ((endOffset - midOffset) - dy).Length;
                                    angularError += angleIncrement;
                                    maximumOutputRounding = System.Math.Max(maximumOutputRounding,
                                        System.Math.Max(OutputRounding(midOffset), OutputRounding(endOffset)));
                                    if (!(angularError <= settings.FrameAngleToleranceRadians))
                                    { throw work.Fail(HeartlineFailureCode.NumericalBudgetExceeded,
                                        "Accumulated orientation error exceeds the frame tolerance.", (station, end),
                                        measurement: ("Frame error estimate", "rad", angularError, settings.FrameAngleToleranceRadians)); }
                                    if (!(positionError + maximumOutputRounding <= settings.PositionToleranceMetres))
                                    {
                                        throw work.Fail(HeartlineFailureCode.NumericalBudgetExceeded,
                                            "Accumulated drift or world-position roundoff exceeds the reconstruction tolerance.", (station, end),
                                            measurement: ("Position error estimate", "m", positionError + maximumOutputRounding, settings.PositionToleranceMetres));
                                    }
                                    curvatureResidual = System.Math.Max(curvatureResidual, localCurvature);
                                    rollResidual = System.Math.Max(rollResidual, localRoll);
                                    Append(new(first, offset, midOffset, quadratureBudget));
                                    Append(new(second, midOffset, endOffset, quadratureBudget));
                                    offset = endOffset;
                                    rotation = second.EndRotation;
                                    station = end;
                                    retryStartMotion = null;
                                    step = System.Math.Min(settings.MaximumStepMetres, System.Math.Max(step, 2 * width));
                                    if (station == boundary && save is not null)
                                    {
                                        save(new(station, rotation, offset, step, positionError, angularError,
                                            curvatureResidual, rollResidual, maximumOutputRounding,
                                            work.StationError, work.TimeError, PieceCount));
                                    }
                                    if (station >= through) { return; }
                                    continue;
                                }
                            }
                        }
                    }
                }
                catch (Exception ex) when (ex is ArithmeticException or ArgumentOutOfRangeException)
                {
                    throw work.Fail(HeartlineFailureCode.NumericalRangeExceeded, "Frame or position arithmetic exceeds finite range.",
                        (station, end), inner: ex);
                }

                if (work.Remaining == 0)
                {
                    var metric = localAngle > angularBudget * fraction ? ("Frame error estimate", "rad", localAngle, angularBudget * fraction)
                        : localCurvature > settings.CurvatureTolerancePerMetre ? ("Curvature residual", "1/m", localCurvature, settings.CurvatureTolerancePerMetre)
                        : localRoll > settings.UnbankedRollRateToleranceRadiansPerMetre
                            ? ("Unbanked roll rate", "rad/m", localRoll, settings.UnbankedRollRateToleranceRadiansPerMetre)
                            : ("Position error estimate", "m", localPosition, settings.PositionToleranceMetres * fraction / 2);
                    throw work.Fail(HeartlineFailureCode.NumericalBudgetExceeded,
                        "The integration work limit was exhausted before meeting the step tolerance.", (station, end), measurement: metric);
                }
                step = width / 2;
            }
        }

        double OutputRounding(Vector3d value) => (((initial.Position + value) - initial.Position) - value).Length;
    }

    internal ReconstructedHeartline Snapshot(Vector3d origin, bool preview)
    {
        return new(inputs, settings, origin, positionError, PublishPieces(), new HeartlineReconstructionDiagnostics
        {
            ProvenForwardSpeedLowerBoundMetresPerSecond = inputs.Motion.LowerSpeed,
            EstimatedPositionErrorMetres = positionError + maximumOutputRounding,
            EstimatedFrameErrorRadians = angularError,
            MaximumObservedCurvatureResidualPerMetre = curvatureResidual,
            MaximumObservedUnbankedRollRateRadiansPerMetre = rollResidual,
            MaximumEstimatedStationMappingErrorMetres = work.StationError,
            MaximumEstimatedTimeMappingErrorSeconds = work.TimeError,
            WorkUsed = work.Used,
            AccelerationJoins = inputs.AccelerationJoins,
            BankJoins = inputs.BankJoins
        }, preview ? station : null);
    }

    private HeartlinePieceBuffer PublishPieces()
    {
        if (used == 0) { return retained; }
        var published = new HeartlineIntegratedPiece[PieceCount];
        var ends = new double[published.Length];
        retained.Pieces.Span.CopyTo(published);
        retained.Ends.Span.CopyTo(ends);
        int prefix = retained.Pieces.Length;
        int offset = prefix;
        foreach (var page in pages)
        {
            int length = System.Math.Min(PageSize, published.Length - offset);
            page.AsSpan(0, length).CopyTo(published.AsSpan(offset));
            offset += length;
        }
        for (int i = prefix; i < published.Length; i++) { ends[i] = published[i].Rotation.End; }
        return new(published, ends);
    }

    private Vector3d Omega(double station, EvaluationSide side = EvaluationSide.Right) => inputs.Target(station, side, work).AngularVelocity;

    private void Probe(in HeartlineRotationPiece first, in HeartlineRotationPiece second, out double curvature, out double roll)
    {
        double curvatureMaximum = 0;
        double rollMaximum = 0;
        ProbePiece(first);
        ProbePiece(second);
        curvature = curvatureMaximum;
        roll = rollMaximum;

        void ProbePiece(in HeartlineRotationPiece piece)
        {
            // Interior probes offset from the Runge–Kutta stages as well as at the half-piece.
            ReadOnlySpan<double> fractions = [0.21132486540518713, 0.5, 0.7886751345948129];
            foreach (double fraction in fractions)
            {
                double station = piece.Start + (piece.End - piece.Start) * fraction;
                Vector3d dense = piece.AngularRate(station);
                Vector3d target = Omega(station);
                curvatureMaximum = System.Math.Max(curvatureMaximum, new Vector3d(0, dense.Y - target.Y, dense.Z - target.Z).Length);
                rollMaximum = System.Math.Max(rollMaximum, System.Math.Abs(dense.X));
            }
        }
    }

    private static Quaterniond Rk4(double h, Vector3d start, Vector3d middle, Vector3d end)
    {
        Quaterniond q = Quaterniond.Identity;
        Quaterniond k1 = HeartlineRotationPiece.Rate(q, start);
        Quaterniond k2 = HeartlineRotationPiece.Rate(q + k1 * (h / 2), middle);
        Quaterniond k3 = HeartlineRotationPiece.Rate(q + k2 * (h / 2), middle);
        Quaterniond k4 = HeartlineRotationPiece.Rate(q + k3 * h, end);
        return (q + (k1 + k2 * 2 + k3 * 2 + k4) * (h / 6)).Normalized();
    }
}

internal readonly record struct CheckpointState(double Station, Quaterniond Rotation, Vector3d Offset, double NextStep,
    double PositionError, double AngularError, double CurvatureResidual, double RollResidual, double OutputRounding,
    double StationError, double TimeError, int PieceCount);

internal readonly record struct HeartlineIntegratedPiece(HeartlineRotationPiece Rotation,
    Vector3d StartOffset, Vector3d EndOffset, double QuadratureTolerance);
