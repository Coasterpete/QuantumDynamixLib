using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Math.Numerics;
using QuantumDynamix.Math.Timelines;
using QuantumDynamix.Splines;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

namespace QuantumDynamix.FVD;

/// <summary>Termination status for fitting an inverse heartline and forward-checking the geometry.</summary>
public enum InverseHeartlineFitStatus
{
    /// <summary>Every verification sample met the requested fit tolerances.</summary>
    Verified,
    /// <summary>The supplied reconstruction is incomplete.</summary>
    IncompleteSource,
    /// <summary>Constructing the spline would exceed the caller's span budget.</summary>
    SpanBudgetExceeded,
    /// <summary>At least one measured error exceeds a requested tolerance.</summary>
    ToleranceExceeded,
    /// <summary>Cancellation was observed.</summary>
    Cancelled,
    /// <summary>Spline, frame, or arc-length calculations could not be resolved.</summary>
    NumericalFailure
}

/// <summary>Maximum measured differences across inverse integration endpoints and held-out midpoints.</summary>
/// <param name="PositionMetres">World position error.</param>
/// <param name="OrientationRadians">Principal angle between fitted and inverse banked frames.</param>
/// <param name="CurvaturePerMetre">World curvature-vector error.</param>
/// <param name="SpeedMetresPerSecond">Speed error after mapping to fitted arc length.</param>
/// <param name="RollRateRadiansPerSecond">Right-handed roll-rate error after mapping to fitted arc length.</param>
/// <param name="SpecificForceMetresPerSecondSquared">Forward-evaluated rider specific-force error magnitude.</param>
/// <param name="StationMetres">Difference between fitted and integrated arc length at matching parameters.</param>
/// <param name="VerifiedSamples">Number of sided samples checked.</param>
public readonly record struct InverseHeartlineFitErrors(double PositionMetres, double OrientationRadians,
    double CurvaturePerMetre, double SpeedMetresPerSecond, double RollRateRadiansPerSecond,
    double SpecificForceMetresPerSecondSquared, double StationMetres, int VerifiedSamples);

/// <summary>Fitted track when the forward checks succeeded, and the available measured errors.</summary>
/// <param name="Status">Reason the fitting operation terminated.</param>
/// <param name="Track">Verified fitted track, available only for a verified fit.</param>
/// <param name="Errors">Maximum observed errors, when evaluation reached the forward checks.</param>
/// <param name="Message">Short diagnostic summary.</param>
public sealed record InverseHeartlineFitResult(InverseHeartlineFitStatus Status, HeartlineTrack? Track,
    InverseHeartlineFitErrors? Errors, string Message);

/// <summary>Converts an inverse reconstruction to the existing heartline spline and track contracts.</summary>
public static class InverseHeartlineSpline
{
    /// <summary>Fits quintic Hermite geometry and arc-length-mapped bank, then re-evaluates the result with the forward force evaluator.</summary>
    /// <param name="source">Complete inverse reconstruction. Use a smaller integration step and rerun the source if the fitted curve misses the required accuracy.</param>
    /// <param name="worldGravity">Constant world gravity used for the inverse reconstruction, in m/s².</param>
    /// <param name="tolerances">Absolute position, orientation, curvature, speed, roll-rate and force targets. Position tolerance also applies to station drift.</param>
    /// <param name="maximumSpans">Maximum number of accepted integration steps used as fitted spans.</param>
    /// <param name="cancellationToken">Cooperative cancellation between span construction and verification samples.</param>
    /// <remarks>Geometry knots guarantee C1 continuity and may require sided curvature and acceleration evaluation. The reported errors are measured at all inverse samples, including each fitted span's held-out midpoint. They do not bound unsampled intervals.</remarks>
    public static InverseHeartlineFitResult Fit(InverseHeartlineResult source, Vector3d worldGravity,
        HybridHeartlineTolerances tolerances, int maximumSpans = 4096, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(tolerances);
        tolerances.Validate();
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumSpans);
        if (source.Status != InverseHeartlineStatus.Completed)
        { return new(InverseHeartlineFitStatus.IncompleteSource, null, null, "A complete inverse reconstruction is required."); }

        try
        {
            List<Span> spans = [];
            InverseHeartlineSample start = source.Samples[0];
            for (int i = 1; i < source.Samples.Count;)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (spans.Count == maximumSpans)
                { return new(InverseHeartlineFitStatus.SpanBudgetExceeded, null, null, "The source exceeds the span budget."); }
                // The integration publishes midpoint/end pairs. A right limit can follow the end of an authored segment.
                InverseHeartlineSample end = source.Samples[i + 1];
                spans.Add(new(start, end));
                i += 2;
                start = i < source.Samples.Count && source.Samples[i].StationMetres == end.StationMetres
                    ? source.Samples[i++] : end;
            }

            SplineCurve3d curve = FitCurve(spans, cancellationToken);
            var map = new ArcLengthMap(curve);
            InverseHeartlineSample first = source.Samples[0];
            Vector3d initialUp = (first.RiderPose.Orientation * Quaterniond.FromAxisAngle(Vector3d.UnitX, -first.BankRadians))
                .Rotate(Vector3d.UnitZ);
            var track = new HeartlineTrack(map, initialUp, TrackOffsetProfile.Constant(Vector3d.Zero, map.Length),
                FitBank(map, spans), null, 1e-8);
            InverseHeartlineFitErrors errors = Verify(source.Samples, track, worldGravity, cancellationToken);

            if (errors.PositionMetres > tolerances.PositionMetres || errors.StationMetres > tolerances.PositionMetres
                || errors.OrientationRadians > tolerances.OrientationRadians || errors.CurvaturePerMetre > tolerances.CurvaturePerMetre
                || errors.SpeedMetresPerSecond > tolerances.SpeedMetresPerSecond || errors.RollRateRadiansPerSecond > tolerances.RollRateRadiansPerSecond
                || errors.SpecificForceMetresPerSecondSquared > tolerances.SpecificForceMetresPerSecondSquared)
            { return new(InverseHeartlineFitStatus.ToleranceExceeded, null, errors, "A measured error exceeds a requested tolerance."); }
            return new(InverseHeartlineFitStatus.Verified, track, errors, "All sided forward verification samples met their tolerances.");
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        { return new(InverseHeartlineFitStatus.Cancelled, null, null, "The spline fit was cancelled."); }
        catch (Exception failure) when (failure is ArithmeticException or ArgumentException or InvalidOperationException)
        { return new(InverseHeartlineFitStatus.NumericalFailure, null, null, failure.Message); }
    }

    private static SplineCurve3d FitCurve(List<Span> spans, CancellationToken cancellationToken)
    {
        const int degree = 5;
        List<double> knots = [];
        knots.AddRange(Enumerable.Repeat(spans[0].Start.StationMetres, degree + 1));
        List<Vector3d> controls = [spans[0].Start.RiderPose.Position];
        for (int i = 0; i < spans.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Span span = spans[i];
            Vector3d p0 = span.Start.RiderPose.Position;
            Vector3d p1 = span.End.RiderPose.Position;
            Vector3d firstArm = span.Start.RiderPose.TransformDirection(Vector3d.UnitX) * (span.Width / degree);
            Vector3d lastArm = span.End.RiderPose.TransformDirection(Vector3d.UnitX) * (span.Width / degree);
            double curvatureFactor = span.Width / (degree * (degree - 1)) * span.Width;
            controls.Add(p0 + firstArm);
            controls.Add(p0 + (firstArm * 2 + span.Start.WorldCurvaturePerMetre * curvatureFactor));
            controls.Add(p1 + (span.End.WorldCurvaturePerMetre * curvatureFactor - lastArm * 2));
            controls.Add(p1 - lastArm);
            if (i + 1 < spans.Count)
            {
                // Inserting one more joint knot blends the adjacent controls into the shared endpoint.
                // Delete that endpoint control and one knot because both Bézier pieces prescribe the same tangent.
                knots.AddRange(Enumerable.Repeat(span.End.StationMetres, degree - 1));
            }
        }

        controls.Add(spans[^1].End.RiderPose.Position);
        knots.AddRange(Enumerable.Repeat(spans[^1].End.StationMetres, degree + 1));
        return new(new SplineDefinition(degree, knots), controls);
    }

    private static IScalarFunction FitBank(ArcLengthMap map, List<Span> spans)
    {
        var bankInSourceMetres = new ScalarTimeline(ProfileDomain.Distance, spans.Select(span =>
            new CustomFunction(span.Start.StationMetres, span.End.StationMetres, (u, _) => span.Bank(u))),
            allowDiscontinuities: true);
        return new CustomFunction(0, map.Length, (station, side) =>
        {
            double u = map.Invert(station).Parameter;
            EvaluationSide limit = u == map.Curve.Minimum ? EvaluationSide.Right : u == map.Curve.Maximum ? EvaluationSide.Left : side;
            ScalarJet sourceBank = bankInSourceMetres.Evaluate(u, limit);
            CurveJet3d jet = map.Curve.Evaluate(u, limit);
            double h = jet.FirstDerivative.Length;
            int order = System.Math.Min(2, System.Math.Min(sourceBank.DerivativeOrder, jet.DerivativeOrder));
            double first = order > 0 ? sourceBank.FirstDerivative / h : 0;
            double second = order > 1
                ? (sourceBank.SecondDerivative - first * Vector3d.Dot(jet.FirstDerivative / h, jet.SecondDerivative)) / h / h : 0;
            return new(sourceBank.Value, first, second, derivativeOrder: order);
        }, map.Nodes.Skip(1).SkipLast(1).Select(node => node.Station));
    }

    private static InverseHeartlineFitErrors Verify(IReadOnlyList<InverseHeartlineSample> samples,
        HeartlineTrack track, Vector3d gravity, CancellationToken cancellationToken)
    {
        double positionError = 0, angleError = 0, curvatureError = 0, speedError = 0, rollError = 0, forceError = 0, stationError = 0;
        foreach (InverseHeartlineSample sample in samples)
        {
            cancellationToken.ThrowIfCancellationRequested();
            double u = sample.StationMetres;
            EvaluationSide side = sample.Side == EvaluationSide.Automatic ? EvaluationSide.Right : sample.Side;
            CurveJet3d jet = track.Heartline.Evaluate(u, side);
            CurveGeometrySample actual = CurveGeometry.Evaluate(jet);
            double station = track.HeartlineStations.StationAt(u);
            double v = sample.SpeedMetresPerSecond;
            var referenceFrame = new CurveFrame(sample.RiderPose.Position, sample.RiderPose.TransformDirection(Vector3d.UnitX),
                sample.RiderPose.TransformDirection(Vector3d.UnitY), sample.RiderPose.TransformDirection(Vector3d.UnitZ));
            double fittedSpeed = actual.ParameterSpeed * v;
            double tangentAcceleration = actual.ParameterSpeed * Vector3d.Dot(sample.WorldAcceleration, referenceFrame.Forward)
                + Vector3d.Dot(actual.Tangent, jet.SecondDerivative) * v * v;
            HeartlineForceSample fitted = HeartlineForceEvaluator.Evaluate(track,
                new(sample.ElapsedSeconds, station, fittedSpeed, tangentAcceleration, default), gravity, side);
            double roll = track.Banking.Evaluate(station, side).FirstDerivative * fittedSpeed;

            positionError = System.Math.Max(positionError, (fitted.BankedFrame.Position - referenceFrame.Position).Length);
            angleError = System.Math.Max(angleError, HeartlineFrameMath.Compare(referenceFrame, fitted.BankedFrame).Frame);
            curvatureError = System.Math.Max(curvatureError, (actual.CurvatureVector - sample.WorldCurvaturePerMetre).Length);
            speedError = System.Math.Max(speedError, System.Math.Abs(fittedSpeed - v));
            rollError = System.Math.Max(rollError, System.Math.Abs(roll - sample.RollRateRadiansPerSecond));
            forceError = System.Math.Max(forceError, (fitted.TrackSpecificForce - sample.RiderSpecificForce).Length);
            stationError = System.Math.Max(stationError, System.Math.Abs(station - u));
        }
        return new(positionError, angleError, curvatureError, speedError, rollError, forceError, stationError, samples.Count);
    }

    private sealed class Span(InverseHeartlineSample start, InverseHeartlineSample end)
    {
        internal InverseHeartlineSample Start { get; } = start;
        internal InverseHeartlineSample End { get; } = end;
        internal double Width { get; } = end.StationMetres - start.StationMetres;

        internal ScalarJet Bank(double station)
        {
            double first = Start.RollRateRadiansPerSecond / Start.SpeedMetresPerSecond;
            double last = End.RollRateRadiansPerSecond / End.SpeedMetresPerSecond;
            double t = (station - Start.StationMetres) / Width;
            double delta = End.BankRadians - Start.BankRadians;
            double b = first * Width;
            double c = 3 * delta - (first * 2 + last) * Width;
            double d = -2 * delta + (first + last) * Width;
            double angle = station == End.StationMetres ? End.BankRadians : Start.BankRadians + t * (b + t * (c + t * d));
            double slope = station == End.StationMetres ? last : first + t * (2 * c + 3 * t * d) / Width;
            return new(angle, slope, (2 * c + 6 * t * d) / Width / Width, derivativeOrder: 2);
        }
    }
}
