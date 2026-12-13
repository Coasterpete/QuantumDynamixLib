using System;

namespace QuantumDynamix.Track;

/// <summary>Category of geometry defect or unresolved validation.</summary>
public enum RailDiagnosticCode
{
    /// <summary>A required sided derivative is unavailable.</summary>
    UnavailableDerivative,
    /// <summary>The centreline speed failed the regularity check.</summary>
    SingularCenterline,
    /// <summary>The section axes cannot be resolved.</summary>
    SingularSectionFrame,
    /// <summary>The section boundary has an unresolved tangent.</summary>
    DegenerateProfile,
    /// <summary>The swept area vector failed its regularity check.</summary>
    SingularSweep,
    /// <summary>Sided position values disagree at the join.</summary>
    PositionDiscontinuity,
    /// <summary>Sided station derivative values disagree at the join.</summary>
    StationDerivativeDiscontinuity,
    /// <summary>Sided station second derivative values disagree at the join.</summary>
    StationSecondDerivativeDiscontinuity,
    /// <summary>Sided tangent values disagree at the join.</summary>
    TangentDiscontinuity,
    /// <summary>Sided curvature values disagree at the join.</summary>
    CurvatureDiscontinuity,
    /// <summary>Sided section orientation values disagree at the join.</summary>
    SectionOrientationDiscontinuity,
    /// <summary>Sided section rate values disagree at the join.</summary>
    SectionRateDiscontinuity,
    /// <summary>Measured spacing disagrees with the supplied profile.</summary>
    SpacingMismatch,
    /// <summary>The rail positions are indistinguishable at the tested station.</summary>
    CoincidentRails,
    /// <summary>A numerical check failed. No successful result can be inferred.</summary>
    NumericalFailure,
    /// <summary>Adaptive validation exhausted its sampling budget.</summary>
    SamplingLimit,
    /// <summary>Sided profile values disagree at the join.</summary>
    ProfileDiscontinuity,
    /// <summary>The rail definitions cannot be used together.</summary>
    IncompatibleArrangement
}

/// <summary>A located failure or unresolved validation. Residual units are stated in Message.</summary>
public sealed record RailDiagnostic(RailDiagnosticCode Code, string? RailId, double HeartlineStation,
    string Message, double? Residual = null, string? RelatedRailId = null);

/// <summary>A geometric query cannot supply its requested result; the input definition is never repaired.</summary>
public sealed class RailGeometryException : InvalidOperationException
{
    /// <summary>Explanation of a failed check when available.</summary>
    public RailDiagnostic Diagnostic { get; }
    internal RailGeometryException(RailDiagnostic diagnostic) : base(diagnostic.Message) { Diagnostic = diagnostic; }
}

/// <summary>Explicit caller acceptance controls. No physical engineering tolerance is assumed.
/// Sampling controls bound an adaptive inspection, not a continuous-domain certificate.</summary>
public sealed class RailValidationSettings
{
    /// <summary>Maximum positional residual in metres.</summary>
    public double PositionTolerance { get; }
    /// <summary>Angular discrepancy limit in radians.</summary>
    public double AngularTolerance { get; }
    /// <summary>Curvature discrepancy limit per metre.</summary>
    public double CurvatureTolerance { get; }
    /// <summary>Tolerance on derivatives with respect to heartline metres.</summary>
    public double StationDerivativeTolerance { get; }
    /// <summary>Minimum admitted rail length per metre of heartline.</summary>
    public double MinimumSpeedRatio { get; }
    /// <summary>Lower norm limit for the projected section reference direction.</summary>
    public double MinimumFrameProjection { get; }
    /// <summary>Sampling count for each smooth interval.</summary>
    public int SamplesPerSpan { get; }
    /// <summary>Subdivision depth limit per branch.</summary>
    public int MaximumDepth { get; }
    /// <summary>Upper limit on function evaluations.</summary>
    public int MaximumEvaluations { get; }
    /// <summary>Dimensionless threshold for adaptive geometric sampling.</summary>
    public double SamplingRelativeTolerance { get; }
    /// <summary>Angular threshold for sampling refinement in radians.</summary>
    public double SamplingAngularTolerance { get; }

    /// <summary>Sets geometric discrepancy limits and finite adaptive sampling budgets.</summary>
    public RailValidationSettings(double positionTolerance, double angularTolerance, double curvatureTolerance,
        double stationDerivativeTolerance, double minimumSpeedRatio, double minimumFrameProjection,
        int samplesPerSpan = 8, int maximumDepth = 8, int maximumEvaluations = 100000,
        double samplingRelativeTolerance = 0.05, double samplingAngularTolerance = 0.1)
    {
        foreach (double value in new[] { positionTolerance, angularTolerance, curvatureTolerance, stationDerivativeTolerance,
            minimumFrameProjection, samplingRelativeTolerance, samplingAngularTolerance })
        {
            if (!double.IsFinite(value) || value <= 0) { throw new ArgumentOutOfRangeException(nameof(positionTolerance), "Tolerances must be positive and finite."); }
        }
        if (!double.IsFinite(minimumSpeedRatio) || minimumSpeedRatio < 0 || minimumFrameProjection >= 1
            || angularTolerance >= System.Math.PI || samplingAngularTolerance >= System.Math.PI
            || samplesPerSpan < 1 || maximumDepth < 0 || maximumEvaluations < 3)
        { throw new ArgumentOutOfRangeException(nameof(minimumSpeedRatio), "Invalid geometric or sampling control."); }
        PositionTolerance = positionTolerance;
        AngularTolerance = angularTolerance;
        CurvatureTolerance = curvatureTolerance;
        StationDerivativeTolerance = stationDerivativeTolerance;
        MinimumSpeedRatio = minimumSpeedRatio;
        MinimumFrameProjection = minimumFrameProjection;
        SamplesPerSpan = samplesPerSpan;
        MaximumDepth = maximumDepth;
        MaximumEvaluations = maximumEvaluations;
        SamplingRelativeTolerance = samplingRelativeTolerance;
        SamplingAngularTolerance = samplingAngularTolerance;
    }
}
