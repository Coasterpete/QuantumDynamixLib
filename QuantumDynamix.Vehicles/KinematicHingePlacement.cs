using System;
using System.Collections.Generic;
using System.Threading;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Vehicles;

/// <summary>A point fixed in the child body and its desired world position, both in metres.</summary>
public readonly record struct KinematicGuideTarget(Vector3d ChildLocalPoint, Vector3d WorldPoint);

/// <summary>Evidence from fitting one bounded revolute attachment.</summary>
/// <param name="Status">Placement outcome. An unresolved local fit supplies no pose.</param>
/// <param name="ChildWorldPose">Pose satisfying the pivot, axis, limits and guide residual checks.</param>
/// <param name="AngleRadians">Accepted angle about the parent attachment's local +X.</param>
/// <param name="MaximumGuideResidualMetres">Largest distance from a fitted child point to its target.</param>
/// <param name="Evaluations">Model evaluation count from the bounded optimizer.</param>
public readonly record struct KinematicHingeResult(ArticulatedPlacementStatus Status, RigidPose3d? ChildWorldPose,
    double? AngleRadians, double? MaximumGuideResidualMetres, int Evaluations);

/// <summary>Places one rigid child by fitting guides about an explicitly authored hinge.</summary>
/// <remarks>Orient the parent and child attachment frames to express a yaw, pitch or roll axis along
/// attachment +X. A fitted pose can supply another attachment's world frame in an acyclic rig.
/// Each call follows one caller-selected local branch and checks the stored world pose. Shared-child
/// or loop closure needs a coupled fit with all incident pivots included.</remarks>
public static class KinematicHingePlacement
{
    // Two known spherical pins (for example the preceding and following
    // bogie centres) leave only roll about the joining chord. The authored
    // frames define zero roll. Their +X axes must point to the second pin.
    // Include both attachments in final world-space admission, even though
    // the optimizer needs only the remaining off-axis guides.
    internal static KinematicHingeResult FitBetweenPins(RigidPose3d worldPin, RigidPose3d localPin,
        KinematicGuideTarget secondPin, IReadOnlyList<KinematicGuideTarget> guides,
        double minimum, double maximum, double seed, double tolerance, CancellationToken token = default)
    {
        if (!double.IsFinite(tolerance) || tolerance <= 0) { throw new ArgumentOutOfRangeException(nameof(tolerance)); }
        if (token.IsCancellationRequested) { return new(ArticulatedPlacementStatus.Cancelled, null, null, null, 0); }
        Vector3d local = localPin.InverseTransformPoint(secondPin.ChildLocalPoint);
        Vector3d world = worldPin.InverseTransformPoint(secondPin.WorldPoint);
        if (local.Length <= tolerance || world.Length <= tolerance)
        { return new(ArticulatedPlacementStatus.Ambiguous, null, null, null, 0); }
        if (local.X <= 0 || world.X <= 0 || System.Math.Abs(local.Length - world.Length) > tolerance
            || new Vector3d(0, local.Y, local.Z).Length > tolerance
            || new Vector3d(0, world.Y, world.Z).Length > tolerance)
        { return new(ArticulatedPlacementStatus.Unresolved, null, null, null, 0); }

        var fitted = Fit(worldPin, localPin, guides, minimum, maximum, seed, tolerance, cancellationToken: token);
        if (fitted.ChildWorldPose is not { } pose) { return fitted; }
        double error = (pose.TransformPoint(secondPin.ChildLocalPoint) - secondPin.WorldPoint).Length;
        if (error > tolerance) { return new(ArticulatedPlacementStatus.Unresolved, null, null, error, fitted.Evaluations); }
        return fitted with { MaximumGuideResidualMetres = System.Math.Max(error, fitted.MaximumGuideResidualMetres!.Value) };
    }

    /// <summary>Fits one angle within the supplied mechanical limits, keeping the pivot and hinge axis closed.</summary>
    /// <param name="parentWorldAttachment">Parent pivot and zero-angle frame in world coordinates.</param>
    /// <param name="childLocalAttachment">Child pivot and zero-angle frame in child coordinates.</param>
    /// <param name="targets">At least one guide target with leverage about the hinge axis.</param>
    /// <param name="minimumAngleRadians">Lower mechanical limit of the selected branch.</param>
    /// <param name="maximumAngleRadians">Upper mechanical limit, less than one turn above the lower limit.</param>
    /// <param name="initialAngleRadians">Seed within the selected branch, usually the previous accepted angle.</param>
    /// <param name="positionToleranceMetres">Largest admitted pivot closure and point residual, in metres.</param>
    /// <param name="options">Finite work and accuracy controls for the existing local optimizer.</param>
    /// <param name="cancellationToken">Cancellation observed during the solve.</param>
    public static KinematicHingeResult Fit(RigidPose3d parentWorldAttachment, RigidPose3d childLocalAttachment,
        IReadOnlyList<KinematicGuideTarget> targets, double minimumAngleRadians, double maximumAngleRadians,
        double initialAngleRadians, double positionToleranceMetres, NonlinearOptimizationOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        parentWorldAttachment.Validate(nameof(parentWorldAttachment));
        childLocalAttachment.Validate(nameof(childLocalAttachment));
        ArgumentNullException.ThrowIfNull(targets);
        if (targets.Count == 0 || !double.IsFinite(minimumAngleRadians) || !double.IsFinite(maximumAngleRadians)
            || !(maximumAngleRadians > minimumAngleRadians) || maximumAngleRadians - minimumAngleRadians >= 2 * System.Math.PI
            || !double.IsFinite(initialAngleRadians) || initialAngleRadians < minimumAngleRadians || initialAngleRadians > maximumAngleRadians
            || !double.IsFinite(positionToleranceMetres) || !(positionToleranceMetres > 0))
        { throw new ArgumentException("Supply guide targets, a finite hinge branch and a positive position tolerance."); }

        if (cancellationToken.IsCancellationRequested) { return new(ArticulatedPlacementStatus.Cancelled, null, null, null, 0); }
        int count = targets.Count;
        var guides = new (KinematicGuideTarget Point, Vector3d ChildOffset, Vector3d ParentOffset)[count];
        double scale = 0;
        for (int i = 0; i < count; i++)
        {
            KinematicGuideTarget point = targets[i];
            Vector3d childOffset = childLocalAttachment.InverseTransformPoint(point.ChildLocalPoint);
            Vector3d parentOffset = parentWorldAttachment.InverseTransformPoint(point.WorldPoint);
            guides[i] = (point, childOffset, parentOffset);
            scale = System.Math.Max(scale, new Vector3d(0, childOffset.Y, childOffset.Z).Length);
        }
        if (scale <= positionToleranceMetres) { return new(ArticulatedPlacementStatus.Ambiguous, null, null, null, 0); }

        var problem = new NonlinearOptimizationProblem([new(1, minimumAngleRadians, maximumAngleRadians)],
            checked(3 * count), 0, 0,
            (angle, residual, _, _) =>
            {
                Quaterniond rotation = Quaterniond.FromAxisAngle(Vector3d.UnitX, angle[0]);
                for (int i = 0; i < count; i++)
                {
                    Vector3d r = (rotation.Rotate(guides[i].ChildOffset) - guides[i].ParentOffset) / scale;
                    (residual[3 * i], residual[3 * i + 1], residual[3 * i + 2]) = (r.X, r.Y, r.Z);
                }
                return true;
            },
            (angle, derivative, _, _) =>
            {
                Quaterniond rotation = Quaterniond.FromAxisAngle(Vector3d.UnitX, angle[0]);
                for (int i = 0; i < count; i++)
                {
                    Vector3d d = Vector3d.Cross(Vector3d.UnitX, rotation.Rotate(guides[i].ChildOffset)) / scale;
                    (derivative[3 * i], derivative[3 * i + 1], derivative[3 * i + 2]) = (d.X, d.Y, d.Z);
                }
                return true;
            });
        // For one full-leverage guide the scaled gradient is sin(angle error).
        // Limit default stationarity to the corresponding small-angle guide budget.
        // Multiple guides can cancel, so the world-space checks remain mandatory.
        options ??= new NonlinearOptimizationOptions
        {
            GradientTolerance = System.Math.Clamp(positionToleranceMetres / scale, double.Epsilon, 1e-8)
        };
        var fit = NonlinearOptimizer.Minimize(problem, [[initialAngleRadians]], options, cancellationToken);
        if (fit.Status == NonlinearOptimizationStatus.Cancelled)
        { return new(ArticulatedPlacementStatus.Cancelled, null, null, null, fit.Evaluations); }
        if (fit.Status != NonlinearOptimizationStatus.Converged || fit.Variables is not { } solved
            || solved[0] < minimumAngleRadians || solved[0] > maximumAngleRadians)
        { return new(ArticulatedPlacementStatus.Unresolved, null, null, null, fit.Evaluations); }

        Quaterniond orientation = (parentWorldAttachment.Orientation * Quaterniond.FromAxisAngle(Vector3d.UnitX, solved[0])
            * childLocalAttachment.Orientation.Conjugated()).Normalized();
        var pose = new RigidPose3d(parentWorldAttachment.Position - orientation.Rotate(childLocalAttachment.Position), orientation);
        double maximumResidual = 0;
        foreach (var (point, _, _) in guides)
        { maximumResidual = System.Math.Max(maximumResidual, (pose.TransformPoint(point.ChildLocalPoint) - point.WorldPoint).Length); }
        if (maximumResidual > positionToleranceMetres
            || (pose.TransformPoint(childLocalAttachment.Position) - parentWorldAttachment.Position).Length > positionToleranceMetres)
        { return new(ArticulatedPlacementStatus.Unresolved, null, null, maximumResidual, fit.Evaluations); }
        return new(ArticulatedPlacementStatus.Complete, pose, solved[0], maximumResidual, fit.Evaluations);
    }
}
