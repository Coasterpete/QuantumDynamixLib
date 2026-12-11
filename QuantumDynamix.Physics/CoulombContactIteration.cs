using System;
using System.Collections.Generic;
using QuantumDynamix.Math;

namespace QuantumDynamix.Physics;

/// <summary>Numerical and material controls for the rigid stationary-rail Coulomb contact path.</summary>
/// <remarks>The same supplied coefficient defines the static impulse disk and the sliding limit.
/// This discrete model holds all contact frames fixed during the physical impulse solve.</remarks>
public sealed class CoulombFrictionSettings
{
    /// <summary>Gets the dimensionless Coulomb coefficient for all supplied contact pairs.</summary>
    public double Coefficient { get; }

    /// <summary>Gets the maximum number of coupled normal/tangential iterations.</summary>
    public int MaximumIterations { get; }

    /// <summary>Creates controls with a caller-supplied coefficient and a bounded iteration count.</summary>
    /// <param name="coefficient">Finite nonnegative dimensionless coefficient.</param>
    /// <param name="maximumIterations">Positive number of coupled iterations.</param>
    public CoulombFrictionSettings(double coefficient, int maximumIterations = 160)
    {
        if (coefficient < 0 || !double.IsFinite(coefficient)) { throw new ArgumentOutOfRangeException(nameof(coefficient)); }
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumIterations);
        Coefficient = coefficient;
        MaximumIterations = maximumIterations;
    }
}

internal static class CoulombContactIteration
{
    internal static (ContactConstraintSolve Normal, Vector3d[] Tangents) Solve(MultibodySystem dynamics,
        MultibodyState state, IReadOnlyList<WheelRailContactSample> contacts, double[] free,
        double[,] normalRows, double[] normalTargets, int equalities,
        Func<double[], ContactConstraintSolve> solveNormal, ContactSolverSettings settings,
        CoulombFrictionSettings friction)
    {
        var arms = new Vector3d[contacts.Count];
        var axes = new (Vector3d First, Vector3d Second)[contacts.Count];
        var sticking = new bool[contacts.Count];
        var tangents = new Vector3d[contacts.Count];
        var next = new Vector3d[contacts.Count];
        var shifted = new double[free.Length];
        double inverseMassTrace = 0;
        for (int i = 0; i < contacts.Count; i++)
        {
            WheelRailContactSample contact = contacts[i];
            RigidBodyState body = state.Bodies[contact.BodyIndex];
            Vector3d normal = contact.Normal;
            arms[i] = contact.WheelPoint - body.Pose.Position;
            (Vector3d one, Vector3d two) = TangentAxes(normal);
            axes[i] = (one, two);
            RigidBodyMassProperties mass = dynamics.Bodies[contact.BodyIndex];
            Vector3d angularOne = body.Pose.InverseTransformDirection(Vector3d.Cross(arms[i], one));
            Vector3d angularTwo = body.Pose.InverseTransformDirection(Vector3d.Cross(arms[i], two));
            inverseMassTrace += 2 / mass.Mass
                + Vector3d.Dot(angularOne, mass.SolveBodyInertia(angularOne))
                + Vector3d.Dot(angularTwo, mass.SolveBodyInertia(angularTwo));
        }
        double descentScale = 1 / inverseMassTrace;
        if (!(descentScale > 0) || !double.IsFinite(descentScale))
        {
            throw new ArithmeticException("Tangential effective mass is not representable.");
        }

        double residual = double.PositiveInfinity;
        for (int iteration = 0; iteration < friction.MaximumIterations; iteration++)
        {
            Array.Copy(free, shifted, free.Length);
            for (int i = 0; i < contacts.Count; i++)
            {
                int bodyIndex = contacts[i].BodyIndex;
                RigidBodyMassProperties mass = dynamics.Bodies[bodyIndex];
                RigidBodyState body = state.Bodies[bodyIndex];
                Vector3d linearChange = tangents[i] / mass.Mass;
                Vector3d angularImpulse = body.Pose.InverseTransformDirection(Vector3d.Cross(arms[i], tangents[i]));
                Vector3d angularChange = mass.SolveBodyInertia(angularImpulse);
                Add(6 * bodyIndex, linearChange);
                Add(6 * bodyIndex + 3, angularChange);
            }

            ContactConstraintSolve normal = solveNormal(shifted);
            bool resolved = true;
            residual = 0;
            for (int i = 0; i < contacts.Count; i++)
            {
                WheelRailContactSample contact = contacts[i];
                int offset = 6 * contact.BodyIndex;
                Vector3d linear = ConstraintAssembly.Get(normal.Values, offset);
                Vector3d angular = state.Bodies[contact.BodyIndex].Pose.TransformDirection(
                    ConstraintAssembly.Get(normal.Values, offset + 3));
                Vector3d pointVelocity = linear + Vector3d.Cross(angular, arms[i]);
                Vector3d slip = ProjectTangent(pointVelocity, contact.Normal);
                double limit = friction.Coefficient * System.Math.Max(0, normal.Multipliers[equalities + i]);
                if (!double.IsFinite(limit)) { throw new ArithmeticException("Coulomb impulse limit exceeds finite range."); }
                double speed = slip.Length;
                sticking[i] = limit > 0 && speed <= settings.VelocityTolerance;
                Vector3d impulse = tangents[i];
                double localError = limit == 0 ? impulse.Length
                    : speed <= settings.VelocityTolerance ? System.Math.Max(0, impulse.Length - limit)
                    : (impulse + limit * (slip / speed)).Length;
                // Project a tangential velocity descent step onto the disk given by the current
                // normal reaction. Recompute all normal and joint impulses after changing that step.
                Vector3d trial = ProjectTangent(impulse - descentScale * slip, contact.Normal);
                double size = trial.Length;
                next[i] = limit == 0 ? default : size > limit ? limit * (trial / size) : trial;
                localError = System.Math.Max(localError, (next[i] - impulse).Length);
                residual = System.Math.Max(residual, localError);
                resolved &= limit == 0 ? impulse == Vector3d.Zero : localError <= settings.ImpulseTolerance;
            }
            if (resolved)
            {
                ValidateReactionRank(normal.Values);
                return (normal, tangents);
            }
            (tangents, next) = (next, tangents);
        }
        throw new ContactSolveException(ContactSolveFailure.ActiveSetLimit, "Coupled Coulomb impulses",
            "The tangential stick/slip residual did not meet the impulse tolerance (N*s).",
            iterations: friction.MaximumIterations, residual: residual);

        void Add(int offset, Vector3d change)
        {
            shifted[offset] += change.X;
            shifted[offset + 1] += change.Y;
            shifted[offset + 2] += change.Z;
        }

        void ValidateReactionRank(double[] velocity)
        {
            if (!Array.Exists(sticking, value => value)) { return; }
            string stage = "Sticking contact reactions";
            var activeNormal = new List<int>(equalities + contacts.Count);
            double[] rates = ConstrainedLinearAlgebra.Multiply(normalRows, velocity);
            for (int row = 0; row < rates.Length; row++)
            {
                if (row < equalities || System.Math.Abs(rates[row] - normalTargets[row]) <= settings.VelocityTolerance)
                {
                    activeNormal.Add(row);
                }
            }
            int count = activeNormal.Count;
            foreach (bool isSticking in sticking) { if (isSticking) { count = checked(count + 2); } }
            if (count > velocity.Length)
            {
                throw new ContactSolveException(ContactSolveFailure.IndeterminateReactions, stage,
                    "There are more required impulse rows than resolved body velocities.");
            }

            var activeRows = new double[count, velocity.Length];
            int nextRow = 0;
            foreach (int row in activeNormal)
            {
                Array.Copy(normalRows, row * velocity.Length, activeRows, nextRow * velocity.Length, velocity.Length);
                nextRow++;
            }
            for (int i = 0; i < contacts.Count; i++)
            {
                if (!sticking[i]) { continue; }
                int bodyIndex = contacts[i].BodyIndex;
                PutTangent(axes[i].First, bodyIndex, arms[i], nextRow++);
                PutTangent(axes[i].Second, bodyIndex, arms[i], nextRow++);
            }
            try
            {
                var (_, matrix) = ContactConstraintSolve.EffectiveMass(dynamics, activeRows);
                _ = new ConstraintCholesky(matrix, settings.Joints, stage);
            }
            catch (ConstrainedSolveException error)
            {
                throw new ContactSolveException(ContactSolveFailure.IndeterminateReactions, stage,
                    "Bilateral, tight normal and sticking tangential rows cannot resolve separate reactions.",
                    residual: error.Residual, inner: error);
            }

            void PutTangent(Vector3d axis, int bodyIndex, Vector3d arm, int row)
            {
                Vector3d angular = state.Bodies[bodyIndex].Pose.InverseTransformDirection(Vector3d.Cross(arm, axis));
                ContactConstraintSolve.PutRow(activeRows, row, 6 * bodyIndex, axis);
                ContactConstraintSolve.PutRow(activeRows, row, 6 * bodyIndex + 3, angular);
            }
        }
    }

    private static Vector3d ProjectTangent(Vector3d vector, Vector3d normal) =>
        vector - normal * Vector3d.Dot(vector, normal);

    internal static (Vector3d First, Vector3d Second) TangentAxes(Vector3d normal)
    {
        Vector3d basis = System.Math.Abs(normal.X) <= 0.75 ? Vector3d.UnitX : Vector3d.UnitY;
        Vector3d one = Vector3d.Cross(normal, basis).Normalized();
        return (one, Vector3d.Cross(normal, one).Normalized());
    }
}
