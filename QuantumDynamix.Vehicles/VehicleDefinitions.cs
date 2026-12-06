using System;
using System.Collections.Generic;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Physics;

namespace QuantumDynamix.Vehicles;

/// <summary>Role of a logical component in a train definition.</summary>
public enum VehicleComponentKind
{
    /// <summary>A car.</summary>
    Car,
    /// <summary>A bogie, which can be referenced by more than one car.</summary>
    Bogie,
    /// <summary>An axle or axle grouping.</summary>
    Axle,
    /// <summary>A grouping for wheels and their mounts.</summary>
    WheelAssembly,
    /// <summary>A wheel, optionally referenced by a tread mount.</summary>
    Wheel
}

/// <summary>A logical vehicle component with optional physical body and direct member references.</summary>
/// <remarks>Logical components contribute no mass or state. Multiple components can refer to one
/// physical body or share a logical member. Membership contributes no mechanical connection.</remarks>
public sealed class VehicleComponentDefinition
{
    /// <summary>Component ID, compared using ordinal case-sensitive equality within the train.</summary>
    public string Id { get; }

    /// <summary>Logical role of this component.</summary>
    public VehicleComponentKind Kind { get; }

    /// <summary>Optional ID of the physical body associated with this component.</summary>
    public string? BodyId { get; }

    /// <summary>Direct logical member IDs, copied in caller order.</summary>
    public IReadOnlyList<string> MemberIds { get; }

    /// <summary>Defines a logical component and its references.</summary>
    /// <param name="id">Nonblank component ID.</param>
    /// <param name="kind">An existing logical component role.</param>
    /// <param name="bodyId">ID of an associated body, or null for a purely logical component.</param>
    /// <param name="memberIds">Distinct, nonblank member IDs. Null supplies an empty list.</param>
    /// <exception cref="ArgumentException">An ID is blank or a member is duplicated or refers to itself.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The role is undefined.</exception>
    public VehicleComponentDefinition(string id, VehicleComponentKind kind, string? bodyId = null,
        IEnumerable<string>? memberIds = null)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        if (!Enum.IsDefined(kind)) { throw new ArgumentOutOfRangeException(nameof(kind)); }
        if (bodyId is not null) { ArgumentException.ThrowIfNullOrWhiteSpace(bodyId); }
        string[] members = memberIds?.ToArray() ?? [];
        var seen = new HashSet<string>(StringComparer.Ordinal) { id };
        foreach (string member in members)
        {
            if (string.IsNullOrWhiteSpace(member) || !seen.Add(member))
            { throw new ArgumentException($"Component '{id}' has an invalid, duplicate, or self member ID.", nameof(memberIds)); }
        }

        Id = id;
        Kind = kind;
        BodyId = bodyId;
        MemberIds = Array.AsReadOnly(members);
    }
}

/// <summary>One physical rigid body, contributing one mass, tensor, and state to the assembled train.</summary>
/// <param name="Id">Nonblank physical body ID, unique among train bodies.</param>
/// <param name="MassProperties">Caller-supplied positive finite mass (kg) and symmetric positive-definite
/// inertia about the COM, expressed in body coordinates (kg·m²). Include the mass and inertia of items
/// rigidly represented by this body and exclude components represented by separate bodies.</param>
/// <remarks>Validated when included in a <see cref="TrainDefinition"/>.</remarks>
public sealed record VehicleBodyDefinition(string Id, RigidBodyMassProperties MassProperties);

/// <summary>A named rigid frame attached to a physical body's center-of-mass frame.</summary>
/// <param name="Id">Nonblank attachment ID, unique among train attachments.</param>
/// <param name="BodyId">ID of the attachment's physical body.</param>
/// <param name="LocalPose">Offset from the COM (m) and rotation mapping attachment directions into
/// body coordinates. Use <see cref="RigidPose3d.Identity"/> for a coincident aligned frame.</param>
/// <remarks>Validated when included in a <see cref="TrainDefinition"/>.</remarks>
public sealed record VehicleAttachmentDefinition(string Id, string BodyId, RigidPose3d LocalPose);

/// <summary>Supported ideal bilateral connector configurations.</summary>
public enum VehicleConnectorKind
{
    /// <summary>Coincident attachment origins with all three relative rotations free.</summary>
    Spherical,
    /// <summary>Coincident attachment origins with directed local +X axes aligned and axial spin free.</summary>
    Revolute
}

/// <summary>A physical joint between two named attachments on distinct bodies.</summary>
/// <param name="Id">Nonblank connector ID, unique among train connectors.</param>
/// <param name="Kind">The bilateral joint configuration.</param>
/// <param name="AttachmentAId">Reference attachment for the relative orientation and angular velocity.</param>
/// <param name="AttachmentBId">Attachment whose motion is specified relative to A.</param>
/// <remarks>A and B define the sign and reference frame even if initialization traverses B to A.
/// Validated when included in a <see cref="TrainDefinition"/>.</remarks>
public sealed record VehicleConnectorDefinition(string Id, VehicleConnectorKind Kind,
    string AttachmentAId, string AttachmentBId);

/// <summary>Mounts an explicit crowned tread to a physical body through a named attachment.</summary>
/// <param name="WheelId">ID of a logical component with the <see cref="VehicleComponentKind.Wheel"/> role.
/// Each wheel can have at most one tread mount.</param>
/// <param name="AttachmentId">Tread frame ID. The frame origin is the tread center and its local +X is the axle.</param>
/// <param name="Tread">Owner-supplied crown geometry in metres.</param>
/// <remarks>A mount adds geometry only. The owning body comes from the attachment. When a wheel runs on a
/// bearing, the caller specifies the intended relationship between the tread and bearing axes.
/// Validated when included in a <see cref="TrainDefinition"/>.</remarks>
public sealed record VehicleWheelMount(string WheelId, string AttachmentId, CrownedWheelTread Tread);

/// <summary>Caller-supplied initial relative kinematics for one connector.</summary>
public sealed class VehicleConnectorInitialState
{
    /// <summary>ID of the connector to initialize.</summary>
    public string ConnectorId { get; }

    /// <summary>Configuration that must match the connector definition.</summary>
    public VehicleConnectorKind Kind { get; }

    /// <summary>Unit rotation mapping directions from attachment B to attachment A.</summary>
    public Quaterniond OrientationBInA { get; }

    /// <summary>Angular velocity of B relative to A, expressed in attachment A (rad/s).</summary>
    public Vector3d RelativeAngularVelocityInA { get; }

    private VehicleConnectorInitialState(string connectorId, VehicleConnectorKind kind,
        Quaterniond orientationBInA, Vector3d relativeAngularVelocityInA)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(connectorId);
        ConnectorId = connectorId;
        Kind = kind;
        OrientationBInA = orientationBInA;
        RelativeAngularVelocityInA = relativeAngularVelocityInA;
    }

    /// <summary>Specifies the initial free orientation and relative angular velocity of a spherical connector.</summary>
    /// <param name="connectorId">Nonblank ID of a spherical connector.</param>
    /// <param name="orientationBInA">Nonzero quaternion mapping attachment B directions into attachment A.
    /// The quaternion is normalized.</param>
    /// <param name="relativeAngularVelocityInA">Angular velocity of B relative to A, in A coordinates (rad/s).</param>
    /// <returns>The connector's initial kinematics.</returns>
    /// <exception cref="ArgumentException">The ID is blank or the orientation is zero.</exception>
    public static VehicleConnectorInitialState Spherical(string connectorId, Quaterniond orientationBInA,
        Vector3d relativeAngularVelocityInA)
    {
        if (orientationBInA == default) { throw new ArgumentException("Supply a nonzero orientation.", nameof(orientationBInA)); }
        return new(connectorId, VehicleConnectorKind.Spherical, orientationBInA.Normalized(), relativeAngularVelocityInA);
    }

    /// <summary>Specifies the relative axial orientation and spin of a revolute connector.</summary>
    /// <param name="connectorId">Nonblank ID of a revolute connector.</param>
    /// <param name="phaseRadians">Finite relative angle of B about A's local +X, right-hand positive (rad).
    /// Periodic orientations encode no accumulated turns.</param>
    /// <param name="rateRadiansPerSecond">Finite relative rate of B about A's local +X (rad/s).</param>
    /// <returns>The connector's initial kinematics.</returns>
    /// <exception cref="ArgumentException">The ID is blank.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle or rate is nonfinite.</exception>
    public static VehicleConnectorInitialState Revolute(string connectorId, double phaseRadians, double rateRadiansPerSecond)
    {
        if (!double.IsFinite(rateRadiansPerSecond)) { throw new ArgumentOutOfRangeException(nameof(rateRadiansPerSecond)); }
        return new(connectorId, VehicleConnectorKind.Revolute, Quaterniond.FromAxisAngle(Vector3d.UnitX, phaseRadians),
            new Vector3d(rateRadiansPerSecond, 0, 0));
    }
}
