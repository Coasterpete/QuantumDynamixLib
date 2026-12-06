using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

namespace QuantumDynamix.Vehicles;

/// <summary>Immutable authoring data for a train's logical components and physical assembly.</summary>
/// <remarks>IDs are caller-supplied and compared with ordinal case-sensitive equality. Each definition
/// category has its own ID scope. Component membership and the physical connector graph are independent.
/// The caller defines body axes and can use right-handed X forward, Y left, Z up for a car.
/// The definition holds no solver state and defers connector graph topology checks to the initializer.</remarks>
public sealed class TrainDefinition
{
    private readonly Dictionary<string, VehicleAttachmentDefinition> attachmentsById;

    /// <summary>Caller-supplied train ID.</summary>
    public string Id { get; }

    /// <summary>Logical components in caller order.</summary>
    public IReadOnlyList<VehicleComponentDefinition> Components { get; }

    /// <summary>Unique physical body definitions in caller order.</summary>
    public IReadOnlyList<VehicleBodyDefinition> Bodies { get; }

    /// <summary>Named body-local attachment frames in caller order.</summary>
    public IReadOnlyList<VehicleAttachmentDefinition> Attachments { get; }

    /// <summary>Physical connectors in caller order.</summary>
    public IReadOnlyList<VehicleConnectorDefinition> Connectors { get; }

    /// <summary>Explicit wheel tread mounts in caller order.</summary>
    public IReadOnlyList<VehicleWheelMount> WheelMounts { get; }

    /// <summary>Copies and validates train definitions and their references.</summary>
    /// <param name="id">Nonblank train ID.</param>
    /// <param name="components">Logical components, which may share body or member references.</param>
    /// <param name="bodies">At least one physical rigid body with explicit mass properties.</param>
    /// <param name="attachments">Named rigid frames expressed relative to their bodies' COMs.</param>
    /// <param name="connectors">Physical joints referencing attachments on distinct bodies.</param>
    /// <param name="wheelMounts">Optional tread mounts referencing wheel components and attachments.</param>
    /// <exception cref="ArgumentNullException">A required input collection or the train ID is null.</exception>
    /// <exception cref="ArgumentException">A definition, identity, reference, pose, or wheel mount is invalid.</exception>
    public TrainDefinition(string id, IEnumerable<VehicleComponentDefinition> components,
        IEnumerable<VehicleBodyDefinition> bodies, IEnumerable<VehicleAttachmentDefinition> attachments,
        IEnumerable<VehicleConnectorDefinition> connectors, IEnumerable<VehicleWheelMount>? wheelMounts = null)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(id);
        Id = id;
        Components = CopyDefinitions(components, component => component.Id, nameof(components));
        Bodies = CopyDefinitions(bodies, body => body.Id, nameof(bodies));
        Attachments = CopyDefinitions(attachments, attachment => attachment.Id, nameof(attachments));
        Connectors = CopyDefinitions(connectors, connector => connector.Id, nameof(connectors));
        WheelMounts = CopyDefinitions(wheelMounts ?? [], mount => mount.WheelId, nameof(wheelMounts));

        if (Bodies.Count == 0) { throw new ArgumentException("Supply at least one physical body.", nameof(bodies)); }
        var bodyIds = new HashSet<string>(Bodies.Select(body => body.Id), StringComparer.Ordinal);
        var componentsById = Components.ToDictionary(component => component.Id, StringComparer.Ordinal);
        attachmentsById = Attachments.ToDictionary(attachment => attachment.Id, StringComparer.Ordinal);

        foreach (VehicleBodyDefinition body in Bodies)
        {
            if (body.MassProperties is null)
            { throw new ArgumentException($"Body '{body.Id}' needs mass properties.", nameof(bodies)); }
        }

        foreach (VehicleComponentDefinition component in Components)
        {
            if (component.BodyId is { } bodyId && !bodyIds.Contains(bodyId))
            { throw new ArgumentException($"Component '{component.Id}' references unknown body '{bodyId}'.", nameof(components)); }
            foreach (string member in component.MemberIds)
            {
                if (!componentsById.ContainsKey(member))
                { throw new ArgumentException($"Component '{component.Id}' references unknown member '{member}'.", nameof(components)); }
            }
        }

        foreach (VehicleAttachmentDefinition attachment in Attachments)
        {
            if (!bodyIds.Contains(attachment.BodyId) || attachment.LocalPose.Orientation == default)
            { throw new ArgumentException($"Attachment '{attachment.Id}' needs an existing body and valid local pose.", nameof(attachments)); }
        }

        foreach (VehicleConnectorDefinition connector in Connectors)
        {
            if (!Enum.IsDefined(connector.Kind)
                || connector.AttachmentAId is null || !attachmentsById.TryGetValue(connector.AttachmentAId, out var a)
                || connector.AttachmentBId is null || !attachmentsById.TryGetValue(connector.AttachmentBId, out var b)
                || a.BodyId == b.BodyId)
            { throw new ArgumentException($"Connector '{connector.Id}' needs a valid kind and attachments on distinct bodies.", nameof(connectors)); }
        }

        foreach (VehicleWheelMount mount in WheelMounts)
        {
            if (!componentsById.TryGetValue(mount.WheelId, out var wheel) || wheel.Kind != VehicleComponentKind.Wheel
                || mount.AttachmentId is null || !attachmentsById.TryGetValue(mount.AttachmentId, out var attachment)
                || (wheel.BodyId is { } bodyId && bodyId != attachment.BodyId) || mount.Tread is null)
            { throw new ArgumentException($"Tread mount for wheel '{mount.WheelId}' needs a wheel, a compatible attachment, and geometry.", nameof(wheelMounts)); }
        }
    }

    /// <summary>Retrieves a named attachment in its owning body's COM frame.</summary>
    /// <param name="attachmentId">Nonblank attachment ID.</param>
    /// <returns>The attachment definition, including its owning body ID and local pose (m and a rotation).</returns>
    /// <exception cref="ArgumentException">The ID is blank.</exception>
    /// <exception cref="KeyNotFoundException">The attachment ID is unknown.</exception>
    public VehicleAttachmentDefinition GetAttachment(string attachmentId)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(attachmentId);
        return attachmentsById[attachmentId];
    }

    private static ReadOnlyCollection<T> CopyDefinitions<T>(IEnumerable<T> source, Func<T, string> getId,
        string parameterName) where T : class
    {
        ArgumentNullException.ThrowIfNull(source, parameterName);
        T[] copy = source.ToArray();
        var ids = new HashSet<string>(StringComparer.Ordinal);
        foreach (T item in copy)
        {
            if (item is null) { throw new ArgumentException("A definition is null.", parameterName); }
            string id = getId(item);
            if (string.IsNullOrWhiteSpace(id) || !ids.Add(id))
            { throw new ArgumentException($"Definition ID '{id}' is blank or duplicated.", parameterName); }
        }

        return Array.AsReadOnly(copy);
    }
}
