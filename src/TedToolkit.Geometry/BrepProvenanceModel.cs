// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/primitive/primitive_creation/model/attributes.rs for immutable application values.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The slot of a B-rep within a provenance model.</summary>
public readonly record struct BrepModelBodyId(int Index);

/// <summary>A current attachment site, including its stable notification identity within the model.</summary>
public readonly record struct BrepModelAttributeUser(BrepModelBodyId Body, BrepTopologyEntity Entity, int Index, KernelObjectReference Identity);

/// <summary>Holds B-reps and identifies their face, edge, and vertex users of shared application values.</summary>
public sealed class BrepProvenanceModel
{
    private readonly List<BodySlot?> _bodies = [];
    private readonly object _gate = new();

    /// <summary>Creates a model around its first attributed body.</summary>
    public BrepProvenanceModel(BrepProvenance main) => Add(main);

    /// <summary>Identifies the body supplied to the constructor.</summary>
    public static BrepModelBodyId Main => new(0);

    /// <summary>Adds an attributed snapshot in a fresh model namespace.</summary>
    public BrepModelBodyId Add(BrepProvenance snapshot)
    {
        ArgumentNullException.ThrowIfNull(snapshot);
        lock (_gate)
        {
            if (_bodies.Count > 0x03ff_ffff - 2)
                throw new InvalidOperationException("The model has exhausted its body namespaces.");
            var id = new BrepModelBodyId(_bodies.Count);
            var body = snapshot.Body;
            _bodies.Add(new(id, snapshot, Indices(body.Faces.Length), Indices(body.Edges.Length), Indices(body.Vertices.Length)));
            return id;
        }

        static int[] Indices(int count) => Enumerable.Range(0, count).ToArray();
    }

    /// <summary>Reads the current snapshot of a model B-rep.</summary>
    public BrepProvenance GetBody(BrepModelBodyId id)
    {
        lock (_gate)
            return GetSlot(id).Snapshot;
    }

    /// <summary>Finds the live model objects carrying this exact value instance, in body and topology order.</summary>
    public ImmutableArray<BrepModelAttributeUser> GetUsers<T>(T value) where T : class, IBrepProvenance<T>
    {
        ArgumentNullException.ThrowIfNull(value);
        lock (_gate)
        {
            var users = ImmutableArray.CreateBuilder<BrepModelAttributeUser>();
            foreach (var slot in _bodies)
                if (slot is not null && slot.Users.TryGetValue(value, out var local))
                    users.AddRange(local);
            return users.ToImmutable();
        }
    }

    /// <summary>Removes faces from one B-rep and carries surviving users through the new compact topology indices.</summary>
    public void RemoveFaces(BrepModelBodyId id, ReadOnlySpan<BrepFaceId> selection, CancellationToken cancellationToken = default)
    {
        lock (_gate)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var before = GetSlot(id);
            var after = before.Snapshot.RemoveFaces(selection, out var faces, out var edges, out var vertices, cancellationToken);
            var next = new BodySlot(id, after, Remap(before.Faces, faces), Remap(before.Edges, edges), Remap(before.Vertices, vertices));
            cancellationToken.ThrowIfCancellationRequested();
            _bodies[id.Index] = next;
        }

        static int[] Remap(int[] original, int[] sources) => Array.ConvertAll(sources, index => original[index]);
    }

    /// <summary>Takes the attributed snapshot out of the model, releasing only its users from the model's namespaces.</summary>
    public BrepProvenance Take(BrepModelBodyId id)
    {
        lock (_gate)
        {
            var slot = GetSlot(id);
            _bodies[id.Index] = null;
            return slot.Snapshot;
        }
    }

    private BodySlot GetSlot(BrepModelBodyId id) =>
        (uint)id.Index < (uint)_bodies.Count && _bodies[id.Index] is { } slot ? slot :
            throw new ArgumentOutOfRangeException(nameof(id), "The model has no live body at this index.");

    private sealed class BodySlot
    {
        internal readonly BrepProvenance Snapshot;
        internal readonly int[] Faces, Edges, Vertices;
        internal readonly Dictionary<object, List<BrepModelAttributeUser>> Users = new(ReferenceEqualityComparer.Instance);

        internal BodySlot(BrepModelBodyId id, BrepProvenance snapshot, int[] faces, int[] edges, int[] vertices)
        {
            Snapshot = snapshot;
            Faces = faces;
            Edges = edges;
            Vertices = vertices;
            var prefix = ((ulong)id.Index + 2) << 37;
            foreach (var (entity, index, value) in snapshot.ModelAttachments())
            {
                var (type, kind, originalIndex) = entity switch
                {
                    BrepTopologyEntity.Face => (16002L, 2UL, Faces[index]),
                    BrepTopologyEntity.Edge => (16016L, 3UL, Edges[index]),
                    BrepTopologyEntity.Vertex => (16021L, 4UL, Vertices[index]),
                    _ => throw new InvalidOperationException("Unsupported application attribute site."),
                };
                var identity = new KernelObjectReference(type, prefix | (kind << 32) | (uint)originalIndex);
                if (!Users.TryGetValue(value, out var users))
                    Users.Add(value, users = []);
                users.Add(new(id, entity, index, identity));
            }
        }
    }
}

public sealed partial class BrepProvenance
{
    internal IEnumerable<(BrepTopologyEntity Entity, int Index, object Value)> ModelAttachments()
    {
        foreach (var (entity, table) in new[] { (BrepTopologyEntity.Face, _faces), (BrepTopologyEntity.Edge, _edges),
                     (BrepTopologyEntity.Vertex, _vertices) })
        foreach (var (index, attributes) in table.OrderBy(pair => pair.Key))
        foreach (var value in attributes.Values)
            yield return (entity, index, value.ApplicationValue);
    }
}
