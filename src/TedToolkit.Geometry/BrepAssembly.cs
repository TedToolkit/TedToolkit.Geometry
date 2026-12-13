// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/proto_topology/p1/{assembly,owning_topology}.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An ordered collection of placed uses of B-reps and subassemblies. A component can have many uses.</summary>
public sealed class BrepAssembly(string? name = null)
{
    private readonly LinkedList<BrepAssemblyInstance> _instances = new();

    /// <summary>The optional assembly name.</summary>
    public string? Name { get; } = name;

    /// <summary>An application-supplied value associated with this assembly.</summary>
    public ulong UserKey { get; set; }

    /// <summary>The current occurrences in owner-list order.</summary>
    public ImmutableArray<BrepAssemblyInstance> Instances => [.. _instances];

    /// <summary>Appends a body occurrence. A null body represents an empty component slot.</summary>
    public BrepAssemblyInstance AddBody(Brep? body, string? name = null, Frame3d placement = default,
        Vector3d? scale = null, bool mirrored = false) =>
        Append(new(this, body, null, name, placement, scale ?? new(1, 1, 1), mirrored));

    /// <summary>Appends an occurrence of a shared subassembly.</summary>
    public BrepAssemblyInstance AddAssembly(BrepAssembly assembly, string? name = null, Frame3d placement = default,
        Vector3d? scale = null, bool mirrored = false)
    {
        ArgumentNullException.ThrowIfNull(assembly);
        return Append(new(this, null, assembly, name, placement, scale ?? new(1, 1, 1), mirrored));
    }

    private BrepAssemblyInstance Append(BrepAssemblyInstance instance)
    {
        _instances.AddLast(instance.Node);
        return instance;
    }

    /// <summary>Removes an occurrence owned by this assembly, preserving the component and the other occurrences.</summary>
    public bool Remove(BrepAssemblyInstance instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        if (instance.Node.List != _instances)
            return false;
        _instances.Remove(instance.Node);
        instance.Parent = null;
        return true;
    }

    /// <summary>Reverses the direction of traversal while keeping the first occurrence at the head.</summary>
    /// <exception cref="InvalidOperationException">The owner list has no head.</exception>
    public void ReverseInstances()
    {
        var head = _instances.First ?? throw new InvalidOperationException("An empty assembly has no list head.");
        var current = head.Next;
        while (current is not null)
        {
            var next = current.Next;
            _instances.Remove(current);
            _instances.AddAfter(head, current);
            current = next;
        }
    }

    /// <summary>Detaches all direct occurrences. Their component definitions and nested occurrences are retained.</summary>
    public void ClearInstances()
    {
        foreach (var instance in _instances)
            instance.Parent = null;
        _instances.Clear();
    }
}

/// <summary>A placed component occurrence, with one owner while attached.</summary>
public sealed class BrepAssemblyInstance
{
    internal BrepAssemblyInstance(BrepAssembly parent, Brep? body, BrepAssembly? assembly, string? name,
        Frame3d placement, Vector3d scale, bool mirrored)
    {
        Parent = parent;
        Body = body;
        Assembly = assembly;
        Name = name;
        Placement = placement;
        Scale = scale;
        Mirrored = mirrored;
        Node = new(this);
    }

    internal LinkedListNode<BrepAssemblyInstance> Node { get; }

    /// <summary>The current owner. Removing the occurrence clears this reference.</summary>
    public BrepAssembly? Parent { get; internal set; }

    /// <summary>The B-rep component of a body occurrence.</summary>
    public Brep? Body { get; }

    /// <summary>The shared definition of a subassembly occurrence.</summary>
    public BrepAssembly? Assembly { get; }

    /// <summary>The optional occurrence name.</summary>
    public string? Name { get; }

    /// <summary>The component placement frame in its parent's coordinates.</summary>
    public Frame3d Placement { get; }

    /// <summary>The local component scale factors.</summary>
    public Vector3d Scale { get; }

    /// <summary>Whether the occurrence requests a mirrored component.</summary>
    public bool Mirrored { get; }

    /// <summary>Detaches this occurrence from its current owner.</summary>
    public void Detach() => Parent?.Remove(this);
}
