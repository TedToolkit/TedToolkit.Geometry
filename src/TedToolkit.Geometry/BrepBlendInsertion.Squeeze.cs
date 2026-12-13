// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts insertion/geometry/edits.rs::brep_squeeze_edge and topology/brep/p3.rs::squeeze_edge.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry;

/// <summary>An edge or vertex in a particular insertion body and context.</summary>
public sealed class BrepInsertionEntity<TId> where TId : struct
{
    internal BrepInsertionEntity(KernelGeometryContext context, BrepInsertionBody role, Brep body, TId id,
        KernelObjectReference identity) => (Context, Role, Body, Id, Identity) = (context, role, body, id, identity);
    internal KernelGeometryContext Context { get; }
    /// <summary>The role of the captured snapshot.</summary>
    public BrepInsertionBody Role { get; }
    /// <summary>The snapshot that owns this entity.</summary>
    public Brep Body { get; }
    /// <summary>The local ID in the captured snapshot.</summary>
    public TId Id { get; }
    /// <summary>The entity's identity for notification observers in its context.</summary>
    public KernelObjectReference Identity { get; }
}

/// <summary>The condition that prevented an insertion edge from being squeezed.</summary>
public enum BrepInsertionSqueezeFailure
{
    /// <summary>The proposed survivor is not an endpoint of the edge.</summary>
    VertexNotOnEdge,
    /// <summary>The two ends are the same vertex.</summary>
    ClosedEdge,
    /// <summary>The shell's primary wire edge has no successor at the endpoint to be deleted.</summary>
    WireEndSqueezed,
    /// <summary>The managed edge has no supported curve type for the removal notification.</summary>
    UnsupportedCurve,
}

public sealed partial class BrepBlendInsertion
{
    /// <summary>Captures the edge at the indicated slot in its actual insertion body.</summary>
    public BrepInsertionEntity<BrepEdgeId> BindEdge(BrepInsertionBody role, BrepEdgeId id)
    {
        var body = Body(role);
        if ((uint)id.Index >= (uint)body.Edges.Length) throw new ArgumentOutOfRangeException(nameof(id));
        return new(_context, role, body, id, _context.InsertionKeys(body).Topology(8, id.Index));
    }

    /// <summary>Captures the vertex at the indicated slot in its actual insertion body.</summary>
    public BrepInsertionEntity<BrepVertexId> BindVertex(BrepInsertionBody role, BrepVertexId id)
    {
        var body = Body(role);
        if ((uint)id.Index >= (uint)body.Vertices.Length) throw new ArgumentOutOfRangeException(nameof(id));
        return new(_context, role, body, id, _context.InsertionKeys(body).Topology(10, id.Index));
    }

    /// <summary>Removes an open edge and redirects its vertex uses to the chosen endpoint without moving it.
    /// Returns a new topology snapshot with compacted vertex and edge slots. The neighboring curves retain their geometry.</summary>
    /// <remarks>The context observes pre-edit and removal even when a wire head cannot be replaced.
    /// Supported removed carriers are lines, circular arcs and B-splines.</remarks>
    /// <exception cref="ArgumentException">An operand belongs to another context, snapshot or role.</exception>
    public bool TrySqueezeEdge(BrepInsertionBody role, BrepInsertionEntity<BrepEdgeId> edge,
        BrepInsertionEntity<BrepVertexId> survivor, [NotNullWhen(true)] out Brep? result,
        out BrepInsertionSqueezeFailure? failure, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = Body(role);
        Check(edge);
        Check(survivor);
        result = null;
        failure = null;
        var actual = body.GetEdge(edge.Id);
        if (actual.StartVertex != survivor.Id && actual.EndVertex != survivor.Id)
        {
            failure = BrepInsertionSqueezeFailure.VertexNotOnEdge;
            return false;
        }
        if (actual.StartVertex == actual.EndVertex)
        {
            failure = BrepInsertionSqueezeFailure.ClosedEdge;
            return false;
        }
        var removed = (actual.StartVertex == survivor.Id ? actual.EndVertex : actual.StartVertex)
            ?? throw new InvalidOperationException("The insertion edge is missing an endpoint.");
        var curveType = (actual.CurveLabel ?? actual.Curve) switch
        {
            Line3d or LineSegment3d => 14010,
            CircularArc3d => 14022,
            BSplineCurve or HomogeneousBSplineCurve => actual.IsNativeBareLine == true ? 14010 : 14033,
            _ => 0,
        };
        if (curveType == 0)
        {
            failure = BrepInsertionSqueezeFailure.UnsupportedCurve;
            return false;
        }
        var keys = _context.InsertionKeys(body);
        var bodyRef = keys.Topology(0, 0);
        var removedRef = keys.Topology(10, removed.Index);
        Send(KernelNotifyOperation.PreEdit, bodyRef, bodyRef);
        Send(KernelNotifyOperation.PreEdit, edge.Identity, edge.Identity, bodyRef);
        var curve = keys.EdgeCurve(_context, edge.Id, curveType);
        Send(KernelNotifyOperation.RemoveFromBrep, bodyRef, edge.Identity, bodyRef, curve);
        var candidate = body.SqueezeInsertionTopology(edge.Id, survivor.Id, removed, cancellationToken);
        if (candidate is null)
        {
            failure = BrepInsertionSqueezeFailure.WireEndSqueezed;
            return false;
        }
        foreach (var use in body.GetRadialEdgeUses(edge.Id))
        {
            var faceRef = keys.Topology(4, use.Face.Index);
            // Each loop trim has a mated use on the other side of the face.
            Send(KernelNotifyOperation.PreEdit, faceRef, faceRef, bodyRef);
            Send(KernelNotifyOperation.PreEdit, faceRef, faceRef, bodyRef);
        }
        Send(KernelNotifyOperation.MergeInBrep, bodyRef, survivor.Identity, removedRef, bodyRef);
        Send(KernelNotifyOperation.Destruction, removedRef, removedRef);
        Send(KernelNotifyOperation.Destruction, edge.Identity, edge.Identity);
        result = candidate;
        return true;

        void Check<T>(BrepInsertionEntity<T> binding) where T : struct
        {
            ArgumentNullException.ThrowIfNull(binding);
            if (binding.Context != _context || binding.Role != role || binding.Body != body)
                throw new ArgumentException("The entity does not belong to this insertion role, snapshot or context.", nameof(binding));
        }

        void Send(KernelNotifyOperation op, KernelObjectReference caller, KernelObjectReference first,
            KernelObjectReference? second = null, KernelObjectReference? third = null) =>
            KernelObjectNotifications.Notify(_context, op, caller, first, second, third);
    }
}

public sealed partial class Brep
{
    internal Brep? SqueezeInsertionTopology(BrepEdgeId edge, BrepVertexId kept, BrepVertexId removed, CancellationToken token) =>
        BuildLocalHealingTopology(edge, kept, removed, GetVertex(kept), _edges, null, token);
}

public sealed partial class KernelGeometryContext
{
    private readonly ConditionalWeakTable<Brep, InsertionBodyKeys> _insertionBodies = new();
    private uint _insertionBodySerial;

    internal InsertionBodyKeys InsertionKeys(Brep body)
    {
        lock (_insertionBodies)
            return _insertionBodies.GetValue(body, _ => _insertionBodySerial < (1U << 26) - 1
                ? new(++_insertionBodySerial) : throw new InvalidOperationException("The context's body identities have been exhausted."));
    }

    internal sealed class InsertionBodyKeys(uint serial)
    {
        private readonly Dictionary<BrepEdgeId, KernelObjectReference> _curves = [];
        internal KernelObjectReference Topology(int kind, int index) => new(kind switch
        {
            0 => 16011, 4 => 16002, 8 => 16016, 10 => 16021, _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        }, (2UL << 62) | ((ulong)serial << 36) | ((ulong)kind << 32) | (uint)index);

        internal KernelObjectReference EdgeCurve(KernelGeometryContext context, BrepEdgeId edge, long type)
        {
            lock (_curves)
            {
                if (!_curves.TryGetValue(edge, out var identity))
                    _curves.Add(edge, identity = new(type, context.IssueInsertionSplineIdentity().Key));
                return identity;
            }
        }
    }
}
