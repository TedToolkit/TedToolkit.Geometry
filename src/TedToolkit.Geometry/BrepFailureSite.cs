// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts error.rs::{Site,TargetEdge,TargetFace,TargetVertex} for live blend insertion failures.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A diagnostic location on the caller's body, with the model-space point when known.</summary>
public readonly record struct BrepFailureSite(BrepEdgeId? Edge = null, BrepFaceId? Face = null,
    BrepVertexId? Vertex = null, Point3d? Point = null)
{
    /// <summary>True when the failure has no known target topology or model-space position.</summary>
    public bool IsEmpty => Edge is null && Face is null && Vertex is null && Point is null;

    /// <summary>Fills empty slots from the enclosing operation and preserves the original, more local data.</summary>
    public BrepFailureSite FillMissing(BrepFailureSite outer) =>
        new(Edge ?? outer.Edge, Face ?? outer.Face, Vertex ?? outer.Vertex, Point ?? outer.Point);
}

public sealed partial class BrepBlendInsertion
{
    /// <summary>Resolves a face for a diagnostic. Only a target face contributes a caller-local face ID.</summary>
    public BrepFailureSite GetFaceFailureSite(BrepInsertionFace face, Point3d? point = null)
    {
        ResolveFace(face);
        if (point is { IsFinite: false })
            throw new ArgumentException("The diagnostic point must be finite.", nameof(point));
        return new(Face: face.Role == BrepInsertionBody.Target ? face.Face : null, Point: point);
    }

    /// <summary>Squeezes an actual insertion edge and identifies where a refusal occurred on the caller's body.</summary>
    public bool TrySqueezeEdgeWithSite(BrepInsertionBody role, BrepInsertionEntity<BrepEdgeId> edge,
        BrepInsertionEntity<BrepVertexId> survivor, [NotNullWhen(true)] out Brep? result,
        out BrepInsertionSqueezeFailure? failure, out BrepFailureSite site, CancellationToken cancellationToken = default)
    {
        site = default;
        if (TrySqueezeEdge(role, edge, survivor, out result, out failure, cancellationToken))
            return true;
        var target = role == BrepInsertionBody.Target;
        var actual = edge.Body.GetEdge(edge.Id);
        var vertex = failure switch
        {
            BrepInsertionSqueezeFailure.UnsupportedCurve => null,
            BrepInsertionSqueezeFailure.WireEndSqueezed => actual.StartVertex == survivor.Id ? actual.EndVertex : actual.StartVertex,
            _ => survivor.Id,
        };
        if (vertex is { } at)
            site = new(Vertex: target ? at : null, Point: edge.Body.GetVertex(at).Point);
        site = site.FillMissing(new(Edge: target ? edge.Id : null));
        return false;
    }
}