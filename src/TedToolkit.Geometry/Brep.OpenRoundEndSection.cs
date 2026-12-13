// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_cliff_overflow::{section_end,section_edge} and trim_at_creases' section-end refusal.

namespace TedToolkit.Geometry;

/// <summary>The open fillet end whose selected guide has no usable first derivative.</summary>
public readonly record struct BrepMissingEndSection(BrepEdgeId Guide, BrepVertexId Vertex);

public sealed partial class Brep
{
    /// <summary>Gets the plane through an open round's original vertex, normal to the guide there.</summary>
    /// <remarks>The normal follows increasing edge parameters at both ends. A stationary end reports the guide and vertex.</remarks>
    public bool TryGetOpenRoundEndSection(BrepEdgeId guide, BrepVertexId vertex, out Plane3d section,
        out BrepMissingEndSection? failure)
    {
        var edge = RequireEdgeForQuery(guide);
        if ((uint)vertex.Index >= (uint)_vertices.Length || (edge.StartVertex != vertex && edge.EndVertex != vertex))
            throw new ArgumentOutOfRangeException(nameof(vertex));
        var atStart = edge.StartVertex == vertex;
        var tangent = edge.Curve.EvaluateJet(atStart ? edge.Interval.Min : edge.Interval.Max,
            SplineKnotSide.Left).FirstDerivative;
        if (!tangent.IsFinite)
            throw new ArithmeticException("The guide derivative is not finite.");
        if (tangent.Length <= 1e-12)
        {
            section = default;
            failure = new(guide, vertex);
            return false;
        }
        if (!tangent.TryNormalizeDirection(out var normal))
            throw new ArithmeticException("The guide derivative cannot be normalized.");
        section = new(GetVertex(vertex).Point, normal);
        failure = null;
        return true;
    }

    /// <summary>Finds the unique boundary edge on the section among the specified faces of the round sheet.</summary>
    /// <remarks>Uses the upstream five equally spaced samples of the bounded edge, endpoints included.</remarks>
    public BrepEdgeId? FindOpenRoundSectionEdge(Plane3d section, ReadOnlySpan<BrepFaceId> roundFaces,
        double tolerance = DefaultTolerance, CancellationToken cancellationToken = default)
    {
        if (!section.IsValid)
            throw new ArgumentException("The section needs a finite origin and a unit normal.", nameof(section));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        BrepEdgeId? found = null;
        var seen = new HashSet<BrepEdgeId>();
        foreach (var face in roundFaces)
        foreach (var id in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!seen.Add(id) || !IsLaminaEdge(id))
                continue;
            var edge = GetEdge(id);
            if (!OnSection(edge))
                continue;
            if (found.HasValue)
                return null;
            found = id;
        }
        return found;

        bool OnSection(BrepEdge edge)
        {
            for (var i = 0; i <= 4; i++)
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d),
                    i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!(Math.Abs(point.OffsetFrom(section.Origin).Dot(section.Normal)) <= tolerance))
                    return false;
            }
            return true;
        }
    }
}