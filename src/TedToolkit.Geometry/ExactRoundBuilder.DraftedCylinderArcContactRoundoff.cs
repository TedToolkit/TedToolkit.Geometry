// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the endpoint gap coverage used after closed wall sewing in sweep/segments.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryCoverDraftedArcContactRoundoff(Brep source, ReadOnlySpan<BrepVertexId> contacts,
        double localSpan, double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var zoneLimit = Math.Min(source.Tolerance, tolerance) / 8;
        if (contacts.IsEmpty || !(zoneLimit > 0 && double.IsFinite(zoneLimit) && localSpan > 0 && double.IsFinite(localSpan)))
            return false;

        Span<double> gaps = stackalloc double[contacts.Length];
        gaps.Fill(-1);
        for (var i = 0; i < source.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var edge = source.GetEdge(id);
            var start = edge.StartVertex is { } first ? contacts.IndexOf(first) : -1;
            var end = edge.EndVertex is { } last ? contacts.IndexOf(last) : -1;
            if (start < 0 && end < 0)
                continue;

            var uses = source.GetRadialEdgeUses(id);
            if (uses.Length != 2)
                return false;
            foreach (var use in uses)
            {
                if (start >= 0 && !Measure(use, use.IsUpper, contacts[start], ref gaps[start]) ||
                    end >= 0 && !Measure(use, !use.IsUpper, contacts[end], ref gaps[end]))
                    return false;
            }
        }

        BrepVertex[]? vertices = null;
        for (var i = 0; i < contacts.Length; i++)
        {
            var gap = gaps[i];
            if (gap < 0)
                return false;
            var id = contacts[i];
            var vertex = source.GetVertex(id);
            if (gap <= vertex.Tolerance / 2)
                continue;

            // A stored vertex zone is a diameter. The same zone must cover each
            // incident edge endpoint and its face foot after the body is reopened.
            var zone = ((RoundedInterval)gap).TightMultiply(2).TightMultiply(1.1).High;
            if (!(zone <= zoneLimit))
                return false;
            vertices ??= source.Vertices.ToArray();
            vertices[id.Index] = vertex with { Tolerance = zone };
        }

        if (vertices is null)
        {
            result = source;
            return true;
        }

        var radial = new BrepEdgeUseReference[]?[source.Edges.Length];
        for (var i = 0; i < radial.Length; i++)
            radial[i] = source.GetAuthoredRadialUses(i);
        result = new(vertices, source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray(), radial, tolerance: source.Tolerance);
        return true;

        bool Measure(BrepEdgeUseReference use, bool atEnd, BrepVertexId contact, ref double maximum)
        {
            if (source.GetEdgeUseVertexGap(use, atEnd) is not { FaceFoot: { } foot } sample || sample.Vertex != contact ||
                !WithinRoundoff(sample.VertexPoint, sample.EdgePoint, out var edgeGap) ||
                !WithinRoundoff(sample.VertexPoint, foot.Point, out var faceGap))
                return false;
            maximum = Math.Max(maximum, Math.Max(edgeGap, faceGap));
            return true;
        }

        bool WithinRoundoff(Point3d center, Point3d point, out double bound)
        {
            var scale = Math.Min(localSpan, Math.Max(center.MaximumMagnitude, point.MaximumMagnitude));
            var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(512)).Low;
            return CurveGapQueries.TryBoundPointDistance(center, point, out bound) && bound <= roundoff;
        }
    }
}
