// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's blend/fillet_corner/p3.rs::create_corner_patch_3x2_with.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Finds and closes the four-edge opening at an original mixed-round corner vertex.</summary>
    /// <param name="retained">The retained shell with the prepared opening.</param>
    /// <param name="corner">The original corner vertex between the original and continued side portions.</param>
    /// <param name="originalEdge">The opening's side portion on the original edge, incident to the corner.</param>
    /// <param name="solid">The resulting closed solid on success.</param>
    /// <param name="modelTolerance">The positive tolerance for joining, dropping, and sewing.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels tracing, curve work, or sewing.</param>
    /// <returns>True when the selected boundary traces an unambiguous four-edge cycle and closes into one manifold solid.</returns>
    /// <remarks>The other endpoint of the original portion is the rail crossing used as the collapsed side of the patch.
    /// The original corner remains a vertex between the two sewn portions of the side.</remarks>
    /// <exception cref="ArgumentNullException">The retained shell is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryClosePreparedMixedCorner(Brep retained, BrepVertexId corner, BrepEdgeId originalEdge,
        [NotNullWhen(true)] out Brep? solid, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(retained);
        ValidateMixedCornerTolerances(modelTolerance, tangencyToleranceRadians);
        cancellationToken.ThrowIfCancellationRequested();
        solid = null;
        if ((uint)corner.Index >= (uint)retained.Vertices.Length ||
            (uint)originalEdge.Index >= (uint)retained.Edges.Length || !retained.IsLaminaEdge(originalEdge))
            return false;

        var initial = retained.GetEdge(originalEdge);
        if (!TryDirect(initial, corner, out var current, out var reversed))
            return false;
        Span<PreparedCoonsCornerEdge> rim = stackalloc PreparedCoonsCornerEdge[4];
        rim[0] = new(originalEdge, reversed);
        for (var side = 1; side < rim.Length; side++)
        {
            if (current == corner || !TryFindNext(current, rim[side - 1].Edge, out rim[side], out current))
                return false;
            for (var prior = 0; prior < side; prior++)
                if (rim[prior].Edge == rim[side].Edge)
                    return false;
        }

        return current == corner && TryClosePreparedMixedCornerCore(retained, rim, originalEdge, rim[^1].Edge,
            out solid, modelTolerance, tangencyToleranceRadians, cancellationToken, useRailCrossingApex: true);

        bool TryFindNext(BrepVertexId vertex, BrepEdgeId previous, out PreparedCoonsCornerEdge next, out BrepVertexId end)
        {
            next = default;
            end = default;
            var found = false;
            for (var i = 0; i < retained.Edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                if (id == previous || !TryDirect(retained.Edges[i], vertex, out var to, out var reverse) ||
                    !retained.IsLaminaEdge(id))
                    continue;
                if (found)
                    return false;
                found = true;
                next = new(id, reverse);
                end = to;
            }
            return found;
        }

        static bool TryDirect(BrepEdge edge, BrepVertexId start, out BrepVertexId end, out bool reverse)
        {
            end = default;
            reverse = edge.EndVertex == start;
            var opposite = reverse ? edge.StartVertex : edge.StartVertex == start ? edge.EndVertex : null;
            if (opposite is not { } other || other == start)
                return false;
            end = other;
            return true;
        }
    }

    /// <summary>Joins the two cofacial parts of a mixed round's rim and closes the resulting triangular opening.</summary>
    /// <param name="retained">The retained shell with the selected opening.</param>
    /// <param name="opening">The four open edges in head-to-tail order.</param>
    /// <param name="originalEdge">The boundary portion on the original, unrounded edge.</param>
    /// <param name="extendedEdge">The adjacent boundary portion on its extension.</param>
    /// <param name="solid">The resulting closed solid on success.</param>
    /// <param name="modelTolerance">The positive tolerance for joining, dropping, and sewing.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels the topology and curve work.</param>
    /// <returns>Whether the joined rim closes into one manifold solid.</returns>
    /// <remarks>The two portions must belong to the same loop on the retained face. Their common vertex can
    /// only be used by those portions. The extended edge supplies the orientation of the joined spatial curve.
    /// The edited rim and the fill are published together when sewing succeeds.</remarks>
    /// <exception cref="ArgumentNullException">The retained shell is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryClosePreparedMixedCorner(Brep retained, ReadOnlySpan<PreparedCoonsCornerEdge> opening,
        BrepEdgeId originalEdge, BrepEdgeId extendedEdge, [NotNullWhen(true)] out Brep? solid, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default) =>
        TryClosePreparedMixedCornerCore(retained, opening, originalEdge, extendedEdge, out solid,
            modelTolerance, tangencyToleranceRadians, cancellationToken, useRailCrossingApex: false);

    private static bool TryClosePreparedMixedCornerCore(Brep retained, ReadOnlySpan<PreparedCoonsCornerEdge> opening,
        BrepEdgeId originalEdge, BrepEdgeId extendedEdge, [NotNullWhen(true)] out Brep? solid, double modelTolerance,
        double tangencyToleranceRadians, CancellationToken cancellationToken, bool useRailCrossingApex)
    {
        ArgumentNullException.ThrowIfNull(retained);
        ValidateMixedCornerTolerances(modelTolerance, tangencyToleranceRadians);
        cancellationToken.ThrowIfCancellationRequested();
        solid = null;
        if (opening.Length != 4 || originalEdge == extendedEdge)
            return false;

        var original = -1;
        var extended = -1;
        Span<BrepVertexId> starts = stackalloc BrepVertexId[4];
        Span<BrepVertexId> ends = stackalloc BrepVertexId[4];
        for (var i = 0; i < opening.Length; i++)
        {
            var side = opening[i];
            if ((uint)side.Edge.Index >= (uint)retained.Edges.Length || !retained.IsLaminaEdge(side.Edge))
                return false;
            var edge = retained.GetEdge(side.Edge);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                return false;
            (starts[i], ends[i]) = side.IsReversed ? (end, start) : (start, end);
            if (side.Edge == originalEdge)
                original = i;
            if (side.Edge == extendedEdge)
                extended = i;
        }
        for (var i = 0; i < opening.Length; i++)
            if (ends[i] != starts[(i + 1) % opening.Length])
                return false;
        if (original < 0 || extended < 0)
            return false;
        var extensionFirst = (extended + 1) % opening.Length == original;
        if (!extensionFirst && (original + 1) % opening.Length != extended)
            return false;
        var middle = extensionFirst ? ends[extended] : ends[original];
        try
        {
            if (retained.TryCombineMixedCornerRim(extendedEdge, originalEdge, middle, modelTolerance, cancellationToken)
                is not { } edit)
                return false;
            Span<PreparedCoonsCornerEdge> triangle = stackalloc PreparedCoonsCornerEdge[3];
            var count = 0;
            for (var i = 0; i < opening.Length; i++)
            {
                if (i == original)
                    continue;
                var side = opening[i];
                if (!edit.Edges.TryGetValue(side.Edge, out var mapped))
                    return false;
                triangle[count++] = side with { Edge = mapped, IsFaceSide = i == extended || side.IsFaceSide };
            }
            BrepVertexId? apex = null;
            if (useRailCrossingApex)
            {
                var combined = edit.Body.GetEdge(edit.Edges[extendedEdge]);
                var originalAtStart = retained.GetEdge(extendedEdge).StartVertex == middle;
                apex = originalAtStart ? combined.StartVertex : combined.EndVertex;
            }
            if (!TryClosePreparedTriangularCorner(edit.Body, triangle, out var sewn, apex, modelTolerance: modelTolerance,
                tangencyToleranceRadians: tangencyToleranceRadians, cancellationToken: cancellationToken))
                return false;
            if (!useRailCrossingApex)
            {
                solid = sewn;
                return true;
            }
            // The executive sews the three-sided fill to the original four-edge opening.
            // The joined seam is a construction curve. Its two uses retain the original joint.
            var seam = edit.Edges[extendedEdge];
            var boundary = sewn.GetEdge(seam);
            var vertex = retained.GetVertex(middle);
            if (boundary.Curve.SolvePoint(vertex.Point, new(DistanceLimit: modelTolerance), boundary.Interval)
                is not [{ IsRange: false } hit] || !(hit.Distance <= modelTolerance &&
                boundary.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < boundary.Interval.Max))
                return false;
            var at = new BrepVertexId(sewn.Vertices.Length);
            BrepVertex[] vertices = [.. sewn.Vertices, vertex with { Tolerance = Math.Max(vertex.Tolerance, boundary.Tolerance + 2 * hit.Distance) }];
            var (split, pieces) = sewn.ApplyBoundarySplits(vertices, new() { [seam] = [(hit.Parameters.Min, at)] },
                cancellationToken, preserveMatchedTrimParameters: true);
            solid = split.MatchSewnTrimIntervals([.. pieces[seam]], cancellationToken, makePortable: true);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static void ValidateMixedCornerTolerances(double modelTolerance, double tangencyToleranceRadians)
    {
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (!(tangencyToleranceRadians >= 0 && double.IsFinite(tangencyToleranceRadians)))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));
    }
}
