// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the triangular preparation in SolidCore's blend/fillet_corner/p3.rs::create_corner_patch_default_with.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Closes a prepared three-edge fillet opening with a Coons patch.</summary>
    /// <param name="retained">The retained shell with only the selected opening.</param>
    /// <param name="opening">The three open edges in head-to-tail order.</param>
    /// <param name="solid">The resulting closed solid on success.</param>
    /// <param name="apex">A rim vertex to use for the collapsed side, when known from the fillet topology.</param>
    /// <param name="apexSupport">A point on a retained face that provides the tangent plane at the selected apex.</param>
    /// <param name="modelTolerance">The positive fitting and sewing tolerance.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels preparation, fitting, or sewing.</param>
    /// <returns>Whether the triangular patch closes the retained shell into one manifold solid.</returns>
    /// <remarks>With no selected apex, the patch collapses at the vertex whose two incident chords are closest
    /// in length. Ties use the first vertex in rim traversal order. A supplied support point must locate that
    /// apex within the model tolerance.</remarks>
    /// <exception cref="ArgumentNullException">The retained shell is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The construction was canceled.</exception>
    public static bool TryClosePreparedTriangularCorner(Brep retained, ReadOnlySpan<PreparedCoonsCornerEdge> opening,
        [NotNullWhen(true)] out Brep? solid, BrepVertexId? apex = null, BrepBoundaryPoint? apexSupport = null, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default)
    {
        ReadOnlyMemory<PreparedCoonsCornerEdge>[] openings = opening.Length == 3 ? [opening.ToArray()] : [];
        return TryClosePreparedCornersCore(retained, openings, apex, apexSupport, out solid, modelTolerance,
            tangencyToleranceRadians, cancellationToken);
    }

    private static CoonsCornerSide[]? ArrangeTriangleRim(Brep retained, ReadOnlySpan<PreparedCoonsCornerEdge> opening,
        CoonsCornerSide[] sides, BrepVertexId? apex, BrepBoundaryPoint? apexSupport, double modelTolerance)
    {
        Span<BrepVertexId> starts = stackalloc BrepVertexId[3];
        Span<BrepVertexId> ends = stackalloc BrepVertexId[3];
        Span<double> chords = stackalloc double[3];
        for (var i = 0; i < sides.Length; i++)
        {
            var input = opening[i];
            var edge = retained.GetEdge(input.Edge);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                return null;
            (starts[i], ends[i]) = input.IsReversed ? (end, start) : (start, end);
            chords[i] = retained.GetVertex(end).Point.OffsetFrom(retained.GetVertex(start).Point).Length;
            if (!(chords[i] > 0 && double.IsFinite(chords[i])))
                return null;
        }
        if (ends[0] != starts[1] || ends[1] != starts[2] || ends[2] != starts[0])
            return null;

        var selected = 0;
        if (apex is { } vertex)
        {
            selected = starts.IndexOf(vertex);
            if (selected < 0)
                return null;
        }
        else
        {
            var bestDifference = Math.Abs(chords[2] - chords[0]);
            for (var i = 1; i < chords.Length; i++)
            {
                var difference = Math.Abs(chords[i - 1] - chords[i]);
                if (difference < bestDifference)
                {
                    selected = i;
                    bestDifference = difference;
                }
            }
        }

        var point = retained.GetVertex(starts[selected]).Point;
        CurveOnSurface? support = null;
        if (apexSupport is { } witness)
        {
            if ((uint)witness.Face.Index >= (uint)retained.Faces.Length ||
                !(witness.Point.OffsetFrom(point).Length <= modelTolerance))
                return null;
            var surface = retained.GetFace(witness.Face).Surface;
            var uv = witness.Parameters;
            if (!surface.ActiveSurfaceBounds.Contains(uv) ||
                !(surface.EvaluateForTrim(uv).Point.OffsetFrom(point).Length <= modelTolerance) ||
                retained.ClassifyFaceUv(witness.Face, uv, modelTolerance).Location == BrepFacePointLocation.Outside)
                return null;
            var uvPoint = new Point3d(uv.X, uv.Y, 0);
            support = new(surface, new BSplineCurve(1, [uvPoint, uvPoint], [0, 0, 1, 1]));
        }
        var left = sides[selected];
        left = left with { Boundary = left.Boundary.Reverse(), Support = left.Support?.Reverse() };
        var bottom = sides[(selected + 1) % 3];
        var right = sides[(selected + 2) % 3];
        var top = new CoonsCornerSide(new BSplineCurve(1, [point, point], [0, 0, 1, 1]), support);
        return [bottom, right, top, left];
    }
}
