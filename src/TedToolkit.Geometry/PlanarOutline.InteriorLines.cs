// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore authors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/eval/outline/pieces.rs::open_ends and interior_line_indexes.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class PlanarOutline
{
    /// <summary>Finds projected lines running between the interiors of two other outline pieces.</summary>
    /// <param name="pieces">The projected outline in source order.</param>
    /// <param name="tolerance">The distance for accepting a hit and excluding each host's endpoints.</param>
    /// <returns>Zero-based indices to remove, in ascending order. Empty when no such lines exist, the
    /// tolerance is negative or nonfinite, or the outline has fewer than three or more than 512 pieces.</returns>
    /// <remarks>Test all lines against the original outline. Endpoints on one host alone do not suffice.
    /// Open segments, arcs and conics may host a hit. Generic splines, whole circles and ellipses cannot.</remarks>
    public static ImmutableArray<int> GetInteriorLineIndices(ReadOnlySpan<PlanarCurvePiece> pieces, double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)) || pieces.Length is < 3 or > 512)
            return [];

        var removed = ImmutableArray.CreateBuilder<int>();
        for (var index = 0; index < pieces.Length; index++)
        {
            if (pieces[index] is not PlanarCurvePiece.Segment { Geometry: ProfileLine line })
                continue;

            // Remember the first evidence for each end. If that was the same
            // host, one more hit at either end supplies the second distinct host.
            var first = false;
            var last = false;
            for (var other = 0; other < pieces.Length; other++)
            {
                if (other == index)
                    continue;
                var host = NormalizeArcRepresentation(pieces[other]);
                var atFirst = StrictlyInside(host, line.Start);
                var atLast = StrictlyInside(host, line.End);
                if (atFirst && last || atLast && first)
                {
                    removed.Add(index);
                    break;
                }
                first |= atFirst;
                last |= atLast;
            }
        }
        return removed.ToImmutable();

        bool StrictlyInside(PlanarCurvePiece host, Point2d point)
        {
            var ends = host switch
            {
                PlanarCurvePiece.Segment { Geometry: ProfileLine or ProfileConic } segment =>
                    (segment.Geometry.Start, segment.Geometry.End),
                PlanarCurvePiece.Arc arc => (arc.Start, arc.End),
                _ => ((Point2d, Point2d)?)null,
            };
            return ends is { } pair && Distance(point, pair.Item1) > tolerance &&
                Distance(point, pair.Item2) > tolerance && IsNear(host, point, tolerance);
        }
    }
}
