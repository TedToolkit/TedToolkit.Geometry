// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/blend_corner/setback.rs::overlap_largest and curve/length_bound.rs's line case.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadPlanarSetbackOverlapLimit(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> selected,
        double tolerance, CancellationToken cancellationToken, out double largest)
    {
        largest = 0;
        cancellationToken.ThrowIfCancellationRequested();
        if (selected.Length != 3 || body.Shells.Length != 2)
            return false;

        Span<int> vertexMasks = stackalloc int[8];
        Span<BrepFaceId> sideFaces = stackalloc BrepFaceId[6];
        try
        {
            var radius = selected[0].Radius;
            if (!TryReadRoundBox(body, selected[0].Edge, tolerance, vertexMasks, sideFaces, out _, out var size) ||
                !(radius > tolerance && radius < (Math.Min(size.X, Math.Min(size.Y, size.Z)) - tolerance) / 2))
                return false;

            var room = double.PositiveInfinity;
            var directions = 0;
            foreach (var round in selected)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = body.GetEdge(round.Edge);
                if (round.Radius != radius || edge is not { Curve: LineSegment3d line, Interval: { Min: 0, Max: 1 },
                        StartVertex: { } start, EndVertex: { } end } ||
                    (start != corner && end != corner) || line.Start != body.GetVertex(start).Point || line.End != body.GetVertex(end).Point)
                    return false;

                var direction = vertexMasks[start.Index] ^ vertexMasks[end.Index];
                if ((directions & direction) != 0 ||
                    !TryReadPlanarRoundResolution(body, round, requireTrimProof: true, cancellationToken, out var tooSmall) ||
                    tooSmall.HasValue)
                    return false;
                directions |= direction;

                // The native line bracket debits endpoint evaluation and chord rounding before the edge's own zone.
                var delta = line.End.OffsetFrom(line.Start);
                var chord = Math.Sqrt(delta.LengthSquared);
                var coordinate = Math.Max(line.Start.MaximumMagnitude, line.End.MaximumMagnitude);
                var endpoint = CertifiedGeometry.Gamma(3) * (1 + coordinate);
                var slack = 2 * Math.Sqrt(3) * endpoint + CertifiedGeometry.Gamma(4) * chord;
                var lower = Math.Max(0, chord - slack);
                var upper = chord + slack;
                var fits = lower - 1000 * edge.Tolerance;
                if (!double.IsFinite(upper) || !(upper - lower <= tolerance && fits > radius + tolerance))
                    return false;
                room = Math.Min(room, fits);
            }
            if (directions != 7)
                return false;
            largest = room;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
