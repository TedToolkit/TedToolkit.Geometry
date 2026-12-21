// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/vec_geom.rs::polyline_outside_rect and view_orientation.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Why a drawing line cannot define an alignment.</summary>
public enum DrawingLineAlignmentRefusal
{
    /// <summary>The alignment geometry was read successfully.</summary>
    None,
    /// <summary>An outer edge reaches a nonfinite coordinate or length.</summary>
    NonfiniteOuterEdge,
    /// <summary>No supplied outer edge has positive length.</summary>
    NoStraightOuterEdge,
    /// <summary>The selected edge or one of the rotation angles is nonfinite.</summary>
    NonfiniteAlignment,
    /// <summary>The selected edge has coincident endpoints.</summary>
    NoLineDirection,
}

/// <summary>Constructs planar drawing line runs and exact straight-edge view alignment.</summary>
public static class DrawingLineGeometry
{
    /// <summary>Clips a polyline to the exterior of an oriented rectangle expanded by a gap.</summary>
    /// <param name="points">The original polyline vertices in traversal order.</param>
    /// <param name="rectangle">Four rectangle corners in order, beginning at the lower-left corner in its own frame.</param>
    /// <param name="gap">The extra distance on each side of the rectangle.</param>
    /// <returns>Open runs in the original order, including segments lying on the clipping boundary.</returns>
    /// <remarks>A rectangle with an axis of length at most 10⁻⁹ or an unreadable axis leaves the original run intact.</remarks>
    /// <exception cref="ArgumentException">The rectangle does not contain four corners.</exception>
    public static ImmutableArray<PlanarPolylineRun> ClipOutsideRectangle(ReadOnlySpan<Point2d> points,
        ReadOnlySpan<Point2d> rectangle, double gap)
    {
        if (rectangle.Length != 4)
            throw new ArgumentException("Supply four rectangle corners in traversal order.", nameof(rectangle));
        var origin = rectangle[0];
        var width = rectangle[1].OffsetFrom(origin);
        var height = rectangle[3].OffsetFrom(origin);
        var lengthU = double.Hypot(width.X, width.Y);
        var lengthV = double.Hypot(height.X, height.Y);
        if (!(lengthU > 1e-9 && double.IsFinite(lengthU) && lengthV > 1e-9 && double.IsFinite(lengthV)))
            return [new([.. points], false)];
        var u = new Vector2d(width.X / lengthU, width.Y / lengthU);
        var v = new Vector2d(height.X / lengthV, height.Y / lengthV);
        List<List<Point2d>> runs = [];

        for (var i = 1; i < points.Length; i++)
        {
            var a = points[i - 1];
            var b = points[i];
            var enter = 0d;
            var exit = 1d;
            if (InsideAxis(a, b, u, lengthU + gap, ref enter, ref exit) &&
                InsideAxis(a, b, v, lengthV + gap, ref enter, ref exit))
            {
                if (enter > 0)
                    Keep(a, a.Along(b.OffsetFrom(a), enter));
                if (exit < 1)
                    Keep(a.Along(b.OffsetFrom(a), exit), b);
            }
            else
                Keep(a, b);
        }
        return [.. runs.Select(run => new PlanarPolylineRun([.. run], false))];

        bool InsideAxis(Point2d a, Point2d b, Vector2d direction, double high, ref double enter, ref double exit)
        {
            var from = a.OffsetFrom(origin).Dot(direction);
            var delta = b.OffsetFrom(a).Dot(direction);
            if (delta == 0)
                return !(from <= -gap || from >= high);
            var t0 = (-gap - from) / delta;
            var t1 = (high - from) / delta;
            enter = Math.Max(enter, Math.Min(t0, t1));
            exit = Math.Min(exit, Math.Max(t0, t1));
            return enter < exit;
        }

        void Keep(Point2d a, Point2d b)
        {
            if (a == b)
                return;
            if (runs.Count > 0 && runs[^1][^1] == a)
                runs[^1].Add(b);
            else
                runs.Add([a, b]);
        }
    }

    /// <summary>Gets the longest supplied exact straight outer edge, retaining the first source edge at a tie.</summary>
    /// <param name="edges">The ordered straight outer segments, excluding curve display chords and inner-loop edges.</param>
    /// <param name="edge">The selected edge on success.</param>
    /// <param name="refusal">Why the selection failed.</param>
    /// <returns>True when an edge with positive finite length exists and all supplied edges can be read.</returns>
    public static bool TryGetLongestStraight(ReadOnlySpan<(Point2d Start, Point2d End)> edges,
        out (Point2d Start, Point2d End) edge, out DrawingLineAlignmentRefusal refusal)
    {
        edge = default;
        var longest = 0d;
        foreach (var candidate in edges)
        {
            var delta = candidate.End.OffsetFrom(candidate.Start);
            var length = double.Hypot(delta.X, delta.Y);
            if (!candidate.Start.IsFinite || !candidate.End.IsFinite || !double.IsFinite(length))
            {
                edge = default;
                refusal = DrawingLineAlignmentRefusal.NonfiniteOuterEdge;
                return false;
            }
            if (length > longest)
            {
                edge = candidate;
                longest = length;
            }
        }
        refusal = longest > 0 ? DrawingLineAlignmentRefusal.None : DrawingLineAlignmentRefusal.NoStraightOuterEdge;
        return longest > 0;
    }

    /// <summary>Gets the additional paper rotation that aligns an undirected edge with a drawing axis.</summary>
    /// <param name="edge">The exact selected straight line in model-view plane coordinates.</param>
    /// <param name="vertical">True to align vertically, false to align horizontally.</param>
    /// <param name="quarterDegrees">The existing quarter-turn orientation in degrees.</param>
    /// <param name="rotationDegrees">The existing additional rotation in degrees.</param>
    /// <param name="alignedDegrees">The new additional rotation, reduced to a complete turn.</param>
    /// <param name="refusal">Why alignment failed.</param>
    /// <returns>True when an alignment was computed.</returns>
    /// <remarks>Choose the nearest of the two equivalent half-turn solutions. At a quarter-turn tie, turn clockwise.</remarks>
    public static bool TryGetAlignedRotation((Point2d Start, Point2d End) edge, bool vertical,
        double quarterDegrees, double rotationDegrees, out double alignedDegrees, out DrawingLineAlignmentRefusal refusal)
    {
        alignedDegrees = default;
        var delta = edge.End.OffsetFrom(edge.Start);
        refusal = DrawingLineAlignmentRefusal.NonfiniteAlignment;
        if (!edge.Start.IsFinite || !edge.End.IsFinite || !double.IsFinite(delta.X) || !double.IsFinite(delta.Y) ||
            !double.IsFinite(quarterDegrees) || !double.IsFinite(rotationDegrees))
            return false;
        refusal = DrawingLineAlignmentRefusal.NoLineDirection;
        if (delta == default)
            return false;
        var target = vertical ? 90d : 0;
        var angle = Math.Atan2(delta.Y, delta.X) * (180 / Math.PI);
        var current = Remainder(quarterDegrees, 360) + Remainder(rotationDegrees, 360);
        var by = Remainder(target - angle - current + 90, 180) - 90;
        alignedDegrees = Remainder(Remainder(rotationDegrees, 360) + by, 360);
        refusal = DrawingLineAlignmentRefusal.None;
        return true;

        static double Remainder(double value, double turn)
        {
            var remainder = value % turn;
            return remainder < 0 ? remainder + turn : remainder;
        }
    }
}
