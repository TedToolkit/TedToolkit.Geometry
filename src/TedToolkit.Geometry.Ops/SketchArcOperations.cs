// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/sketch_arc.rs::arc_third_point and solidcore/src/math.rs::arc_third_point_2d.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Constructs planar sketch arc points from authored constraints.</summary>
public static class SketchArcOperations
{
    private const double SnapTolerance = 1e-9;

    /// <summary>Finds the arc midpoint nearest the cursor for a constrained planar chord.</summary>
    /// <param name="start">The first chord endpoint.</param>
    /// <param name="end">The second chord endpoint.</param>
    /// <param name="cursor">The planar point indicating the intended arc.</param>
    /// <param name="radius">A finite radius, or <see langword="null"/>. The chord may exceed the diameter by up to 1e-9.</param>
    /// <param name="sweepRadians">An unsigned sweep strictly between 1e-9 and 2π minus 1e-9 radians, or <see langword="null"/>.
    /// A supplied sweep takes precedence over the radius.</param>
    /// <param name="thirdPoint">The chosen finite midpoint on success or the default point on failure.</param>
    /// <returns>True when the finite inputs define a chord longer than 1e-9 and the selected constraint gives a finite midpoint.</returns>
    /// <remarks>
    /// A sweep places the midpoint on the cursor's side of the directed chord, using the left side for a cursor on the chord.
    /// A radius considers both major and minor arcs. Equal distances prefer major left, then minor right,
    /// then minor left, then major right.
    /// </remarks>
    public static bool TryGetThirdPoint(Coordinate2 start, Coordinate2 end, Coordinate2 cursor,
        double? radius, double? sweepRadians, out Coordinate2 thirdPoint)
    {
        thirdPoint = default;
        var from = new Point2d(start.X, start.Y);
        var to = new Point2d(end.X, end.Y);
        var pointer = new Point2d(cursor.X, cursor.Y);
        var chord = to.OffsetFrom(from);
        var length = double.Hypot(chord.X, chord.Y);
        if (!(length > SnapTolerance && double.IsFinite(length)) || !pointer.IsFinite)
            return false;

        var normal = new Vector2d(-chord.Y / length, chord.X / length);
        var midpoint = new Point2d(double.Lerp(from.X, to.X, .5), double.Lerp(from.Y, to.Y, .5));
        Point2d? candidate;
        if (sweepRadians is { } sweep)
        {
            if (!(sweep > SnapTolerance && sweep < Math.Tau - SnapTolerance))
                return false;

            var across = normal.Dot(pointer.OffsetFrom(midpoint));
            if (!double.IsFinite(across))
            {
                // A distant cursor can overflow a coordinate difference even when that axis is along the chord.
                across = normal.Dot(new(.5 * pointer.X - .5 * midpoint.X, .5 * pointer.Y - .5 * midpoint.Y));
            }
            var side = across < 0 ? -1d : 1d;
            var sagitta = length * (.5 * Math.Tan(.25 * sweep));
            candidate = midpoint.Along(normal, side * sagitta);
        }
        else
        {
            if (radius is not { } value || !double.IsFinite(value) || value < .5 * (length - SnapTolerance))
                return false;

            candidate = ClosestRadiusMidpoint(midpoint, normal, pointer, length, value);
        }
        if (candidate is not { IsFinite: true } selected)
            return false;

        thirdPoint = new(selected.X, selected.Y);
        return true;
    }

    private static Point2d? ClosestRadiusMidpoint(Point2d midpoint, Vector2d normal, Point2d cursor,
        double chordLength, double radius)
    {
        var halfChord = Math.Min(.5 * chordLength, radius);
        var sine = halfChord / radius;
        var cosine = Math.Sqrt((1 - sine) * (1 + sine));
        // Rationalizing radius * (1 - cosine) keeps the minor sagitta for nearly straight arcs.
        var minor = halfChord * (sine / (1 + cosine));
        var major = radius + radius * cosine;
        ReadOnlySpan<double> offsets = [major, -minor, minor, -major];
        Point2d? closest = null;
        var closestDistance = double.PositiveInfinity;
        foreach (var offset in offsets)
        {
            var point = midpoint.Along(normal, offset);
            if (!point.IsFinite)
                continue;

            var delta = point.OffsetFrom(cursor);
            var distance = double.Hypot(delta.X, delta.Y);
            // Preserve the first candidate when distances tie.
            if (closest.HasValue && distance >= closestDistance)
                continue;

            closest = point;
            closestDistance = distance;
        }
        return closest;
    }
}
