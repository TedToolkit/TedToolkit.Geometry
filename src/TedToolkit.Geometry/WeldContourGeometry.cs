// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/weld_symbol.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies the finishing contour of a weld face.</summary>
public enum WeldContour
{
    /// <summary>A straight finishing chord.</summary>
    Flush,
    /// <summary>An arc bulging along the outward direction.</summary>
    Convex,
    /// <summary>An arc bulging against the outward direction.</summary>
    Concave,
}

/// <summary>Constructs planar weld contour marks and the height of an equilateral V groove.</summary>
public static class WeldContourGeometry
{
    private const double DirectionTolerance = 1e-9;
    private const double Sweep = Math.PI / 3;
    private static readonly double CosineThirtyDegrees = Math.Sqrt(3) / 2;

    /// <summary>Creates the directed contour mark over a weld face.</summary>
    /// <param name="face">The finite reference point of the weld face.</param>
    /// <param name="tangent">The direction along the weld face, with length greater than 1e-9.</param>
    /// <param name="outward">The outward direction, perpendicular to the tangent and with length greater than 1e-9.</param>
    /// <param name="size">The finite positive size in the same units as the face coordinates.</param>
    /// <param name="contour">The finishing contour to construct.</param>
    /// <returns>A line or an exact sixty-degree circular arc in traversal order.</returns>
    /// <remarks>The chord is 1.5 times the size, and its midpoint is offset from the face by half the size
    /// plus the arc sagitta. The directions are normalized independently and their unit dot product
    /// may have magnitude up to 1e-9. The signed sweep follows their handedness and the requested bulge.</remarks>
    /// <exception cref="ArgumentException">The reference point or directions are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The size or contour is invalid.</exception>
    /// <exception cref="ArithmeticException">The resulting mark is outside the finite range or its chord collapses at the supplied coordinates.</exception>
    public static PlanarProfileSegment CreateContourMark(Point2d face, Vector2d tangent, Vector2d outward,
        double size, WeldContour contour)
    {
        if (!face.IsFinite)
            throw new ArgumentException("The weld face point must be finite.", nameof(face));
        if (!(size > 0 && double.IsFinite(size)))
            throw new ArgumentOutOfRangeException(nameof(size), "The contour size must be finite and positive.");
        if (contour is not (WeldContour.Flush or WeldContour.Convex or WeldContour.Concave))
            throw new ArgumentOutOfRangeException(nameof(contour));

        tangent = ReadDirection(tangent, nameof(tangent));
        outward = ReadDirection(outward, nameof(outward));
        if (Math.Abs(tangent.Dot(outward)) > DirectionTolerance)
            throw new ArgumentException("The weld contour directions must be perpendicular.", nameof(outward));

        var radius = 1.5 * size;
        var sagitta = radius * (1 - CosineThirtyDegrees);
        var midpoint = face.Along(outward, .5 * size + sagitta);
        if (!double.IsFinite(radius) || !midpoint.IsFinite)
            throw UnrepresentableMark();

        if (contour == WeldContour.Flush)
        {
            var halfChord = .75 * size;
            var line = new ProfileLine(midpoint.Along(tangent, -halfChord), midpoint.Along(tangent, halfChord));
            RequireChord(line.Start, line.End);
            return line;
        }

        var bulge = contour == WeldContour.Convex ? 1 : -1;
        var handedness = Math.CopySign(1, tangent.Cross(outward));
        var turn = handedness * bulge;
        var center = midpoint.Along(outward, -bulge * radius * CosineThirtyDegrees);
        var start = Math.Atan2(tangent.Y, tangent.X) + turn * (2 * Sweep);
        var arc = new ProfileArc(center, radius, start, -turn * Sweep);
        RequireChord(arc.Start, arc.End);

        // Between the endpoints, only a coordinate extremum can exceed their finite range.
        const double quarterTurn = Math.PI / 2;
        var end = start + arc.SweepRadians;
        var firstQuarter = (int)Math.Ceiling(Math.Min(start, end) / quarterTurn);
        var lastQuarter = (int)Math.Floor(Math.Max(start, end) / quarterTurn);
        for (var quarter = firstQuarter; quarter <= lastQuarter; quarter++)
            if (!arc.PointAtAngle(quarter * quarterTurn).IsFinite)
                throw UnrepresentableMark();
        return arc;
    }

    /// <summary>Computes the depth of an equilateral, sixty-degree V groove.</summary>
    /// <param name="width">The finite positive opening width in model units.</param>
    /// <returns>The groove depth in the same units as the opening.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The width is nonfinite or nonpositive.</exception>
    public static double GetVGrooveHeight(double width)
    {
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArgumentOutOfRangeException(nameof(width), "The groove width must be finite and positive.");
        return width * CosineThirtyDegrees;
    }

    private static Vector2d ReadDirection(Vector2d direction, string parameterName)
    {
        var scale = direction.MaximumMagnitude;
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArgumentException("A weld contour direction must be finite and nonzero.", parameterName);
        var x = direction.X / scale;
        var y = direction.Y / scale;
        var length = double.Hypot(x, y);
        if (scale <= DirectionTolerance / length)
            throw new ArgumentException("A weld contour direction is too short to normalize.", parameterName);
        return new(x / length, y / length);
    }

    private static void RequireChord(Point2d start, Point2d end)
    {
        var chord = end.OffsetFrom(start);
        if (!start.IsFinite || !end.IsFinite || start == end || !double.IsFinite(double.Hypot(chord.X, chord.Y)))
            throw UnrepresentableMark();
    }

    private static ArithmeticException UnrepresentableMark() =>
        new("The weld contour cannot be represented by a finite, nondegenerate segment.");
}
