// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::C1NonRationalCubicInterpolate and N_FitCrvCubic from USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Interpolates ordered points with a clamped polynomial cubic and locally estimated Akima tangents.</summary>
    /// <param name="points">At least three finite points in traversal order.</param>
    /// <param name="curve">The interpolating spline on [0, 1], or null when a usable interpolant cannot be built.</param>
    /// <returns>Whether finite, nonzero tangent estimates and a representable control net can be constructed.</returns>
    /// <remarks>
    /// Each join between positive-length spans has a double knot and shares its first derivative.
    /// Endpoint tangents use wrapped chords when the first and last samples are less than 1e-7 model
    /// units apart. Both endpoint positions keep their supplied values. A repeated adjacent point
    /// with valid tangent estimates contributes a single site.
    /// </remarks>
    /// <exception cref="ArgumentException">A point has a nonfinite coordinate.</exception>
    public static bool TryInterpolateCubicC1(ReadOnlySpan<Point3d> points, [NotNullWhen(true)] out BSplineCurve? curve)
    {
        curve = null;
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("All points must be finite.", nameof(points));
        if (points.Length < 3 || 2L * points.Length + 4 > Array.MaxLength)
            return false;

        curve = InterpolateCubicC1Core(points);
        return curve is not null;
    }

    private static BSplineCurve? InterpolateCubicC1Core(ReadOnlySpan<Point3d> points)
    {
        if (!TryPrepareInterpolationChords(points, out var chords, out var exponent, out var hasCollapse))
            return null;
        var tangents = EstimateAkimaTangents(chords, exponent);
        if (tangents is null)
            return null;
        if (hasCollapse)
        {
            var compact = new Point3d[points.Length];
            compact[0] = points[0];
            var count = 1;
            for (var i = 1; i < points.Length; i++)
                if (points[i] != points[i - 1])
                    compact[count++] = points[i];
            return InterpolateCubicC1Core(compact.AsSpan(0, count));
        }

        var controls = new Point3d[2 * points.Length];
        var knots = new double[controls.Length + 4];
        controls[0] = points[0];
        controls[^1] = points[^1];
        var length = 0d;
        for (var i = 1; i < points.Length; i++)
        {
            var chord = chords[i + 1];
            var magnitude = chord.Length;
            var chordDirection = chord.Divide(magnitude);
            var tangentSum = tangents[i - 1].Add(tangents[i]);
            var a = 16 - tangentSum.LengthSquared;
            var b = 12 * chordDirection.Dot(tangentSum);
            // The positive handle length solves the native quadratic in units of chord length.
            var width = magnitude * ((Math.Sqrt(b * b + 144 * a) - b) / (2 * a));
            var handle = Math.ScaleB(width / 3, exponent);
            var left = points[i - 1].Along(tangents[i - 1], handle);
            var right = points[i].Along(tangents[i], -handle);
            var next = length + width;
            if (!(length < next) || !left.IsFinite || !right.IsFinite || left == points[i - 1] || right == points[i])
                return null;
            length = next;
            controls[2 * i - 1] = left;
            controls[2 * i] = right;
            knots[2 * i + 2] = length;
        }

        var previous = 0d;
        for (var i = 4; i < controls.Length; i += 2)
        {
            var parameter = knots[i] / length;
            if (!(previous < parameter && parameter < 1))
                return null;
            knots[i] = knots[i + 1] = previous = parameter;
        }
        knots.AsSpan(controls.Length).Fill(1);
        return new(3, controls, knots);
    }

    private static bool TryPrepareInterpolationChords(ReadOnlySpan<Point3d> points,
        out Vector3d[] chords, out int exponent, out bool hasCollapse)
    {
        chords = new Vector3d[points.Length + 3];
        var maxChordComponent = 0d;
        hasCollapse = false;
        for (var i = 1; i < points.Length; i++)
        {
            var chord = points[i].OffsetFrom(points[i - 1]);
            chords[i + 1] = chord;
            maxChordComponent = Math.Max(maxChordComponent, chord.MaximumMagnitude);
            hasCollapse |= chord == default;
        }
        // A shared power of two keeps the cross products and the chord quadratic in range.
        exponent = Math.ILogB(maxChordComponent);
        if (!(maxChordComponent > 0 && double.IsFinite(maxChordComponent)))
            return false;
        for (var i = 2; i < chords.Length - 2; i++)
        {
            var chord = chords[i];
            chords[i] = new(Math.ScaleB(chord.X, -exponent), Math.ScaleB(chord.Y, -exponent), Math.ScaleB(chord.Z, -exponent));
        }
        if (points.Length == 2)
            Array.Fill(chords, chords[2]);
        else if (HasInterpolationSeam(points))
        {
            chords[0] = chords[^4];
            chords[1] = chords[^3];
            chords[^2] = chords[2];
            chords[^1] = chords[3];
        }
        else
        {
            chords[1] = chords[2].Scale(2).Subtract(chords[3]);
            chords[0] = chords[1].Scale(2).Subtract(chords[2]);
            chords[^2] = chords[^3].Scale(2).Subtract(chords[^4]);
            chords[^1] = chords[^2].Scale(2).Subtract(chords[^3]);
        }

        return true;
    }

    private static bool HasInterpolationSeam(ReadOnlySpan<Point3d> points) =>
        points[^1].OffsetFrom(points[0]).Length < 1e-7;

    private static Vector3d[]? EstimateAkimaTangents(ReadOnlySpan<Vector3d> chords, int exponent)
    {
        var tangents = new Vector3d[chords.Length - 3];
        var areaTolerance = Math.ScaleB(1e-9, -2 * exponent);
        for (var i = 0; i < tangents.Length; i++)
        {
            var left = chords[i].Cross(chords[i + 1]).Length;
            var right = chords[i + 2].Cross(chords[i + 3]).Length;
            var fraction = left + right > areaTolerance ? left / (left + right) : .5;
            var direction = chords[i + 1].Scale(1 - fraction).Add(chords[i + 2].Scale(fraction));
            if (!direction.TryNormalizeDirection(out tangents[i]))
                return null;
        }
        return tangents;
    }
}
