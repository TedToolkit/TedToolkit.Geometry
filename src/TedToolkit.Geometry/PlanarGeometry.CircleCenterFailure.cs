// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geom/geom_utility/p1.rs::circle_center_from_3_points and error/geom.rs.

using System.Diagnostics.CodeAnalysis;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A geometric refusal from the three-point planar circle construction.</summary>
public abstract record CircleCenterFailure
{
    private CircleCenterFailure() { }

    /// <summary>Two of the input points are within the construction's coincidence tolerance.</summary>
    public sealed record CoincidentPoints : CircleCenterFailure
    {
        /// <inheritdoc/>
        public override string ToString() => "two of the points coincide";
    }

    /// <summary>The points were rejected by the line distance or the determinant check.</summary>
    /// <param name="Measure">The perpendicular distance or the signed determinant at the site of refusal.</param>
    public sealed record CollinearPoints(double Measure) : CircleCenterFailure
    {
        /// <inheritdoc/>
        public override string ToString()
        {
            if (!double.IsFinite(Measure))
                return $"the points are collinear (measure {(double.IsNaN(Measure) ? "NaN" : double.IsNegative(Measure) ? "-inf" : "inf")})";
            var text = Math.Abs(Measure).ToString("R", CultureInfo.InvariantCulture);
            var negative = double.IsNegative(Measure) ? "-" : "";
            int e = text.IndexOf('E');
            string mantissa;
            int exponent;
            if (e >= 0)
            {
                mantissa = text[..e];
                exponent = int.Parse(text.AsSpan(e + 1), CultureInfo.InvariantCulture);
            }
            else
            {
                int point = text.IndexOf('.');
                var digits = text.Replace(".", "", StringComparison.Ordinal);
                int first = 0;
                while (first < digits.Length - 1 && digits[first] == '0')
                    first++;
                exponent = (point < 0 ? text.Length : point) - first - 1;
                mantissa = digits[first..].TrimEnd('0');
                if (mantissa.Length == 0)
                    mantissa = "0";
                else if (mantissa.Length > 1)
                    mantissa = mantissa.Insert(1, ".");
            }
            return FormattableString.Invariant($"the points are collinear (measure {negative}{mantissa}e{exponent})");
        }
    }
}

public static partial class PlanarGeometry
{
    /// <summary>Fits a circle using the SolidCore coincidence and collinearity limits and returns the cause of a refusal.</summary>
    /// <remarks>The coincidence threshold depends on the magnitudes of the first and third point in this coordinate system.</remarks>
    /// <exception cref="ArgumentException">A point is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The intermediate construction exceeds double precision.</exception>
    public static bool TryGetCircleCenter(Point2d first, Point2d second, Point2d third, out Point2d center,
        [NotNullWhen(false)] out CircleCenterFailure? failure)
    {
        if (!first.IsFinite || !second.IsFinite || !third.IsFinite)
            throw new ArgumentException("Circle construction requires finite points.");
        center = default;
        var a = new Vector2d(first.X, first.Y);
        var b = new Vector2d(second.X, second.Y);
        var c = new Vector2d(third.X, third.Y);
        var tolerance = 1e-6 * (1 + a.MaximumMagnitude + c.MaximumMagnitude);
        var square = tolerance * tolerance;
        var ac = third.OffsetFrom(first);
        var ab = second.OffsetFrom(first);
        var acSquared = ac.LengthSquared;
        var abSquared = ab.LengthSquared;
        var bcSquared = third.DistanceSquaredTo(second);
        if (abSquared < square || bcSquared < square || acSquared < square)
        {
            failure = new CircleCenterFailure.CoincidentPoints();
            return false;
        }
        if (!double.IsFinite(square) || !double.IsFinite(acSquared) || !double.IsFinite(abSquared) || !double.IsFinite(bcSquared))
            throw new ArithmeticException("The squared distance exceeds double precision.");
        var distance = first.Along(ac, ab.Dot(ac) / acSquared).DistanceTo(second);
        if (distance < 2 * EffectiveZero * acSquared)
        {
            failure = new CircleCenterFailure.CollinearPoints(distance);
            return false;
        }
        var a00 = 2 * (a.X - b.X);
        var a01 = 2 * (a.Y - b.Y);
        var a10 = 2 * (b.X - c.X);
        var a11 = 2 * (b.Y - c.Y);
        var b0 = a.Dot(a) - b.Dot(b);
        var b1 = b.Dot(b) - c.Dot(c);
        var determinant = a00 * a11 - a10 * a01;
        var x = b0 * a11 - b1 * a01;
        var y = a00 * b1 - a10 * b0;
        if (!double.IsFinite(distance) || !double.IsFinite(determinant) || !double.IsFinite(x) || !double.IsFinite(y))
            throw new ArithmeticException("The circle construction exceeds double precision.");
        if (Math.Abs(determinant) < Math.Abs(x) * EffectiveZero || Math.Abs(determinant) < Math.Abs(y) * EffectiveZero)
        {
            failure = new CircleCenterFailure.CollinearPoints(determinant);
            return false;
        }
        center = new(x / determinant, y / determinant);
        if (!center.IsFinite)
            throw new ArithmeticException("The circle center exceeds double precision.");
        failure = null;
        return true;
    }
}
