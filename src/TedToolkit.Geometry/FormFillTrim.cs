// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim, rectangle and trim inclusion in geom/form_fill/rechart/chart.rs.

namespace TedToolkit.Geometry;

/// <summary>An ordered parameter-space boundary used to qualify a fill.</summary>
public sealed class FormFillTrim
{
    private const int MaximumPoints = 1 << 20;
    private readonly Point2d[] _points;

    /// <summary>Copies a finite closed polygon described by successive points, with implicit closure.</summary>
    /// <exception cref="ArgumentException">The polygon is unbounded, has too few points, or has an invalid parameter rectangle.</exception>
    public FormFillTrim(ReadOnlySpan<Point2d> points)
    {
        if (points.Length is < 3 or > MaximumPoints)
            throw new ArgumentException("The trim must contain between three and 1048576 points.", nameof(points));
        var low = points[0];
        var high = low;
        var area = 0d;
        var orthogonal = true;
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i];
            if (!point.IsFinite)
                throw new ArgumentException("Every trim point must be finite.", nameof(points));
            low = new(Math.Min(low.X, point.X), Math.Min(low.Y, point.Y));
            high = new(Math.Max(high.X, point.X), Math.Max(high.Y, point.Y));
            // Traverse the explicit edges before closing the wire to preserve the area sum's order.
            var next = points[(i + 1) % points.Length];
            area += point.X * next.Y - point.Y * next.X;
            orthogonal &= next.X == point.X || next.Y == point.Y;
        }
        var rectangle = (high.X - low.X) * (high.Y - low.Y);
        if (!(rectangle > 0 && double.IsFinite(rectangle) && double.IsFinite(area)))
            throw new ArgumentException("The trim must have a finite, positive-area bounding rectangle.", nameof(points));
        Domain = new(low, high);
        IsRectangular = orthogonal && Math.Abs(Math.Abs(area * .5) - rectangle) <= rectangle * 1e-12;
        _points = points.ToArray();
    }

    /// <summary>Gets the ordered boundary with implicit closure.</summary>
    public ReadOnlySpan<Point2d> Points => _points;

    /// <summary>Gets the bounding rectangle in the source parameter coordinates.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets whether the orthogonal boundary covers the bounding rectangle by area.</summary>
    public bool IsRectangular { get; }

    /// <summary>Creates the four corners of a rectangle in positive parameter order.</summary>
    /// <exception cref="ArgumentException">The rectangle has an invalid domain.</exception>
    public static FormFillTrim FromRectangle(Bounds2d domain)
    {
        FormFillChart.ValidateDomain(domain);
        return new([domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)]);
    }

    /// <summary>Tests inclusion with the parameter-roundoff band at the trim rim.</summary>
    public bool Contains(Point2d point)
    {
        if (!point.IsFinite)
            return false;
        var inside = false;
        var previous = _points[^1];
        foreach (var next in _points)
        {
            var delta = next.OffsetFrom(previous);
            var relative = point.OffsetFrom(previous);
            var band = 1e-10 * (1 + Math.Abs(previous.X) + Math.Abs(previous.Y) + Math.Abs(next.X) + Math.Abs(next.Y));
            if (Math.Abs(delta.X * relative.Y - delta.Y * relative.X) <= band &&
                point.X >= Math.Min(previous.X, next.X) - band && point.X <= Math.Max(previous.X, next.X) + band &&
                point.Y >= Math.Min(previous.Y, next.Y) - band && point.Y <= Math.Max(previous.Y, next.Y) + band)
                return true;
            if ((previous.Y > point.Y) != (next.Y > point.Y) && point.X < previous.X + delta.X * relative.Y / delta.Y)
                inside = !inside;
            previous = next;
        }
        return inside;
    }
}
