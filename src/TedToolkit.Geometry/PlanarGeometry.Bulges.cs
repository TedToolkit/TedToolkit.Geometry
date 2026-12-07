// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/export_geometry/bulges.rs and bulge_arc and bulged_edge_points in prism/path_export.rs.

namespace TedToolkit.Geometry;

/// <summary>A vertex of a planar polyline and the signed bulge of its departing edge.</summary>
/// <param name="Point">The stored vertex.</param>
/// <param name="Bulge">The tangent of one quarter of the directed sweep. Zero represents a straight edge.</param>
public readonly record struct BulgedPathVertex(Point2d Point, double Bulge);

public static partial class PlanarGeometry
{
    /// <summary>The maximum work budget accepted by one bulged bounds query.</summary>
    public const int MaximumBulgedBoundsWork = 64 << 20;

    /// <summary>Reconstructs a directed circular arc from one polyline edge.</summary>
    /// <param name="from">The first point and departing bulge, nonzero and at most one in magnitude.</param>
    /// <param name="to">The distinct destination point.</param>
    /// <returns>The arc or null when there is no representable admitted circular support.</returns>
    public static ProfileArc? ReadBulgedArc(BulgedPathVertex from, Point2d to)
    {
        var (point, bulge) = from;
        if (!IsFinite(point) || !IsFinite(to) || !(Math.Abs(bulge) is > 0 and <= 1))
            return null;
        var chord = to.OffsetFrom(point);
        var length = double.Hypot(chord.X, chord.Y);
        if (!(length > 0 && double.IsFinite(length)))
            return null;
        var scale = (.25 * length) / bulge;
        var radius = Math.Abs(scale) * (1 + bulge * bulge);
        var midpoint = new Point2d(.5 * point.X + .5 * to.X, .5 * point.Y + .5 * to.Y);
        var center = midpoint.Along(new(-chord.Y / length, chord.X / length), scale * (1 - bulge * bulge));
        if (!HasFiniteCircleSupport(center, radius))
            return null;
        var radial = point.OffsetFrom(center);
        if (radial == default || !IsFinite(radial))
            return null;
        var start = Math.Atan2(radial.Y, radial.X);
        var sweep = 4 * Math.Atan(bulge);
        return double.IsFinite(start) && double.IsFinite(sweep) && sweep != 0
            ? new(center, radius, start, sweep) : null;
    }

    /// <summary>Reads the two stored endpoints and the cardinal extrema on one directed bulged edge.</summary>
    /// <param name="from">The first point and departing bulge. A zero bulge yields just the endpoints.</param>
    /// <param name="to">The destination point.</param>
    /// <returns>Two to six points in endpoint and cardinal-axis order.</returns>
    /// <exception cref="ArgumentException">A nonzero bulge cannot form an admitted finite arc.</exception>
    public static Point2d[] GetBulgedEdgePoints(BulgedPathVertex from, Point2d to)
    {
        if (from.Bulge == 0)
            return [from.Point, to];
        if (ReadBulgedArc(from, to) is not { } arc)
            throw new ArgumentException("The bulged edge has collapsed or nonfinite geometry.", nameof(from));
        var result = new List<Point2d>(6) { from.Point, to };
        var radius = arc.Radius;
        Add(0, new(radius, 0));
        Add(Math.PI / 2, new(0, radius));
        Add(Math.PI, new(-radius, 0));
        Add(3 * (Math.PI / 2), new(0, -radius));
        return [.. result];

        void Add(double angle, Vector2d offset)
        {
            var delta = PositiveRemainder(arc.SweepRadians > 0 ? angle - arc.StartAngleRadians : arc.StartAngleRadians - angle,
                Math.Tau);
            if (delta > Math.Abs(arc.SweepRadians))
                return;
            var point = arc.Center.Along(offset, 1);
            if (!IsFinite(point))
                throw new ArgumentException("A bulged edge extremum is not finite.", nameof(from));
            result.Add(point);
        }
    }

    /// <summary>Encloses the stored polyline vertices and all supporting circles of its bulged edges.</summary>
    /// <param name="vertices">At least two finite vertices with bulges of magnitude at most one.</param>
    /// <param name="closed">Whether the last edge ends at the first vertex.</param>
    /// <param name="bounds">The conservative box on success.</param>
    /// <param name="maximumVertices">An optional tighter vertex budget.</param>
    /// <param name="maximumWork">An optional tighter budget of vertex count plus 512 per edge.</param>
    /// <returns>True if the input and arithmetic are admitted. A closed path must omit a duplicated seam vertex.</returns>
    public static bool TryGetBulgedExportBounds(ReadOnlySpan<BulgedPathVertex> vertices, bool closed, out Bounds2d bounds,
        int maximumVertices = 200_000, int maximumWork = MaximumBulgedBoundsWork)
    {
        bounds = default;
        if (!AllowsBulgedBoundsWork(vertices.Length, closed, maximumVertices, maximumWork))
            return false;
        foreach (var v in vertices)
            if (!IsFinite(v.Point) || !(Math.Abs(v.Bulge) <= 1))
                return false;
        if (closed ? vertices[0].Point == vertices[^1].Point : vertices[^1].Bulge != 0)
            return false;
        try
        {
            var total = new Bounds2d(vertices[0].Point);
            var edges = closed ? vertices.Length : vertices.Length - 1;
            for (var i = 0; i < edges; i++)
            {
                var from = vertices[i];
                var to = vertices[(i + 1) % vertices.Length].Point;
                total = UnionExportBounds(total, new(from.Point, to));
                if (from.Bulge != 0)
                    total = UnionExportBounds(total, EncloseBulgedSupport(from, to));
            }
            bounds = total;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Checks the deterministic vertex and work budgets before accessing a bulged path's payload.</summary>
    public static bool AllowsBulgedBoundsWork(int count, bool closed, int maximumVertices, int maximumWork) =>
        count >= 2 && count <= Math.Min(maximumVertices, 200_000) &&
        count + 512L * (closed ? count : count - 1) <= Math.Min(maximumWork, MaximumBulgedBoundsWork);

    private static Bounds2d EncloseBulgedSupport(BulgedPathVertex from, Point2d to)
    {
        var x0 = (BulgedBoundsInterval)from.Point.X;
        var y0 = (BulgedBoundsInterval)from.Point.Y;
        var x1 = (BulgedBoundsInterval)to.X;
        var y1 = (BulgedBoundsInterval)to.Y;
        var b = (BulgedBoundsInterval)from.Bulge;
        var b2 = b * b;
        var divisor = 4 * b;
        var x = (x1 - x0) / divisor;
        var y = (y1 - y0) / divisor;
        var factor = 1 - b2;
        var cx = x0 / 2 + x1 / 2 - y * factor;
        var cy = y0 / 2 + y1 / 2 + x * factor;
        // The L1 norm bounds the radius without requiring a transcendental accuracy assumption.
        var r = ((x.Abs() + y.Abs()) * (1 + b2)).High;
        if (!(r > 0))
            throw new ArithmeticException("The bulged support radius has collapsed.");
        return new((cx - r).Low, (cy - r).Low, (cx + r).High, (cy + r).High);
    }

    private readonly record struct BulgedBoundsInterval
    {
        private BulgedBoundsInterval(double low, double high)
        {
            if (!(low <= high && NormalOrZero(low) && NormalOrZero(high)))
                throw new ArithmeticException("A bulged support interval has a nonfinite or subnormal bound.");
            Low = low;
            High = high;
        }

        internal double Low { get; }
        internal double High { get; }
        public static implicit operator BulgedBoundsInterval(double value) => new(value, value);
        public static BulgedBoundsInterval operator +(BulgedBoundsInterval a, BulgedBoundsInterval b) =>
            new(Sum(a.Low, b.Low).Low, Sum(a.High, b.High).High);
        public static BulgedBoundsInterval operator -(BulgedBoundsInterval a, BulgedBoundsInterval b) => a + new BulgedBoundsInterval(-b.High, -b.Low);
        public static BulgedBoundsInterval operator *(BulgedBoundsInterval a, BulgedBoundsInterval b) =>
            Hull(Product(a.Low, b.Low), Product(a.Low, b.High), Product(a.High, b.Low), Product(a.High, b.High));
        public static BulgedBoundsInterval operator /(BulgedBoundsInterval a, BulgedBoundsInterval b)
        {
            if (b.Low <= 0 && b.High >= 0)
                throw new ArithmeticException("A bulged support divisor contains zero.");
            return Hull(Quotient(a.Low, b.Low), Quotient(a.Low, b.High), Quotient(a.High, b.Low), Quotient(a.High, b.High));
        }
        internal BulgedBoundsInterval Abs() => new(Low <= 0 && High >= 0 ? 0 : Math.Min(Math.Abs(Low), Math.Abs(High)),
            Math.Max(Math.Abs(Low), Math.Abs(High)));
        private static BulgedBoundsInterval Sum(double a, double b) =>
            a == 0 ? b : b == 0 ? a : a == -b ? 0 : Round(a + b);
        private static BulgedBoundsInterval Product(double a, double b) =>
            a == 0 || b == 0 ? 0 : Math.Abs(a) == 1 ? a * b : Math.Abs(b) == 1 ? a * b : Round(a * b);
        private static BulgedBoundsInterval Quotient(double a, double b) =>
            a == 0 ? 0 : Math.Abs(b) == 1 ? a / b : Round(a / b);
        private static bool NormalOrZero(double value) => value == 0 || double.IsNormal(value);
        private static BulgedBoundsInterval Round(double value) => double.IsNormal(value)
            ? new(Math.BitDecrement(value), Math.BitIncrement(value))
            : throw new ArithmeticException("Bulged support arithmetic overflowed or underflowed.");
        private static BulgedBoundsInterval Hull(BulgedBoundsInterval a, BulgedBoundsInterval b, BulgedBoundsInterval c, BulgedBoundsInterval d) =>
            new(Math.Min(Math.Min(a.Low, b.Low), Math.Min(c.Low, d.Low)), Math.Max(Math.Max(a.High, b.High), Math.Max(c.High, d.High)));
    }
}
