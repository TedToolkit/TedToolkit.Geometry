// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the coordinate frames and tight pseudo box in geom/point_set.rs.

namespace TedToolkit.Geometry;

/// <summary>Describes the axis-aligned and oriented enclosures of a set of points.</summary>
/// <param name="AxisAligned">The coordinate extent of the input points.</param>
/// <param name="Oriented">The enclosure in the fitted or requested basis, refined in its first two axes.</param>
/// <param name="Centroid">The arithmetic mean of the points, or the origin for an empty set.</param>
public readonly record struct PointSetBounds3d(Bounds3d AxisAligned, PseudoBox3d Oriented, Point3d Centroid);

public static partial class PointSetFitting
{
    private const double BoundaryTolerance = 1e-12;

    /// <summary>Builds an axis-aligned extent and an oriented enclosure for spatial samples.</summary>
    /// <param name="points">Finite sample positions, including repeated samples.</param>
    /// <param name="tolerance">The finite nonnegative distance tolerance for fitting the point-set dimension.</param>
    /// <param name="bounds">The two enclosures and the centroid on success. Empty input has empty enclosures.</param>
    /// <param name="thirdAxis">An optional finite nonzero direction that fixes the oriented enclosure's third axis.</param>
    /// <param name="planeNormal">An optional finite nonzero normal that supplies the plane for refinement without fitting one.</param>
    /// <remarks>The enclosure tries in-plane rotations to reduce its base area. For planar samples it also tries
    /// alignment with a projected boundary chord. Every candidate is measured against the original spatial points.</remarks>
    /// <returns>False for an invalid input direction, tolerance or point, or when the fit or enclosure cannot be computed.</returns>
    public static bool TryGetOrientedBounds(ReadOnlySpan<Point3d> points, double tolerance, out PointSetBounds3d bounds,
        Vector3d? thirdAxis = null, Vector3d? planeNormal = null)
    {
        bounds = default;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)) ||
            !TryGetCentroid(points, out var centroid) ||
            !TryGetPointSetAxes(points, tolerance, thirdAxis, planeNormal, out var axes, out var kind))
            return false;

        var axisAligned = Bounds3d.Empty;
        foreach (var point in points)
            axisAligned = axisAligned.Include(point);

        var (x, y, z) = axes;
        if (!TryBuildPointBox(points, x, y, z, out var best))
            return false;
        if (points.Length > 1)
        {
            for (var i = 1; i <= 5; i++)
                TryImprovePointBox(points, x, y, z, i * (Math.PI / 12), ref best);
            if (kind is PointSetKind.Linear or PointSetKind.Planar && TryGetHullAlignment(points, best, out var angle))
            {
                (x, y, z) = best.Basis;
                TryImprovePointBox(points, x, y, z, angle, ref best);
            }
        }
        bounds = new(axisAligned, best, centroid);
        return true;
    }

    internal static bool TryGetPointSetAxes(ReadOnlySpan<Point3d> points, double tolerance, Vector3d? thirdAxis,
        Vector3d? planeNormal, out (Vector3d X, Vector3d Y, Vector3d Z) axes, out PointSetKind kind)
    {
        axes = (new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
        kind = PointSetKind.Planar;
        var fit = default(PointSetFit3d);
        if (planeNormal is { } suppliedNormal)
        {
            if (!suppliedNormal.TryNormalizeDirection(out var normal))
                return false;
            planeNormal = normal;
        }
        else
        {
            if (!TryFitPlane(points, tolerance, out fit))
                return false;
            kind = fit.Kind;
        }

        if ((thirdAxis ?? planeNormal ?? fit.PlaneNormal) is { } fixedZ)
        {
            if (!fixedZ.TryNormalizeDirection(out var z) || !Frame3d.TryCreateAxes(z, null, out z, out var x, out var y))
                return false;
            axes = (x, y, z);
        }
        else if (fit.Line is { } line)
        {
            if (!Frame3d.TryCreateAxes(line.Direction, null, out var x, out var y, out var z))
                return false;
            axes = (x, y, z);
        }
        return true;
    }

    private static bool TryBuildPointBox(ReadOnlySpan<Point3d> points, Vector3d x, Vector3d y, Vector3d z, out PseudoBox3d box)
    {
        if (!PseudoBox3d.TryCreate(x, y, z, Bounds3d.Empty, out box))
            return false;
        (x, y, z) = box.Basis;
        var intervals = Bounds3d.Empty;
        foreach (var point in points)
        {
            var vector = point.OffsetFrom(default);
            var coordinate = new Point3d(vector.Dot(x), vector.Dot(y), vector.Dot(z));
            if (!coordinate.IsFinite)
            {
                var scaled = ScaledVector3d.From(vector);
                coordinate = new(scaled.Dot(ScaledVector3d.From(x)).ToDouble(), scaled.Dot(ScaledVector3d.From(y)).ToDouble(),
                    scaled.Dot(ScaledVector3d.From(z)).ToDouble());
                if (!coordinate.IsFinite)
                    return false;
            }
            intervals = intervals.Include(coordinate);
        }
        box = box.WithIntervals(intervals);
        return true;
    }

    private static void TryImprovePointBox(ReadOnlySpan<Point3d> points, Vector3d x, Vector3d y, Vector3d z,
        double angle, ref PseudoBox3d best)
    {
        var (sine, cosine) = Math.SinCos(angle);
        var first = x.Scale(cosine).Add(y.Scale(sine));
        var second = y.Scale(cosine).Subtract(x.Scale(sine));
        if (!TryBuildPointBox(points, first, second, z, out var candidate))
            return;
        var area = PointBoxArea(candidate);
        var previous = PointBoxArea(best);
        if (previous.Subtract(area).Significand > 0)
            best = candidate;
    }

    private static ScaledNumber PointBoxArea(PseudoBox3d box)
    {
        var min = box.Intervals.Min;
        var max = box.Intervals.Max;
        var width = ScaledNumber.From(max.X).Subtract(ScaledNumber.From(min.X));
        var height = ScaledNumber.From(max.Y).Subtract(ScaledNumber.From(min.Y));
        return width.Multiply(height);
    }

    private static bool TryGetHullAlignment(ReadOnlySpan<Point3d> points, PseudoBox3d box, out double angle)
    {
        angle = 0;
        var (x, y, _) = box.Basis;
        var xInterval = box.GetInterval(0);
        var yInterval = box.GetInterval(1);
        // The order is X minimum, X maximum, Y minimum, Y maximum.
        Span<int> indices = stackalloc int[4];
        Span<int> counts = stackalloc int[4];
        indices.Clear();
        counts.Clear();
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i].OffsetFrom(default);
            var onX = xInterval.Classify(point.Dot(x), BoundaryTolerance);
            var onY = yInterval.Classify(point.Dot(y), BoundaryTolerance);
            if (!Mark(onX, 0, i, indices, counts) || !Mark(onY, 2, i, indices, counts))
                return false;
        }

        Span<double> minimum = stackalloc double[4];
        Span<double> maximum = stackalloc double[4];
        minimum.Fill(double.PositiveInfinity);
        maximum.Fill(double.NegativeInfinity);
        for (var i = 0; i < points.Length; i++)
        {
            if (indices.Contains(i))
                continue;
            for (var side = 0; side < indices.Length; side++)
            {
                // Ignore height above the enclosure plane when measuring a boundary chord.
                var difference = points[i].OffsetFrom(points[indices[side]]);
                var px = difference.Dot(x);
                var py = difference.Dot(y);
                if (!(double.IsFinite(px) && double.IsFinite(py)))
                    return false;
                var cross = side < 2 ? -px : py;
                var dot = side < 2 ? py : px;
                var turn = double.Hypot(px, py) < 10 * BoundaryTolerance ? 0 : Math.Atan2(cross == 0 ? 0 : cross, dot);
                minimum[side] = Math.Min(minimum[side], turn);
                maximum[side] = Math.Max(maximum[side], turn);
            }
        }

        var positiveX = Math.Min(minimum[1], minimum[0] + Math.PI);
        var negativeX = Math.Max(maximum[1] - Math.PI, maximum[0]);
        var positiveY = Math.Min(minimum[3] + Math.PI, minimum[2]);
        var negativeY = Math.Max(maximum[3], maximum[2] - Math.PI);
        var positive = Math.Min(positiveX, positiveY);
        var negative = Math.Max(negativeX, negativeY);
        angle = positive > -negative ? positive : negative;
        return double.IsFinite(angle);

        static bool Mark(IntervalPointLocation location, int offset, int index, Span<int> indices, Span<int> counts)
        {
            if (location is not (IntervalPointLocation.Start or IntervalPointLocation.End))
                return true;
            var side = offset + (location == IntervalPointLocation.Start ? 0 : 1);
            indices[side] = index;
            return ++counts[side] <= 1;
        }
    }
}
