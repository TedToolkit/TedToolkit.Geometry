// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CompositeCurve::compute_projected_loop_orientation in SolidCore. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The order of a curve loop when projected along a reference normal.</summary>
public enum ProjectedLoopOrientation
{
    /// <summary>The projected area is zero or the sampling cannot determine its sign.</summary>
    Undetermined,
    /// <summary>The loop has positive projected area.</summary>
    Counterclockwise,
    /// <summary>The loop has negative projected area.</summary>
    Clockwise,
}

public sealed partial class CompositeCurve3d
{
    /// <summary>Determines the winding of the segment traversal projected onto the plane normal to the supplied direction.</summary>
    /// <param name="normal">The finite nonzero viewing normal. Its magnitude does not affect the result.</param>
    /// <param name="sampleBounds">The XY bounds of the spatial samples, including samples from refinement passes.</param>
    /// <returns>The projected winding or an undetermined result for an unresolved signed area.</returns>
    /// <remarks>The sampled polygon closes from the last point to the first. The traversal flags determine each segment's direction.</remarks>
    /// <exception cref="ArgumentException">The normal is zero or nonfinite.</exception>
    /// <exception cref="InvalidOperationException">There are no samples from which to form a polygon.</exception>
    /// <exception cref="ArithmeticException">The polygon area or enclosure exceeds the finite range.</exception>
    public ProjectedLoopOrientation GetProjectedLoopOrientation(Vector3d normal, out Bounds2d sampleBounds)
    {
        if (!normal.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero normal is required.", nameof(normal));

        sampleBounds = default;
        var polygon = new List<Point3d>();
        var previous = 0d;
        var degrees = 10d;
        for (var pass = 0; pass < 3; pass++, degrees /= 10)
        {
            polygon.Clear();
            var box = default(Bounds3d);
            foreach (var segment in _segments)
            {
                var first = polygon.Count;
                AppendProjectionSamples(segment.Curve, degrees, polygon);
                if (segment.Reversed)
                    polygon.Reverse(first, polygon.Count - first);
                for (var i = first; i < polygon.Count; i++)
                {
                    var point = polygon[i];
                    if (!point.IsFinite)
                        throw new ArithmeticException("A loop sample exceeds the finite coordinate range.");
                    box = box.Include(point);
                    sampleBounds = sampleBounds.Include(new(point.X, point.Y));
                }
            }

            if (polygon.Count == 0)
                throw new InvalidOperationException("The traversal has no samples to orient.");
            var ratio = ReadProjectedAreaRatio(polygon, box, unit);
            if (ratio != 0 && previous != 0 && Math.Sign(ratio) != Math.Sign(previous))
                break;
            var threshold = pass == 2 ? 1e-6 : .01;
            if (ratio > threshold)
                return ProjectedLoopOrientation.Counterclockwise;
            if (ratio < -threshold)
                return ProjectedLoopOrientation.Clockwise;
            previous = ratio;
        }
        return ProjectedLoopOrientation.Undetermined;
    }

    private static void AppendProjectionSamples(ICurve3d curve, double degrees, List<Point3d> polygon)
    {
        if (curve is LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 })
        {
            polygon.Add(curve.Evaluate(curve.DomainStart));
            polygon.Add(curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left));
            return;
        }
        try
        {
            foreach (var sample in curve.Tessellate(new(AngleRadians: degrees * (Math.PI / 180), MinimumSegments: 3)))
                polygon.Add(sample.Point);
        }
        catch (ArithmeticException)
        {
            // SolidCore skips a curve whose tessellation cannot meet the sampling criteria.
        }
    }

    private static double ReadProjectedAreaRatio(List<Point3d> polygon, Bounds3d box, Vector3d normal)
    {
        // Half extents avoid overflow when the full width exceeds the finite range.
        var min = box.Min;
        var max = box.Max;
        var x = max.X * .5 - min.X * .5;
        var y = max.Y * .5 - min.Y * .5;
        var z = max.Z * .5 - min.Z * .5;
        var scale = Math.Max(x, Math.Max(y, z));
        if (scale == 0)
            return 0;

        var xx = Math.Abs(normal.X);
        var yy = Math.Abs(normal.Y);
        var zz = Math.Abs(normal.Z);
        var (extent, first, second) = xx <= yy && xx <= zz ? (x, y, z) :
            yy <= zz ? (y, z, x) : (z, x, z);
        const double minimumHalfExtent = .5e-12;
        if (!(extent > minimumHalfExtent && double.Hypot(first, second) > minimumHalfExtent))
            return 0;

        var boxArea = (extent / scale) * double.Hypot(first / scale, second / scale);
        var origin = polygon[0];
        var previous = default(Vector3d);
        var sum = new CompensatedSum();
        for (var i = 1; i < polygon.Count; i++)
        {
            var point = polygon[i];
            var delta = new Vector3d((point.X * .5 - origin.X * .5) / scale,
                (point.Y * .5 - origin.Y * .5) / scale, (point.Z * .5 - origin.Z * .5) / scale);
            sum.Add(previous.Cross(delta).Dot(normal));
            previous = delta;
        }
        var area = sum.Value;
        var ratio = boxArea > Math.Abs(area) * (1e-24 * polygon.Count) ? area / boxArea : 0;
        return double.IsFinite(ratio) ? ratio : throw new ArithmeticException("The projected loop area exceeds the finite range.");
    }
}
