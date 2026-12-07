// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_FitSrfCalcParams and the derivative-free minimizer used for its projected rectangle, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Assigns UV coordinates to scattered spatial samples on a fitted projection plane.</summary>
    /// <param name="points">At least three finite points spanning a nondegenerate projected rectangle.</param>
    /// <param name="domain">The requested finite UV rectangle, or null for the unit square.</param>
    /// <returns>One parameter pair per point, in input order.</returns>
    /// <exception cref="ArgumentException">The point count, coordinates, or rectangle are invalid.</exception>
    /// <exception cref="ArithmeticException">The plane or parameter ranges cannot be determined.</exception>
    public static Point2d[] ParameterizeScatteredPoints(ReadOnlySpan<Point3d> points, Bounds2d? domain = null)
    {
        ValidateScatteredSamples(points, 3);
        var target = ScatteredParameterDomain(domain);
        if (!PointSetFitting.TryFitPoint(points, 0, out var center) || !(center.MaximumCentroidDistance > 0))
            throw new ArithmeticException("The samples cannot define a projection plane.");
        var origin = ScatteredCentroid(points, center.Centroid);
        var radius = center.MaximumCentroidDistance;
        // Use the native covariance scale within the normal floating-point range.
        var scale = radius is >= 1e-140 and <= 1e140 ? 1 : radius;
        var normal = FitScatteredPlaneNormal(points, origin, scale);
        var x = normal.Cross(new(1, 0, 0));
        var candidate = normal.Cross(new(0, 1, 0));
        if (candidate.Length > x.Length)
            x = candidate;
        candidate = normal.Cross(new(0, 0, 1));
        if (candidate.Length > x.Length)
            x = candidate;
        if (!x.TryNormalizeDirection(out var alongU) || !normal.Cross(alongU).TryNormalizeDirection(out var alongV))
            throw new ArithmeticException("The plane basis cannot be constructed.");

        var projected = new Point2d[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var offset = points[i].OffsetFrom(origin);
            projected[i] = new(offset.Dot(alongU), offset.Dot(alongV));
        }
        var rotation = PickScatteredRectangleAngle(projected) * (Math.PI / 180);
        var (sine, cosine) = Math.SinCos(rotation);
        for (var i = 0; i < projected.Length; i++)
        {
            var point = projected[i];
            projected[i] = new(point.X * cosine + point.Y * sine, point.Y * cosine - point.X * sine);
        }
        return MapScatteredParameters(projected, target);
    }

    /// <summary>Assigns UV coordinates by projecting onto a supplied plane and resolving the two in-plane coordinates.</summary>
    /// <param name="points">At least two finite samples with nonzero extent in both coordinates.</param>
    /// <param name="plane">The finite projection plane.</param>
    /// <param name="directionU">The nonzero axis vector for the first coordinate.</param>
    /// <param name="directionV">The nonzero axis vector for the second coordinate.</param>
    /// <param name="domain">The requested finite UV rectangle, or null for the unit square.</param>
    /// <returns>One parameter pair per point, in input order.</returns>
    /// <remarks>Axis vectors are normalized and their oriented cross product must be within half a radian of the plane normal.</remarks>
    /// <exception cref="ArgumentException">The samples, axes, plane, or rectangle are invalid.</exception>
    /// <exception cref="ArithmeticException">The projection does not have two finite parameter ranges.</exception>
    public static Point2d[] ParameterizeScatteredPoints(ReadOnlySpan<Point3d> points, Plane3d plane,
        Vector3d directionU, Vector3d directionV, Bounds2d? domain = null)
    {
        ValidateScatteredSamples(points, 2);
        var target = ScatteredParameterDomain(domain);
        if (!plane.Origin.IsFinite || !plane.Normal.TryNormalizeDirection(out var normal) ||
            !directionU.TryNormalizeDirection(out var u) || !directionV.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var across) || across.Dot(normal) < Math.Cos(.5))
            throw new ArgumentException("Supply a finite plane and independent oriented projection axes.");

        var axesDot = u.Dot(v);
        var determinant = 1 - axesDot * axesDot;
        if (!(determinant > 0))
            throw new ArgumentException("The projection axes must be independent.", nameof(directionV));
        var projected = new Point2d[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var offset = points[i].OffsetFrom(plane.Origin);
            offset = offset.Subtract(normal.Scale(offset.Dot(normal)));
            var first = offset.Dot(u);
            var second = (offset.Dot(v) - first * axesDot) / determinant;
            projected[i] = new(first - second * axesDot, second);
        }
        return MapScatteredParameters(projected, target);
    }

    private static void ValidateScatteredSamples(ReadOnlySpan<Point3d> points, int minimumCount)
    {
        if (points.Length < minimumCount)
            throw new ArgumentException("There are too few spatial samples.", nameof(points));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("The samples must be finite.", nameof(points));
    }

    private static Bounds2d ScatteredParameterDomain(Bounds2d? domain)
    {
        var rectangle = domain ?? new Bounds2d(0, 0, 1, 1);
        if (rectangle.U.BoundaryKind != IntervalBoundaryKind.Bounded ||
            rectangle.V.BoundaryKind != IntervalBoundaryKind.Bounded ||
            !(rectangle.Width > 0 && double.IsFinite(rectangle.Width) &&
              rectangle.Height > 0 && double.IsFinite(rectangle.Height)))
            throw new ArgumentException("The parameter rectangle must have finite, positive widths.", nameof(domain));
        return rectangle;
    }

    private static Point3d ScatteredCentroid(ReadOnlySpan<Point3d> points, Point3d fallback)
    {
        Vector3d sum = default;
        foreach (var point in points)
            sum = sum.Add(new(point.X, point.Y, point.Z));
        var mean = sum.Scale(1d / points.Length);
        return mean.IsFinite ? new(mean.X, mean.Y, mean.Z) : fallback;
    }

    private static Vector3d FitScatteredPlaneNormal(ReadOnlySpan<Point3d> points, Point3d origin, double scale)
    {
        var xx = 0d;
        var xy = 0d;
        var xz = 0d;
        var yy = 0d;
        var yz = 0d;
        var zz = 0d;
        foreach (var point in points)
        {
            var delta = point.OffsetFrom(origin).Divide(scale);
            xx += delta.X * delta.X;
            xy += delta.X * delta.Y;
            xz += delta.X * delta.Z;
            yy += delta.Y * delta.Y;
            yz += delta.Y * delta.Z;
            zz += delta.Z * delta.Z;
        }
        var scatter = new DenseMatrix(3, 3, [xx, xy, xz, xy, yy, yz, xz, yz, zz]);
        Span<double> eigenvalues = stackalloc double[3];
        if (!scatter.TryGetTridiagonalEigensystem(eigenvalues, out var vectors))
            throw new ArithmeticException("The fitted plane eigensystem did not converge.");
        var least = 0;
        for (var axis = 1; axis < 3; axis++)
            if (eigenvalues[axis] < eigenvalues[least])
                least = axis;
        var normal = new Vector3d(vectors[0, least], vectors[1, least], vectors[2, least]);
        if (!normal.TryNormalizeDirection(out var unit))
            throw new ArithmeticException("The fitted plane has no finite normal.");
        return unit;
    }

    private static Point2d[] MapScatteredParameters(Point2d[] projected, Bounds2d target)
    {
        var xmin = double.PositiveInfinity;
        var ymin = double.PositiveInfinity;
        var xmax = double.NegativeInfinity;
        var ymax = double.NegativeInfinity;
        foreach (var point in projected)
        {
            xmin = Math.Min(xmin, point.X);
            xmax = Math.Max(xmax, point.X);
            ymin = Math.Min(ymin, point.Y);
            ymax = Math.Max(ymax, point.Y);
        }
        var width = xmax - xmin;
        var height = ymax - ymin;
        if (!(width > 0 && double.IsFinite(width) && height > 0 && double.IsFinite(height)))
            throw new ArithmeticException("The projected points need finite extents in both directions.");
        for (var i = 0; i < projected.Length; i++)
        {
            var point = projected[i];
            projected[i] = new(double.Lerp(target.Min.X, target.Max.X, (point.X - xmin) / width),
                double.Lerp(target.Min.Y, target.Max.Y, (point.Y - ymin) / height));
        }
        return projected;
    }

    private static double PickScatteredRectangleAngle(Point2d[] projected)
    {
        ReadOnlySpan<double> angles = [-10, 0, 15, 35, 53, 75, 98, 108];
        Span<double> areas = stackalloc double[angles.Length];
        var best = 1;
        for (var i = 1; i < angles.Length - 1; i++)
        {
            areas[i] = MeasureRotatedRectangle(projected, angles[i]);
            if (areas[i] < areas[best])
                best = i;
        }
        var left = best - 1;
        while (left > 0 && areas[left] <= areas[best])
            left--;
        if (left == 0 && MeasureRotatedRectangle(projected, angles[left]) <= areas[best])
            return angles[best];
        var right = best + 1;
        while (right < angles.Length - 1 && areas[right] <= areas[best])
            right++;
        if (right == angles.Length - 1 && MeasureRotatedRectangle(projected, angles[right]) <= areas[best])
            return angles[best];
        return FindBracketedMinimum(angle => MeasureRotatedRectangle(projected, angle),
            angles[left], angles[best], angles[right], areas[best], 1e-5, 0);
    }

    private static double MeasureRotatedRectangle(ReadOnlySpan<Point2d> samples, double degrees)
    {
        var (sine, cosine) = Math.SinCos(degrees * (Math.PI / 180));
        var xmin = double.PositiveInfinity;
        var ymin = double.PositiveInfinity;
        var xmax = double.NegativeInfinity;
        var ymax = double.NegativeInfinity;
        foreach (var point in samples)
        {
            var x = cosine * point.X + sine * point.Y;
            var y = cosine * point.Y - sine * point.X;
            xmin = Math.Min(xmin, x);
            xmax = Math.Max(xmax, x);
            ymin = Math.Min(ymin, y);
            ymax = Math.Max(ymax, y);
        }
        return (xmax - xmin) * (ymax - ymin);
    }

    private static double FindBracketedMinimum(Func<double, double> measure, double left, double center,
        double right, double initial, double relativeTolerance, double valueTolerance)
    {
        var x = center;
        var w = center;
        var v = center;
        var fx = initial;
        var fw = initial;
        var fv = initial;
        var previous = 0d;
        var step = 0d;
        for (var iteration = 0; iteration < 100; iteration++)
        {
            var midpoint = .5 * (left + right);
            var tolerance = relativeTolerance * Math.Abs(x) + 1e-14;
            if (Math.Abs(x - midpoint) <= 2 * tolerance - .5 * (right - left))
                break;
            var golden = true;
            if (Math.Abs(previous) > tolerance)
            {
                var r = (x - w) * (fx - fv);
                var q = (x - v) * (fx - fw);
                var p = q * (x - v) - r * (x - w);
                q = 2 * (q - r);
                if (q > 0)
                    p = -p;
                q = Math.Abs(q);
                var interval = previous;
                previous = step;
                if (Math.Abs(p) < Math.Abs(.5 * q * interval) && p > q * (left - x) && p < q * (right - x))
                {
                    step = p / q;
                    if (x + step - left < 2 * tolerance || right - (x + step) < 2 * tolerance)
                        step = midpoint >= x ? tolerance : -tolerance;
                    golden = false;
                }
            }
            if (golden)
            {
                previous = x >= midpoint ? left - x : right - x;
                step = .381966 * previous;
            }
            var u = x + (Math.Abs(step) >= tolerance ? step : step >= 0 ? tolerance : -tolerance);
            var fu = measure(u);
            if (fu <= valueTolerance)
                return u;
            if (fu <= fx)
            {
                if (u >= x)
                    left = x;
                else
                    right = x;
                (v, w, x) = (w, x, u);
                (fv, fw, fx) = (fw, fx, fu);
            }
            else
            {
                if (u < x)
                    left = u;
                else
                    right = u;
                if (fu <= fw || w == x)
                {
                    (v, w) = (w, u);
                    (fv, fw) = (fw, fu);
                }
                else if (fu <= fv || v == x || v == w)
                    (v, fv) = (u, fu);
            }
        }
        return x;
    }
}
