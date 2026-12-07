// Follows closed_curve in SolidCore's eval/uv.rs.

namespace TedToolkit.Geometry;

internal static partial class SplineClosure
{
    private const double RelativeTolerance = 1e-9;

    internal static bool IsClosed(ICurve3d profile) => profile switch
    {
        BSplineCurve spline => IsClosed(spline.Degree, spline.Knots, spline.ControlPoints, spline.Weights),
        HomogeneousBSplineCurve spline => IsClosed(spline.Degree, spline.Knots, spline.ControlPoints),
        _ => false,
    };

    private static bool IsClosed(int degree, ReadOnlySpan<double> knots, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights)
    {
        if (!HasClampedEnds(degree, knots, points.Length) ||
            (!weights.IsEmpty && !WeightsMatch(weights[0], weights[^1])))
            return false;

        var bounds = new Bounds3d(points[0]);
        foreach (var point in points[1..])
            bounds = bounds.Include(point);
        return EndsMatch(points[0], points[^1], bounds.Size.Length);
    }

    private static bool IsClosed(int degree, ReadOnlySpan<double> knots, ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        if (!HasClampedEnds(degree, knots, controls.Length) || !WeightsMatch(controls[0].Weight, controls[^1].Weight) ||
            !controls[0].TryGetCartesianPoint(out var first) || !controls[^1].TryGetCartesianPoint(out var last))
            return false;

        var bounds = new Bounds3d(first, last);
        foreach (var control in controls[1..^1])
        {
            if (!control.TryGetCartesianPoint(out var point))
                return false;
            bounds = bounds.Include(point);
        }
        return EndsMatch(first, last, bounds.Size.Length);
    }

    private static bool HasClampedEnds(int degree, ReadOnlySpan<double> knots, int count)
    {
        if (degree < 1 || count < 2)
            return false;
        // The two outermost knots have no influence on endpoint interpolation.
        for (var i = 1; i < degree; i++)
            if (knots[i] != knots[degree] || knots[count + i] != knots[count])
                return false;
        return true;
    }

    private static bool WeightsMatch(double first, double last) =>
        Math.Abs(first - last) <= RelativeTolerance * Math.Max(Math.Abs(first), Math.Abs(last));

    private static bool EndsMatch(Point3d first, Point3d last, double extent) =>
        double.IsFinite(extent) && extent > 0 && first.OffsetFrom(last).Length <= RelativeTolerance * extent;
}
