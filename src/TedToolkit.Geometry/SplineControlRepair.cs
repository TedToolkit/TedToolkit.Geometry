// Adapts unfold_line, unfolded_curve and unfolded_surface in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static class SplineControlRepair
{
    private const double UnitRoundoff = 1.1102230246251565e-16;
    private const double Rounding = 2 * UnitRoundoff + 3 * UnitRoundoff / (1 - 3 * UnitRoundoff);
    private static readonly double BackwardCosine = Math.Cos(170 * (Math.PI / 180));

    internal static BSplineCurve Unfold(BSplineCurve spline, double tolerance)
    {
        var original = spline.ControlPoints;
        var points = original.ToArray();
        return UnfoldLine(points, original, 0, 1, points.Length, tolerance)
            ? BSplineCurve.FromControlNet(spline.Degree, points, spline.Knots, spline.Weights)
            : spline;
    }

    internal static BSplineSurface Unfold(BSplineSurface spline, double tolerance)
    {
        var original = spline.ControlPoints;
        var points = original.ToArray();
        var countU = spline.ControlPointCountU;
        var countV = spline.ControlPointCountV;
        var moved = false;
        for (var u = 0; u < countU; u++)
            moved |= UnfoldLine(points, original, u * countV, 1, countV, tolerance);
        for (var v = 0; v < countV; v++)
            moved |= UnfoldLine(points, original, v, countV, countU, tolerance);
        return moved ? BSplineSurface.CreateUnclamped(spline.DegreeU, spline.DegreeV, points, spline.KnotsU, spline.KnotsV, spline.Weights) : spline;
    }

    private static bool UnfoldLine(Point3d[] points, ReadOnlySpan<Point3d> original,
        int start, int stride, int count, double tolerance)
    {
        var last = count - 1;
        var previous = default(Vector3d);
        var previousLength = 0d;
        var previousEnd = 0;
        var runningOut = true;
        var moved = false;
        for (var k = 0; k < last; k++)
        {
            var a = points[Index(k)];
            var b = points[Index(k + 1)];
            var step = b.OffsetFrom(a);
            var length = step.Length;
            if (length <= Rounding * a.OffsetFrom(default).Length + Rounding * b.OffsetFrom(default).Length)
                continue;

            var back = previousEnd > 0 &&
                step.Divide(length).Dot(previous.Divide(previousLength)) < BackwardCosine;
            if (back && length <= tolerance && length < previousLength)
            {
                // At the last point, move the run onto that endpoint and keep both ends.
                var from = k + 1 < last ? k + 1 : previousEnd;
                var to = k + 1 < last ? k + 1 : k;
                var target = k + 1 < last ? a : b;
                if (CanMove(points, original, start, stride, from, to, target, mirror: false, tolerance))
                {
                    for (var j = from; j <= to; j++)
                        points[Index(j)] = target;
                    moved = true;
                    continue;
                }
            }

            var first = points[start];
            if (runningOut && back)
            {
                var run = a.OffsetFrom(first).Length;
                if (run <= tolerance && b.OffsetFrom(first).Length > run &&
                    CanMove(points, original, start, stride, 1, k, first, mirror: true, tolerance))
                {
                    for (var j = 1; j <= k; j++)
                        points[Index(j)] = Reflect(points[Index(j)], first);
                    previous = b.OffsetFrom(points[Index(k)]);
                    previousLength = previous.Length;
                    previousEnd = k + 1;
                    runningOut = false;
                    moved = true;
                    continue;
                }
            }

            runningOut &= !back;
            (previous, previousLength, previousEnd) = (step, length, k + 1);
        }
        return moved;

        int Index(int index) => start + index * stride;
    }

    private static bool CanMove(Point3d[] points, ReadOnlySpan<Point3d> original, int start, int stride,
        int from, int to, Point3d target, bool mirror, double tolerance)
    {
        for (var i = from; i <= to; i++)
        {
            var index = start + i * stride;
            var point = mirror ? Reflect(points[index], target) : target;
            // Check both passes of a surface against the same original net.
            if (!(point.OffsetFrom(original[index]).Length <= tolerance))
                return false;
        }
        return true;
    }

    private static Point3d Reflect(Point3d point, Point3d origin) =>
        origin.Along(point.OffsetFrom(origin), -1);
}
