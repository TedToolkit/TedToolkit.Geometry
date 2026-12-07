namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static CylinderPlaneIntersectionCurve FitCylindricalRulingSection(BSplineCurve ring, double height,
        Vector3d ruling, bool angularU, PlanarSurface3d plane, Vector3d normal, double tolerance)
    {
        var denominator = ruling.Dot(normal);
        if (Math.Abs(denominator) <= AngularRoundoff * ruling.Length)
            throw new ArithmeticException("The cutting plane is parallel to the cylinder ruling.");
        var (spatial, trim) = BuildLinearRulingSection(ring, height, ruling, plane.Origin, normal, denominator);
        if (!angularU)
            trim = new(trim.Degree, Array.ConvertAll(trim.ControlPoints.ToArray(), p => new Point3d(p.Y, p.X, 0)), trim.Knots, trim.Weights);
        var (onPlane, bound) = ProjectSectionToPlane(plane, spatial, tolerance);
        return new(spatial, trim, onPlane, bound, false);
    }

    private static (BSplineCurve Curve, BSplineCurve Trim) BuildLinearRulingSection(BSplineCurve profile, double height,
        Vector3d ruling, Point3d planeOrigin, Vector3d normal, double denominator)
    {
        var points = new List<Point3d>();
        var heights = new List<double>();
        var weights = new List<double>();
        var breaks = profile.Knots.ToArray().Distinct().ToList();
        for (var i = 1; i < breaks.Count; i++)
        {
            var part = profile.Extract(new(breaks[i - 1], breaks[i]));
            for (var j = i == 1 ? 0 : 1; j < part.ControlPoints.Length; j++)
            {
                var point = part.ControlPoints[j];
                var shift = planeOrigin.OffsetFrom(point).Dot(normal) / denominator;
                points.Add(point.Along(ruling, shift));
                heights.Add(height + shift);
                weights.Add(part.Weights.IsEmpty ? 1 : part.Weights[j]);
            }
        }
        var spatial = new BSplineCurve(profile.Degree, points.ToArray(), ClampedKnots(breaks, profile.Degree), weights.ToArray());
        return (spatial, CreateAngularHeightTrim(breaks, heights.ToArray(), weights.ToArray(), profile.Degree));
    }

    private static (BSplineCurve Curve, BSplineCurve Trim) BuildCylinderConic(BSplineCurve circle, Frame3d frame,
        Point3d center, Vector3d axis, double radius, double heightAnchor, Func<double, double, double> height, bool constantHeight)
    {
        var controls = circle.ControlPoints.ToArray();
        var heights = new double[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var local = frame.ToLocal(controls[i].OffsetFrom(center));
            heights[i] = height(local.X / radius, local.Y / radius);
            controls[i] = controls[i].Along(axis, heights[i] - heightAnchor);
            if (!controls[i].IsFinite)
                throw new ArithmeticException("A section conic control cannot be represented.");
        }
        var spatial = new BSplineCurve(2, controls, circle.Knots, circle.Weights);
        var first = circle.DomainStart;
        var last = circle.DomainEnd;
        if (constantHeight)
            return (spatial, new(1, [new(first, heights[0], 0), new(last, heights[0], 0)], [first, first, last, last]));

        var breaks = circle.Knots.ToArray().Distinct().ToList();
        return (spatial, CreateAngularHeightTrim(breaks, heights, circle.Weights));
    }

    private static BSplineCurve CreateAngularHeightTrim(List<double> breaks, ReadOnlySpan<double> heights,
        ReadOnlySpan<double> baseWeights, int degree = 2)
    {
        // U is affine in each ring span. Multiply it by the denominator
        // of the height so that both coordinates share one rational basis.
        var trimDegree = degree + 1;
        var uv = new Point3d[trimDegree * (breaks.Count - 1) + 1];
        var weights = new double[uv.Length];
        for (var span = 0; span + 1 < breaks.Count; span++)
        {
            var a = breaks[span];
            var b = breaks[span + 1];
            var source = degree * span;
            var target = trimDegree * span;
            uv[target] = new(a, heights[source], 0);
            weights[target] = baseWeights[source];
            for (var k = 1; k <= degree; k++)
            {
                var before = k * baseWeights[source + k - 1] / trimDegree;
                var after = (trimDegree - k) * baseWeights[source + k] / trimDegree;
                var weight = before + after;
                var fraction = before / weight;
                var u = Math.FusedMultiplyAdd(fraction, b - a, a);
                var v = Math.FusedMultiplyAdd(fraction, heights[source + k - 1] - heights[source + k], heights[source + k]);
                uv[target + k] = new(u, v, 0);
                weights[target + k] = weight;
            }
        }
        uv[^1] = new(breaks[^1], heights[^1], 0);
        weights[^1] = baseWeights[^1];
        return new(trimDegree, uv, ClampedKnots(breaks, trimDegree), weights);
    }
}
