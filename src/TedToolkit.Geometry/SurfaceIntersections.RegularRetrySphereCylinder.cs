using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static SphereRadialIntersection IntersectRegularRetrySphereCylinder(SphereSurface3d sphere, Bounds2d sphereDomain,
        CylinderSurface3d cylinder, Bounds2d cylinderDomain, double tolerance)
    {
        ValidateSphereDomain(sphereDomain, nameof(sphereDomain));
        ValidateSectionTolerance(tolerance);
        var radial = new PairChart(cylinder.Frame, cylinder.Radius, 0, cylinderDomain, nameof(cylinderDomain));
        var spherical = new SphereSectionChart(sphere, sphereDomain);
        var center = radial.Frame.ToLocal(sphere.Frame.Origin);
        if (!center.IsFinite || !(double.Hypot(center.X, center.Y) > Math.Min(tolerance,
                AngularRoundoff * Math.Max(cylinder.Radius, sphere.Radius))) ||
            radial.Form.Spline is not { ControlPointCountU: 3, ControlPointCountV: 2 } ||
            spherical.Form.Spline is not { ControlPointCountU: 3, ControlPointCountV: 3 })
            throw new ArithmeticException("A retry requires an off-axis section of two single-cell charts.");
        return new OffAxisSphereRadialTrace(spherical, radial, center, sphere.Radius, cylinder.Radius, 0, tolerance,
            regularRetry: true).Intersect();
    }

    private static Vector2d ReadRegularRetryRate(BSplineSurface surface, Point2d uv, Vector3d tangent)
    {
        var (_, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        var scale = Math.Max(u.MaximumMagnitude, v.MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)) || !tangent.IsFinite)
            throw new ArithmeticException("A retry section has no regular chart derivative.");
        u = u.Divide(scale);
        v = v.Divide(scale);
        var normal = u.Cross(v);
        var areaSquared = normal.LengthSquared;
        if (!(areaSquared > 0 && double.IsFinite(areaSquared)))
            throw new ArithmeticException("A retry section has no regular chart derivative.");

        // Apply the dual tangent basis to the analytic spatial derivative.
        var a = tangent.Dot(v.Cross(normal)) / areaSquared / scale;
        var b = tangent.Dot(normal.Cross(u)) / areaSquared / scale;
        if (!double.IsFinite(a) || !double.IsFinite(b))
            throw new ArithmeticException("A retry section derivative is not representable.");
        return new(a, b);
    }

    private static (BSplineCurve Curve, BSplineCurve First, BSplineCurve Second, double FirstBound, double SecondBound)
        CompactRegularRetryLeader(
            (BSplineCurve Curve, BSplineCurve First, BSplineCurve Second, double FirstBound, double SecondBound) section,
            double limit)
    {
        var source = section.Curve;
        var curve = source;
        var breaks = source.Knots.ToArray().Distinct().ToArray();
        foreach (var knot in breaks.AsSpan(1, breaks.Length - 2))
        {
            // One removed copy gives the represented rational spline a structural C1 basis.
            var (candidate, removed) = curve.RemoveKnot(knot, double.MaxValue);
            if (removed != 1 || SplineBasis.ReadKnotMultiplicity(candidate.Knots, knot) >= candidate.Degree)
                throw new ArithmeticException("A retry leader knot could not be made tangent continuous.");
            curve = candidate;
        }

        var movement = 0d;
        if (!ReferenceEquals(source, curve))
        {
            for (var i = 1; i < breaks.Length; i++)
            {
                var range = new ParameterInterval(breaks[i - 1], breaks[i]);
                if (!source.TryBoundCorrespondenceGap(range, curve, range, out var bound) || !(bound <= limit))
                    throw new ArithmeticException("A tangent-continuous retry leader exceeded its whole-span movement bound.");
                movement = Math.Max(movement, bound);
            }
        }

        // The unchanged UV evidence still uses the pre-compaction clock. The
        // spatial movement enlarges each complete support-lift certificate.
        return (curve, section.First, section.Second, ((Interval)section.FirstBound).TightAdd(movement).High,
            ((Interval)section.SecondBound).TightAdd(movement).High);
    }
}
