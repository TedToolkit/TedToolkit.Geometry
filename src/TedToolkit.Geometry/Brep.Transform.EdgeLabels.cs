namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal static ICurve3d? MapEdgeLabel(ICurve3d? label, Transform3d transform)
    {
        try
        {
            switch (label)
            {
                case LineSegment3d segment:
                    var start = MapPoint(transform, segment.Start);
                    var end = MapPoint(transform, segment.End);
                    return start != end ? new LineSegment3d(start, end) : null;
                case Circle3d circle when TryMapCircle(transform, circle, out var mapped) && mapped.Radius > 0:
                    return mapped;
                case Circle3d circle:
                    return MapEdgeEllipse(transform, circle.Frame, circle.Radius, circle.Radius);
                case Ellipse3d ellipse:
                    return MapEdgeEllipse(transform, ellipse.Frame, ellipse.XRadius, ellipse.YRadius);
                default:
                    return null;
            }
        }
        catch (ArithmeticException)
        {
            // The retained spline can still be representable when its unbounded label rounds out of range.
            return null;
        }
    }

    private static ICurve3d? MapEdgeEllipse(Transform3d transform, Frame3d frame, double xRadius, double yRadius, bool rephase = true)
    {
        var x = MapVector(transform, frame.XAxis.Scale(xRadius));
        var y = MapVector(transform, frame.YAxis.Scale(yRadius));
        var center = MapPoint(transform, frame.Origin);
        var xLength = x.Length;
        var yLength = y.Length;
        const double roundoff = 16 * 2.220446049250313e-16;
        if (!x.TryNormalizeDirection(out var u) || !y.TryNormalizeDirection(out var v))
            return null;
        if (Math.Abs(u.Dot(v)) <= roundoff && double.IsFinite(xLength) && double.IsFinite(yLength) &&
            xLength > 0 && yLength > 0 && Frame3d.TryCreate(center, u, v, out var orthogonal))
            return new Ellipse3d(orthogonal, xLength, yLength);
        if (!rephase)
            return null;

        // Rephase a skewed conjugate pair into principal semiaxes. Edge parameters still come from its spline.
        var scale = Math.Max(x.MaximumMagnitude, y.MaximumMagnitude);
        x = x.Divide(scale);
        y = y.Divide(scale);
        var axes = new DenseMatrix(3, 2, [x.X, y.X, x.Y, y.Y, x.Z, y.Z]);
        if (!axes.TryFactorSvd(out var factors))
            return null;
        var left = factors.GetLeftVectors();
        u = new(left[0, 0], left[1, 0], left[2, 0]);
        v = new(left[0, 1], left[1, 1], left[2, 1]);
        if (u.Cross(v).Dot(x.Cross(y)) < 0)
            v = v.Scale(-1);
        xRadius = scale * factors.SingularValues[0];
        yRadius = scale * factors.SingularValues[1];
        return xRadius > 0 && yRadius > 0 && double.IsFinite(xRadius) && double.IsFinite(yRadius) &&
            Frame3d.TryCreate(center, u, v, out var principal)
            ? new Ellipse3d(principal, xRadius, yRadius)
            : null;
    }
}
