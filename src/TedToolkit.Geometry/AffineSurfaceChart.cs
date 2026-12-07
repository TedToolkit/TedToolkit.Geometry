namespace TedToolkit.Geometry;

internal readonly record struct AffineSurfaceChart(Frame3d Frame, ParameterInterval U, ParameterInterval V,
    double AlongU, double AcrossV, double AlongV, double Resolution)
{
    internal Point2d ParametersOf(Point3d point)
    {
        var local = Frame.ToLocal(point);
        return ParametersOf(new Point2d(local.X, local.Y));
    }

    internal Point2d ParametersOf(Point2d local)
    {
        var v = local.Y / AlongV;
        var u = (local.X - AcrossV * v) / AlongU;
        return new(U.Evaluate(u), V.Evaluate(v));
    }

    internal static bool TryCreate(BSplineSurface surface, out AffineSurfaceChart chart)
    {
        chart = default;
        var (uStart, uEnd) = surface.DomainU;
        var (vStart, vEnd) = surface.DomainV;
        var origin = surface.Evaluate(uStart, vStart);
        var u = surface.Evaluate(uEnd, vStart).OffsetFrom(origin);
        var v = surface.Evaluate(uStart, vEnd).OffsetFrom(origin);
        if (!Frame3d.TryCreate(origin, u, v, out var frame))
            return false;
        var epsilon = 1e-12 * Math.Max(1, Math.Max(u.Length, v.Length));
        var weights = surface.Weights;
        for (var i = 1; i < weights.Length; i++)
            if (weights[i] != weights[0])
                return false;
        for (var i = 0; i < surface.ControlPointCountU; i++)
            for (var j = 0; j < surface.ControlPointCountV; j++)
            {
                var uv = surface.GetGrevilleCoordinates(i, j);
                var expected = u.Scale((uv.X - uStart) / (uEnd - uStart)).Add(v.Scale((uv.Y - vStart) / (vEnd - vStart)));
                if (surface.ControlPoints[i * surface.ControlPointCountV + j].OffsetFrom(origin).Subtract(expected).Length > epsilon)
                    return false;
            }
        chart = new(frame, new(uStart, uEnd), new(vStart, vEnd), u.Dot(frame.XAxis), v.Dot(frame.XAxis),
            v.Dot(frame.YAxis), epsilon);
        return true;
    }
}
