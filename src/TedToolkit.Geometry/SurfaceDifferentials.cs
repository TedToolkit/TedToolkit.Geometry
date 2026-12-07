namespace TedToolkit.Geometry;

internal static class SurfaceDifferentials
{
    internal static SurfaceDerivatives3d EvaluateJet(ISurface3d surface, Point2d uv,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right) => surface switch
    {
        PlanarSurface3d plane => new(plane.Evaluate(uv.X, uv.Y), plane.AxisU, plane.AxisV, default, default, default),
        BSplineSurface spline => spline.EvaluateJet(uv.X, uv.Y, sideU, sideV),
        HomogeneousBSplineSurface spline => spline.EvaluateJet(uv.X, uv.Y, sideU, sideV),
        PowerBasisSurface3d power => power.EvaluateJet(uv.X, uv.Y),
        CurveBoundedSurface3d bounded => EvaluateJet(bounded.BasisSurface, uv, sideU, sideV),
        PlacedRevolutionSurface3d revolved => revolved.EvaluateJet(uv.X, uv.Y,
            revolved.ProfileParameterFirst ? sideU : sideV),
        LinearExtrusionSurface3d extrusion => extrusion.EvaluateJet(uv.X, uv.Y, sideU),
        CylinderSurface3d cylinder => RadialSurfaceEvaluation.LinearJet(cylinder.Frame, uv.X, uv.Y, cylinder.Radius, 0),
        ConeSurface3d cone => RadialSurfaceEvaluation.LinearJet(cone.Frame, uv.X, uv.Y,
            cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)),
        SphereSurface3d sphere => RadialSurfaceEvaluation.CircularJet(sphere.Frame, uv.X, uv.Y, 0, sphere.Radius, 0),
        TorusSurface3d torus => RadialSurfaceEvaluation.CircularJet(torus.Frame, uv.X, uv.Y,
            torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
        ToroidalSurface3d torus => RadialSurfaceEvaluation.CircularJet(torus.Frame, uv.X, uv.Y,
            torus.MajorRadius, torus.MinorRadius, 0),
        _ => throw new NotSupportedException($"Cannot evaluate second partials for {surface.GetType().Name}."),
    };
}

internal readonly record struct ScaledSurfaceNormal(ScaledVector3d Normal, ScaledVector3d U, ScaledVector3d V,
    ScaledNumber InverseLength, ScaledNumber LengthU, ScaledNumber LengthV)
{
    internal static bool TryCreate(ScaledVector3d u, ScaledVector3d v, ScaledVector3d uu,
        ScaledVector3d uv, ScaledVector3d vv, out ScaledSurfaceNormal result)
    {
        var cross = u.Cross(v);
        var length = cross.Length;
        result = default;
        if (length.IsZero)
            return false;
        var inverseLength = ScaledNumber.From(1).Divide(length);
        var normal = cross.Scale(inverseLength);
        var crossU = uu.Cross(v).Add(u.Cross(uv)).Scale(inverseLength);
        var crossV = uv.Cross(v).Add(u.Cross(vv)).Scale(inverseLength);
        var lengthU = normal.Dot(crossU);
        var lengthV = normal.Dot(crossV);
        result = new(normal, crossU.Subtract(normal.Scale(lengthU)), crossV.Subtract(normal.Scale(lengthV)),
            inverseLength, lengthU, lengthV);
        return true;
    }
}
