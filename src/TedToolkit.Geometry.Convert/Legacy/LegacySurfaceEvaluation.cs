namespace TedToolkit.Geometry.Convert;

internal static partial class LegacySurfaceEvaluation
{
    internal static Point2d Clamp(Bounds2d domain, Point2d uv) =>
        new(domain.U.Clamp(uv.X), domain.V.Clamp(uv.Y));

    internal static Point3d EvaluateGeneratorPoint(ICurve3d generator, double parameter) => generator switch
    {
        LegacyConicCurve conic => conic.EvaluateStep(parameter).Position,
        LegacyGeneratorLine line => line.EvaluateStep(parameter).Position,
        _ => generator.Evaluate(parameter),
    };

    internal static CurveDerivatives3d EvaluateGeneratorJet(ICurve3d generator, double parameter) => generator switch
    {
        LegacyConicCurve conic => conic.EvaluateStep(parameter),
        LegacyGeneratorLine line => line.EvaluateStep(parameter),
        _ => generator.EvaluateJet(parameter, SplineKnotSide.Right),
    };

    internal static Point3d EvaluatePoint(ISurface3d surface, Point2d uv, Bounds2d domain)
    {
        if (!uv.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(uv));
        return surface switch
        {
            CurveBoundedSurface3d bounded => EvaluatePoint(bounded.BasisSurface, uv, domain),
            LegacyExtrusionSurface extrusion => EvaluatePoint(extrusion.StoredSpline, uv, domain),
            BSplineSurface spline => spline.EvaluateContinuedEndSpans(uv.X, uv.Y, 0, [], SplineKnotSide.Right, SplineKnotSide.Right),
            HomogeneousBSplineSurface spline when !domain.Contains(uv) =>
                new LegacyUnclampedSurface(spline, domain, domain).Evaluate(uv.X, uv.Y),
            HomogeneousBSplineSurface spline =>
                spline.EvaluateDerivatives(uv.X, uv.Y, 0, [], SplineKnotSide.Right, SplineKnotSide.Right),
            _ => surface.Evaluate(uv.X, uv.Y),
        };
    }

    internal static bool HasClampedDomain(BSplineSurface spline) =>
        spline.KnotsU[0] == spline.DomainU.Start && spline.KnotsU[^1] == spline.DomainU.End &&
        spline.KnotsV[0] == spline.DomainV.Start && spline.KnotsV[^1] == spline.DomainV.End;

    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateFirst(
        ISurface3d surface, Point2d uv, Bounds2d domain, SplineKnotSide side)
    {
        if (!uv.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(uv));
        if (surface is BSplineSurface or HomogeneousBSplineSurface)
            uv = Clamp(domain, uv);
        return surface switch
        {
            CurveBoundedSurface3d bounded => EvaluateFirst(bounded.BasisSurface, uv, domain, side),
            LegacyExtrusionSurface extrusion => EvaluateFirst(extrusion.StoredSpline, uv, domain, side),
            LegacyUnclampedSurface spline => spline.EvaluateFirst(uv, side),
            BSplineSurface spline => spline.EvaluateWithDerivatives(uv.X, uv.Y, side, side),
            HomogeneousBSplineSurface spline => spline.EvaluateWithDerivatives(uv.X, uv.Y, side, side),
            _ => surface.EvaluateWithDerivatives(uv.X, uv.Y),
        };
    }

    internal static SurfaceDerivatives3d EvaluateJet(ISurface3d surface, Point2d uv, Bounds2d domain, SplineKnotSide side)
    {
        if (!uv.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(uv));
        if (surface is BSplineSurface or HomogeneousBSplineSurface)
            uv = Clamp(domain, uv);
        return surface switch
        {
            CurveBoundedSurface3d bounded => EvaluateJet(bounded.BasisSurface, uv, domain, side),
            LegacyExtrusionSurface extrusion => EvaluateJet(extrusion.StoredSpline, uv, domain, side),
            LegacyRevolutionSurface revolution => EvaluateJet(revolution.StoredSpline, uv, domain, side),
            LegacyPlanarSurface plane => plane.EvaluateJet(uv),
            LegacyUnclampedSurface spline => spline.EvaluateJet(uv, side),
            LegacyPowerBasisSurface power => power.EvaluateJet(uv.X, uv.Y),
            LegacyStepSurface step => step.EvaluateJet(uv, side),
            _ => SurfaceDifferentials.EvaluateJet(surface, uv, side, side),
        };
    }

    internal static ISurface3d? ReadRuledBasis(ISurface3d surface) => surface switch
    {
        BSplineSurface or HomogeneousBSplineSurface => surface,
        LegacyPlanarSurface plane => ReadRuledBasis(plane.StoredSpline),
        LegacyExtrusionSurface extrusion => ReadRuledBasis(extrusion.StoredSpline),
        LegacyRevolutionSurface revolution => ReadRuledBasis(revolution.StoredSpline),
        _ => null,
    };
}
