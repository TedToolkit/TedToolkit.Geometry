namespace TedToolkit.Geometry;

internal readonly record struct ExactCurveSplineForm(BSplineCurve Spline, ParameterInterval Domain, bool KeepsSourceParameters)
{
    internal static ExactCurveSplineForm? Read(ICurve3d curve, ParameterInterval domain)
    {
        var source = CurveInVolume3d.ReadSplineSource(curve);
        if (source is BSplineCurve spline)
            return new(spline, domain, true);
        if (source is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var cartesian))
            return new(cartesian, domain, true);
        if (curve is Line3d line)
            return new(new LineSegment3d(line.Evaluate(domain.Min), line.Evaluate(domain.Max)).ToBSplineCurve().Reparameterize(domain), domain, true);
        if (curve is Parabola3d parabola)
            return new(parabola.ToBSplineCurve(domain), domain, true);
        if (curve is SurfaceIsoCurve3d iso)
            return new(iso.ToBSplineCurve(domain), domain, true);
        if (curve is CurveOnSurface trace && trace.TryExtractExactIsoparametricCurve(domain, out var exact))
            return new(exact, domain, true);
        if (curve is Circle3d { Radius: 0 } collapsed)
            return new(new LineSegment3d(collapsed.Center, collapsed.Center).ToBSplineCurve(domain), domain, true);

        var conic = curve switch
        {
            Circle3d circle => new EllipticalArc3d(new(circle.Frame, circle.Radius, circle.Radius), domain.Min,
                PlanarConic.SweepForSpline(domain)).ToBSplineCurve(),
            CircularArc3d arc => new CircularArc3d(arc.Circle, domain.Min, domain.Max).ToBSplineCurve(),
            Ellipse3d ellipse => new EllipticalArc3d(ellipse, domain.Min, PlanarConic.SweepForSpline(domain)).ToBSplineCurve(),
            EllipticalArc3d arc => new EllipticalArc3d(arc.Ellipse, arc.StartAngleRadians + domain.Min * arc.SweepRadians,
                domain.Length * arc.SweepRadians).ToBSplineCurve(),
            Hyperbola3d hyperbola => hyperbola.WithDomain(domain).ToBSplineCurve(),
            _ => null,
        };
        return conic is null ? null : new(conic, new(conic.DomainStart, conic.DomainEnd), false);
    }
}
