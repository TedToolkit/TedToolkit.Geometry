namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    internal bool TryEncloseClampedImage(ParameterInterval range, out RoundedVector3d bounds)
    {
        bounds = default;
        if (UsesStoredUv || ContinuesEndSpans || range.Min < DomainStart || range.Max > DomainEnd ||
            !CurveGapQueries.TryEncloseCurve(ParameterCurve, range, out var uv) ||
            !CurveGapQueries.TryEncloseCurve(ParameterCurve, new(range.Min), out var first) ||
            !CurveGapQueries.TryEncloseCurve(ParameterCurve, new(range.Max), out var last))
            return false;

        // Include both limits at the interval ends and any authored knot snaps before clamping the UV box.
        var u = uv.X.Hull(first.X).Hull(last.X);
        var v = uv.Y.Hull(first.Y).Hull(last.Y);
        if (_crossings is not null)
        {
            foreach (var (parameter, knot) in _crossings)
            {
                if (!range.Contains(parameter))
                    continue;
                if (knot.U is { } atU)
                    u = u.Hull(atU);
                if (knot.V is { } atV)
                    v = v.Hull(atV);
            }
        }
        var uDomain = SurfaceDomain.U;
        var vDomain = SurfaceDomain.V;
        return SurfaceCertification.TryEncloseChartJet(Surface,
            new(uDomain.Clamp(u.Low), uDomain.Clamp(u.High)), new(vDomain.Clamp(v.Low), vDomain.Clamp(v.High)),
            SurfaceCertification.ChartJet.Point, out bounds);
    }
}
