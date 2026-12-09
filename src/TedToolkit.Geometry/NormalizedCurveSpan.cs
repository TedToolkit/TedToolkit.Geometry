namespace TedToolkit.Geometry;

internal sealed class NormalizedCurveSpan(ICurve3d curve, double start, double end) : ICurve3d
{
    public double DomainStart => 0;
    public double DomainEnd => 1;

    internal NormalizedCurveSpan MapSource(Func<ICurve3d, ICurve3d> map) => new(map(curve), start, end);

    internal (ICurve3d Curve, ParameterInterval Interval, bool Reversed)? ReadFullSourceClock()
    {
        if ((start, end) is not (0, 1) and not (1, 0))
            return null;
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        return curve.DomainStart < curve.DomainEnd && double.IsFinite(interval.Length)
            ? (curve, interval, start == 1) : null;
    }

    internal (ICurve3d Curve, ParameterInterval Interval, bool Reversed) ReadSourceWindow() => ReadSourceWindow(new(0, 1));

    internal (ICurve3d Curve, ParameterInterval Interval, bool Reversed) ReadSourceWindow(ParameterInterval domain)
    {
        var (source, first, last) = MapWindow(domain.Min, domain.Max);
        while (true)
        {
            switch (source)
            {
                case NormalizedCurveSpan nested:
                    (source, first, last) = nested.MapWindow(first, last);
                    break;
                case BoundedUvCurve bounded:
                    source = bounded.Source;
                    break;
                default:
                    return (source, new(first, last), first > last);
            }
        }
    }

    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        var scale = (end - start) * (curve.DomainEnd - curve.DomainStart);
        var curveSide = scale >= 0 ? side : side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
        var jet = curve.EvaluateJet(Map(double.Lerp(start, end, parameter)), curveSide);
        return new(jet.Position, jet.FirstDerivative.Scale(scale), jet.SecondDerivative.Scale(scale * scale),
            jet.ThirdDerivative?.Scale(scale * scale * scale));
    }

    private (ICurve3d Curve, double Start, double End) MapWindow(double first, double last) =>
        (curve, Map(double.Lerp(start, end, first)), Map(double.Lerp(start, end, last)));

    private double Map(double fraction) => double.Lerp(curve.DomainStart, curve.DomainEnd, fraction);
}
