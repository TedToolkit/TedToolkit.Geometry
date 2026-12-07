namespace TedToolkit.Geometry;

internal readonly struct CurveParameterMap
{
    private readonly double[] _sourceKnots;

    public CurveParameterMap(ICurve3d curve, ParameterInterval source, ParameterInterval target, bool reversed)
    {
        Source = source;
        Target = target;
        Reversed = reversed;
        var knots = curve switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve homogeneous => homogeneous.Knots,
            BSplineCurve2d spline => spline.Knots,
            HomogeneousBSplineCurve2d homogeneous => homogeneous.Knots,
            Polyline3d polyline => polyline.ToBSplineCurve().Knots,
            SurfaceIsoCurve3d iso => Array.ConvertAll(iso.GetKnots(), knot => knot.Parameter),
            CompositeCurve3d composite => composite.GetKnots(),
            OffsetCurve3d offset => offset.GetKnots(),
            ProjectedCurve3d projected => Array.ConvertAll(projected.GetSourceKnots(), knot => knot.Parameter),
            MappedParameterCurve3d view => view.Map.MappedKnots,
            _ => ReadOnlySpan<double>.Empty,
        };
        var local = new List<double>();
        var mapped = new List<double>();
        var last = target.Min;
        for (var i = 0; i < knots.Length; i++)
        {
            var knot = knots[reversed ? knots.Length - 1 - i : i];
            if (!(source.Min < knot && knot < source.Max) || (local.Count != 0 && local[^1] == knot))
                continue;
            var parameter = Map(knot, source, target, reversed);
            if (!(last < parameter && parameter < target.Max))
                throw new ArithmeticException("The curve parameter grid cannot keep distinct knots ordered.");
            local.Add(knot);
            mapped.Add(parameter);
            last = parameter;
        }
        _sourceKnots = local.ToArray();
        MappedKnots = mapped.ToArray();
    }

    public ParameterInterval Source { get; }
    public ParameterInterval Target { get; }
    public bool Reversed { get; }
    public double[] MappedKnots { get; }
    public double SourceScale => (Reversed ? -1 : 1) * (Source.Length / Target.Length);

    public double ToSource(double parameter)
    {
        var index = Array.BinarySearch(MappedKnots, parameter);
        return index >= 0 ? _sourceKnots[index] : Map(parameter, Target, Source, Reversed);
    }

    private static double Map(double parameter, ParameterInterval from, ParameterInterval to, bool reversed)
    {
        var start = reversed ? to.Max : to.Min;
        var end = reversed ? to.Min : to.Max;
        if (parameter == from.Min)
            return start;
        if (parameter == from.Max)
            return end;
        if (!reversed && from == to)
            return parameter;
        var lowOffset = parameter - from.Min;
        var highOffset = from.Max - parameter;
        var scale = (reversed ? -1 : 1) * (to.Length / from.Length);
        if (double.IsFinite(scale) && scale != 0)
            return to.Clamp(lowOffset <= highOffset
                ? Math.FusedMultiplyAdd(lowOffset, scale, start)
                : Math.FusedMultiplyAdd(-highOffset, scale, end));
        var delta = ScaledNumber.From(lowOffset <= highOffset ? lowOffset : -highOffset)
            .Multiply(ScaledNumber.From(reversed ? -to.Length : to.Length)).Divide(ScaledNumber.From(from.Length));
        return to.Clamp(ScaledNumber.From(lowOffset <= highOffset ? start : end).Add(delta).ToDouble());
    }
}
