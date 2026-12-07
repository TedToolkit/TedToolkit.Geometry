using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int DistanceWeightRefinementLimit = 8;

    internal static double GetHomogeneousDistanceLowerBound(HomogeneousBSplineSurface surface, Point3d point,
        Bounds2d domain, double target)
    {
        var u = surface.DomainU;
        var v = surface.DomainV;
        if (domain.Min.X < u.Start || domain.Max.X > u.End || domain.Min.Y < v.Start || domain.Max.Y > v.End)
            throw new ArgumentOutOfRangeException(nameof(domain), "The window is outside the active knot rectangle.");
        return GetCertifiedDistanceLowerBound(ReadSplineDistancePatches(surface, point, domain), target);
    }

    internal static double GetPeriodicDistanceLowerBound(PeriodicSplineSurface3d surface, Point3d point,
        Bounds2d domain, double target)
    {
        if (!surface.ContinuesOpenAxes &&
            (IsOutside(domain.U, surface.DomainU, surface.IsPeriodicU) || IsOutside(domain.V, surface.DomainV, surface.IsPeriodicV)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The window is outside an open parameter axis.");
        return GetCertifiedDistanceLowerBound(Patches(), target);

        IEnumerable<CertifiedDistancePatch> Patches()
        {
            var u = surface.IsPeriodicU ? PeriodicParameterMath.CoverWindow(domain.U, surface.DomainU).ToArray() : [domain.U];
            var v = surface.IsPeriodicV ? PeriodicParameterMath.CoverWindow(domain.V, surface.DomainV).ToArray() : [domain.V];
            foreach (var intervalU in u)
            foreach (var intervalV in v)
            foreach (var patch in ReadSplineDistancePatches(surface.Spline, point, new(intervalU, intervalV)))
                yield return patch;
        }

        static bool IsOutside(ParameterInterval range, ParameterInterval active, bool periodic) =>
            !periodic && (range.Min < active.Min || range.Max > active.Max);
    }

    private static IEnumerable<CertifiedDistancePatch> ReadSplineDistancePatches(ISurface3d surface, Point3d point, Bounds2d domain)
    {
        if (surface is BSplineSurface cartesian)
        {
            var u = ReadDistanceSpans(cartesian._knotsU, cartesian.DegreeU, domain.U, false);
            var v = ReadDistanceSpans(cartesian._knotsV, cartesian.DegreeV, domain.V, false);
            foreach (var (intervalU, spanU) in u)
            foreach (var (intervalV, spanV) in v)
            {
                var region = new Bounds2d(intervalU, intervalV);
                var controls = ExtractSectionControls(cartesian, region, spanU, spanV, point, 1);
                foreach (var patch in CertifySplinePiece(controls, cartesian.DegreeU, cartesian.DegreeV, region))
                    yield return patch;
            }
        }
        else
        {
            var homogeneous = (HomogeneousBSplineSurface)surface;
            var u = ReadDistanceSpans(homogeneous.KnotsU, homogeneous.DegreeU, domain.U, true);
            var v = ReadDistanceSpans(homogeneous.KnotsV, homogeneous.DegreeV, domain.V, true);
            foreach (var (intervalU, spanU) in u)
            foreach (var (intervalV, spanV) in v)
            {
                var region = new Bounds2d(intervalU, intervalV);
                var controls = ExtractHomogeneousDistanceControls(homogeneous, region, spanU, spanV, point);
                foreach (var patch in CertifySplinePiece(controls, homogeneous.DegreeU, homogeneous.DegreeV, region))
                    yield return patch;
            }
        }
    }

    private static List<(ParameterInterval Interval, int Span)> ReadDistanceSpans(ReadOnlySpan<double> knots, int degree,
        ParameterInterval range, bool includeUpperKnot)
    {
        var start = knots[degree];
        var end = knots[knots.Length - degree - 1];
        var pieces = new List<(ParameterInterval, int)>();

        // Evaluate an open continuation with the same endpoint span as the periodic chart.
        if (range.Min < start)
            pieces.Add((new(range.Min, Math.Min(range.Max, start)), SplineBasis.FindSpan(knots, degree, start)));
        if (range.Max >= start && range.Min <= end)
        {
            var lower = Math.Max(start, range.Min);
            var upper = Math.Min(end, range.Max);
            var active = ReadSpans(knots, degree, new(lower, upper));
            pieces.AddRange(active);
            if (includeUpperKnot)
            {
                // The evaluated side at a full-multiplicity cut may differ from the left limit.
                var upperSpan = SplineBasis.FindSpan(knots, degree, upper);
                if (active[^1].Span != upperSpan)
                    pieces.Add((new(upper), upperSpan));
            }
        }
        if (range.Max > end)
            pieces.Add((new(Math.Max(range.Min, end), range.Max), SplineBasis.FindSpan(knots, degree, end)));
        return pieces;
    }

    private static RoundedSplineControl[] ExtractHomogeneousDistanceControls(HomogeneousBSplineSurface surface,
        Bounds2d region, int spanU, int spanV, Point3d point)
    {
        var countU = surface.DegreeU + 1;
        var countV = surface.DegreeV + 1;
        var firstU = spanU - surface.DegreeU;
        var firstV = spanV - surface.DegreeV;
        var stride = surface.KnotsV.Length - countV;
        var source = surface.ControlPoints;
        var controls = new RoundedSplineControl[countU * countV];
        for (var u = 0; u < countU; u++)
        for (var v = 0; v < countV; v++)
        {
            var (numerator, weight) = source[(firstU + u) * stride + firstV + v];
            controls[u * countV + v] = new(numerator.X - (Interval)point.X * weight,
                numerator.Y - (Interval)point.Y * weight, numerator.Z - (Interval)point.Z * weight, weight);
        }
        controls = ExtractAxis(controls, countU, countV, firstU, surface.KnotsU, region.Min.X, region.Max.X, alongU: true);
        return ExtractAxis(controls, countU, countV, firstV, surface.KnotsV, region.Min.Y, region.Max.Y, alongU: false);
    }

    private static IEnumerable<CertifiedDistancePatch> CertifySplinePiece(RoundedSplineControl[] controls,
        int degreeU, int degreeV, Bounds2d region)
    {
        var activeU = region.Width == 0 ? 0 : degreeU;
        var activeV = region.Height == 0 ? 0 : degreeV;
        if (activeU != degreeU || activeV != degreeV)
        {
            var reduced = new RoundedSplineControl[(activeU + 1) * (activeV + 1)];
            for (var u = 0; u <= activeU; u++)
                Array.Copy(controls, u * (degreeV + 1), reduced, u * (activeV + 1), activeV + 1);
            controls = reduced;
        }

        var pending = new Stack<(RoundedSplineControl[] Controls, int Depth)>();
        pending.Push((controls, 0));
        while (pending.TryPop(out var cell))
        {
            if (RoundedSplineControl.TryMakeWeightsPositive(cell.Controls))
            {
                yield return new(cell.Controls, activeU, activeV);
                continue;
            }
            if (cell.Depth == DistanceWeightRefinementLimit || activeU + activeV == 0)
                throw new ArithmeticException("The spline weight cannot be certified nonzero on the selected window.");
            var alongU = activeV == 0 || activeU != 0 && cell.Depth % 2 == 0;
            var (first, second) = BisectControlGrid(cell.Controls, activeU, activeV, alongU);
            pending.Push((second, cell.Depth + 1));
            pending.Push((first, cell.Depth + 1));
        }
    }
}
