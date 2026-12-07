namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ConePairTrace
    {
        private void AddDomainCuts()
        {
            if (first.Width < Math.Tau)
                _boundaries.Add(new(first.Width, false));
            AddHeightCuts(first, second, _toSecond, true);
            AddHeightCuts(second, first, _toFirst, false);

            var reverse = new ConeRayFamily(second, first, _toFirst);
            AddMeridian(0, reverse, _boundaries, true);
            if (second.Width < Math.Tau)
                AddMeridian(second.Width, reverse, _boundaries, false);
            for (var angle = ConicSplineForm.QuarterTurn; angle < first.Width; angle += ConicSplineForm.QuarterTurn)
                _knots.Add(new(angle, false));
            for (var angle = ConicSplineForm.QuarterTurn; angle < second.Width; angle += ConicSplineForm.QuarterTurn)
                AddMeridian(angle, reverse, _knots, false);
        }

        private void AddHeightCuts(PairChart source, PairChart target, RadialFrameMap map, bool onFirst)
        {
            Add(source.Heights.Min);
            Add(source.Heights.Max);

            void Add(double height)
            {
                var radius = source.Radius(height);
                if (!(radius > 0))
                    return;
                var center = map.Point(new(0, 0, height));
                var x = map.X.Scale(radius);
                var y = map.Y.Scale(radius);
                foreach (var angle in CircleQuadricAngles(new(center.X, center.Y, target.Radius(center.Z)),
                    new(x.X, x.Y, target.Slope * x.Z), new(y.X, y.Y, target.Slope * y.Z)))
                {
                    if (onFirst)
                    {
                        _boundaries.Add(new(NormalizeSectionAngle(angle), false));
                        continue;
                    }
                    var (sin, cos) = Math.SinCos(angle);
                    var hit = center.Along(x, cos).Along(y, sin);
                    if (!IsTip(hit))
                        _boundaries.Add(new(ChartAngle(hit), false));
                }
            }
        }

        private void AddMeridian(double angle, ConeRayFamily reverse, List<CircleCut> cuts, bool seam)
        {
            AddBranch(-1);
            AddBranch(1);

            void AddBranch(int branch)
            {
                if (!reverse.TryRoot(angle, branch, false, double.NaN, out var fraction))
                    return;
                var h = second.Heights.Evaluate(fraction);
                if (!SectionContains(second.Heights, h))
                    return;
                var hit = _toFirst.Point(LocalPoint(second, angle, h));
                if (!IsTip(hit) && SectionContains(first.Heights, hit.Z))
                    cuts.Add(new(ChartAngle(hit), seam));
            }
        }
    }
}
