namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TraceSharedRevolution(RevolutionChart a, RevolutionChart b, BSplineCurve placedB,
            AngularIntersection angles, double roundoff)
        {
            var meridianA = a.Meridian.Extract(a.Active.V);
            var meridianB = placedB.Extract(b.Active.V);
            var intersections = meridianA.IntersectCurve(meridianB, roundoff);
            var overlaps = new List<MeridianBand>();
            foreach (var pair in intersections.LinearOverlaps.Concat(intersections.CurvedOverlaps))
            {
                if (!TryReadAxialOffset(meridianA, meridianB, pair, new(0, 1, 0), roundoff, out var offset, out var weight) ||
                    Math.Abs(offset) > roundoff)
                    return false;
                overlaps.Add(new(pair, weight));
            }

            if (useTrimBoundaries)
            {
                var cells = ReadRevolvedTrimCells(a, b, angles, overlaps);
                if (cells.Length != 0)
                    _trimCharts = ForTrimCells(cells);
            }
            EmitRevolvedBands(a, b, angles, overlaps, roundoff);
            var accepted = new List<Point3d>();
            foreach (var hit in intersections.Points)
            {
                var point = hit.FirstPoint;
                var profile = new Point2d(hit.FirstParameter, hit.SecondParameter);
                if (accepted.Any(prior => prior.OffsetFrom(point).Length <= roundoff) ||
                    overlaps.Any(band => BandContains(a.Meridian, band, hit.FirstParameter, point, roundoff)))
                    continue;
                accepted.Add(point);
                if (Math.Max(point.X, hit.SecondPoint.X) <= roundoff)
                    AddContact(RevolutionSite(a, b, new(a.Active.Min.X, b.Active.Min.X), profile));
                else
                {
                    foreach (var angular in angles.Points)
                        AddContact(RevolutionSite(a, b, angular, profile));
                    foreach (var run in angles.Runs)
                        EmitRevolutionRing(a, b, run, profile);
                }
            }
            return true;
        }

        private static CoincidentTrimCell[] ReadRevolvedTrimCells(RevolutionChart a, RevolutionChart b,
            AngularIntersection angles, List<MeridianBand> bands)
        {
            var cells = new List<CoincidentTrimCell>();
            foreach (var angular in angles.Runs.SelectMany(run => run.Spans))
            {
                var angularRange = new ParameterInterval(angular.Start.X, angular.End.X);
                var angularOverlap = new SplineCurveOverlap(angularRange, angular.Start.Y, angular.End.Y, 0);
                if (angularRange.Length == 0 || angular.Start.Y == angular.End.Y ||
                    !TryReadAxialOffset(a.Angular, b.Angular, angularOverlap, default, RevolutionAngleRoundoff * 8,
                        out _, out var angularWeight))
                    return [];
                foreach (var band in bands)
                {
                    var profile = band.Pair;
                    var first = a.Map.ToInput(new Bounds2d(angularRange, profile.FirstParameters));
                    var second = b.Map.ToInput(new Bounds2d(new ParameterInterval(angular.Start.Y, angular.End.Y),
                        new ParameterInterval(profile.SecondStartParameter, profile.SecondEndParameter)));
                    if (first.MinimumLength <= 0 || second.MinimumLength <= 0)
                        return [];
                    cells.Add(new(new(first, a.Map.Swap, false, false), ReadOrientedTrimMap(second, b.Map.Swap,
                        angular.Start.Y > angular.End.Y, profile.SecondStartParameter > profile.SecondEndParameter,
                        angularWeight, band.ChartWeight)));
                }
            }
            return cells.ToArray();
        }

        private static bool BandContains(BSplineCurve meridian, MeridianBand band, double parameter, Point3d point, double roundoff)
        {
            var range = band.Pair.FirstParameters;
            return range.Contains(parameter, AngularRoundoff) ||
                meridian.Evaluate(range.Min).OffsetFrom(point).Length <= roundoff ||
                meridian.Evaluate(range.Max, SplineKnotSide.Left).OffsetFrom(point).Length <= roundoff;
        }

        private void EmitRevolutionRing(RevolutionChart a, RevolutionChart b, AngularRun run, Point2d profile,
            SplineSectionKind? kind = null)
        {
            var fit = new SectionTraceFit(_origin, tolerance);
            foreach (var arc in run.Spans)
                FitSpan(fit, arc.Angles, fraction => RevolutionSite(a, b, arc.Read(fraction), profile));
            var middle = RevolutionSite(a, b, run.Spans[0].Read(.5), profile);
            AddFit(fit, kind ?? (IsTangent(middle) ? SplineSectionKind.Tangent : SplineSectionKind.Crossing));
        }

        private void EmitRevolvedBands(RevolutionChart a, RevolutionChart b, AngularIntersection angles,
            List<MeridianBand> bands, double roundoff)
        {
            foreach (var band in bands)
            {
                var range = band.Pair.FirstParameters;
                var start = new Point2d(range.Min, band.Pair.SecondStartParameter);
                var end = new Point2d(range.Max, band.Pair.SecondEndParameter);
                foreach (var run in angles.Runs)
                {
                    var low = RevolutionSite(a, b, run.Start, start);
                    var high = RevolutionSite(a, b, run.End, end);
                    _overlaps.Add(new(new(low.First, high.First), new(low.Second, high.Second)));
                    if (_trimCharts is not null)
                        continue;
                    EmitProfileEnd(run, band, start, atEnd: false);
                    EmitProfileEnd(run, band, end, atEnd: true);
                    if (!HasAdjacentAngle(a.Angular, angles.Runs, run.Start, atEnd: false))
                        EmitMeridianBoundary(a, b, band, run.Start, SplineSectionKind.CoincidentBoundary);
                    if (!HasAdjacentAngle(a.Angular, angles.Runs, run.End, atEnd: true))
                        EmitMeridianBoundary(a, b, band, run.End, SplineSectionKind.CoincidentBoundary);
                }

                foreach (var point in angles.Points)
                    EmitMeridianBoundary(a, b, band, point, SplineSectionKind.Tangent);
                if (angles.Runs.Length == 0 && angles.Points.Length == 0)
                {
                    // The angular trims can be disjoint and still include a
                    // shared pole of two coincident meridian intervals.
                    AddPole(start);
                    AddPole(end);
                }
            }

            void EmitProfileEnd(AngularRun run, MeridianBand band, Point2d profile, bool atEnd)
            {
                if (a.Meridian.Evaluate(profile.X).X <= roundoff ||
                    bands.Any(other => other != band && other.Pair.FirstParameters.Contains(profile.X, AngularRoundoff) &&
                        (atEnd ? other.Pair.FirstParameters.Max > profile.X + AngularRoundoff :
                            other.Pair.FirstParameters.Min < profile.X - AngularRoundoff)))
                    return;
                EmitRevolutionRing(a, b, run, profile, SplineSectionKind.CoincidentBoundary);
            }

            void AddPole(Point2d profile)
            {
                if (a.Meridian.Evaluate(profile.X).X <= roundoff && b.Meridian.Evaluate(profile.Y).X <= roundoff)
                    AddContact(RevolutionSite(a, b, new(a.Active.Min.X, b.Active.Min.X), profile));
            }
        }

        private static bool HasAdjacentAngle(BSplineCurve angle, AngularRun[] runs, Point2d site, bool atEnd)
        {
            var (point, tangent) = angle.EvaluateWithDerivative(site.X, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!tangent.TryNormalizeDirection(out var direction))
                return false;
            foreach (var run in runs)
            {
                var other = atEnd ? run.Start : run.End;
                var opposite = angle.EvaluateWithDerivative(other.X, atEnd ? SplineKnotSide.Right : SplineKnotSide.Left);
                if (opposite.Point.OffsetFrom(point).Length <= RevolutionAngleRoundoff &&
                    opposite.Derivative.TryNormalizeDirection(out var otherDirection) && direction.Dot(otherDirection) >= 0)
                    return true;
            }
            return false;
        }

        private void EmitMeridianBoundary(RevolutionChart a, RevolutionChart b, MeridianBand band, Point2d angular, SplineSectionKind kind)
        {
            var domain = band.Pair.FirstParameters;
            var sites = new SortedSet<double> { domain.Min, domain.Max };
            foreach (var knot in a.Meridian.Knots)
                AddCut(knot);
            foreach (var knot in b.Meridian.Knots)
                AddCut(band.FirstAt(knot));
            var fit = new SectionTraceFit(_origin, tolerance);
            var from = domain.Min;
            foreach (var to in sites.Skip(1))
            {
                var span = new ParameterInterval(from, to);
                FitSpan(fit, span, f =>
                {
                    var p = span.Evaluate(f);
                    return RevolutionSite(a, b, angular, new(p, band.SecondAt(p)));
                });
                from = to;
            }
            AddFit(fit, kind);

            void AddCut(double knot)
            {
                if (knot > domain.Min + AngularRoundoff && knot < domain.Max - AngularRoundoff &&
                    !sites.GetViewBetween(knot - AngularRoundoff, knot + AngularRoundoff).Any())
                    sites.Add(knot);
            }
        }

        private static SectionUvPair RevolutionSite(RevolutionChart a, RevolutionChart b, Point2d angular, Point2d profile) =>
            new(a.Map.ToInput(new Point2d(angular.X, profile.X)), b.Map.ToInput(new Point2d(angular.Y, profile.Y)));

        private readonly record struct MeridianBand(SplineCurveOverlap Pair, double ChartWeight)
        {
            internal double FirstAt(double second) => MapToFirstProfile(Pair, ChartWeight, second);

            internal double SecondAt(double first) => MapToSecondProfile(Pair, ChartWeight, first);
        }
    }
}
