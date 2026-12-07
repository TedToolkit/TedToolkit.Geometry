namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private static bool TryReadAxialOffset(BSplineCurve first, BSplineCurve second, SplineCurveOverlap overlap,
            Vector3d axis, double roundoff, out double offset, out double chartWeight)
        {
            offset = 0;
            chartWeight = 1;
            var range = new ParameterInterval(overlap.SecondStartParameter, overlap.SecondEndParameter);
            if (!(overlap.FirstParameters.Length > 0 && range.Length > 0))
                return false;
            var a = first.Extract(overlap.FirstParameters).Reparameterize(UnitSquare.U);
            var b = second.Extract(range).Reparameterize(UnitSquare.U);
            if (overlap.SecondStartParameter > overlap.SecondEndParameter)
                b = b.Reverse();
            var degree = Math.Max(a.Degree, b.Degree);
            a = a.ElevateDegree(degree);
            b = b.ElevateDegree(degree);
            var addA = MissingKnots(a.Knots, b.Knots);
            var addB = MissingKnots(b.Knots, a.Knots);
            a = a.InsertKnots(addA);
            b = b.InsertKnots(addB);
            var weightsA = a.Weights;
            var weightsB = b.Weights;
            if (a.ControlPoints.Length == degree + 1)
            {
                // On one Bézier span, multiplying weights by a geometric
                // progression composes the chart with a fractional-linear map.
                var wa = weightsA.IsEmpty ? 1 : weightsA[1] / weightsA[0];
                var wb = weightsB.IsEmpty ? 1 : weightsB[1] / weightsB[0];
                chartWeight = wb / wa;
                if (!(chartWeight > 0 && double.IsFinite(chartWeight) && double.IsFinite(1 / chartWeight)))
                    return false;
                if (Math.Abs(chartWeight - 1) <= AngularRoundoff)
                    chartWeight = 1;
            }
            offset = b.ControlPoints[0].OffsetFrom(a.ControlPoints[0]).Dot(axis);
            var translation = axis.Scale(offset);
            // A constant axial offset under the paired profile parameters
            // makes the common axial interval independent of the profile.
            // A curve intersection's sampled overlap alone cannot prove it.
            var power = 1d;
            for (var i = 0; i < a.ControlPoints.Length; i++, power *= chartWeight)
            {
                var wa = (weightsA.IsEmpty ? 1 : weightsA[i] / weightsA[0]) * power;
                var wb = weightsB.IsEmpty ? 1 : weightsB[i] / weightsB[0];
                if (!double.IsFinite(wa) || !double.IsFinite(wb) || Math.Abs(wa - wb) > AngularRoundoff * Math.Max(wa, wb) ||
                    b.ControlPoints[i].OffsetFrom(a.ControlPoints[i]).Subtract(translation).Length > roundoff)
                    return false;
            }
            return true;
        }

        private static bool HasSmoothSeam(BSplineCurve profile, double roundoff)
        {
            var start = profile.EvaluateWithDerivative(profile.DomainStart);
            var end = profile.EvaluateWithDerivative(profile.DomainEnd, SplineKnotSide.Left);
            return start.Point.OffsetFrom(end.Point).Length <= roundoff &&
                start.Derivative.TryNormalizeDirection(out var incoming) && end.Derivative.TryNormalizeDirection(out var outgoing) &&
                incoming.Dot(outgoing) >= 1 - AngularRoundoff;
        }

        private void EmitParallelBands(RuledChart a, RuledChart b, Vector3d axis, List<ParallelBand> bands, bool seam, double roundoff,
            bool preserveVisitPairs = false)
        {
            foreach (var band in bands)
            {
                var range = band.Profile.FirstParameters;
                if (range.Length == 0)
                {
                    EmitParallelGenerator(a, b, band.Axial, range.Min, band.Profile.SecondStartParameter, band.Stations, roundoff,
                        SplineSectionKind.Tangent, band.ReverseWitnesses);
                    continue;
                }
                if (band.Stations.Length <= roundoff)
                {
                    EmitProfile(band, range, band.Stations.Midpoint, SplineSectionKind.Tangent);
                    continue;
                }
                _overlaps.Add(band.ReadDomains(a, b));
                if (_trimCharts is not null)
                    continue;
                EmitEnd(band, band.Stations.Min, increasing: false);
                EmitEnd(band, band.Stations.Max, increasing: true);
                EmitSide(band, range.Min, increasing: false);
                EmitSide(band, range.Max, increasing: true);
            }

            void EmitEnd(ParallelBand band, double station, bool increasing)
            {
                var exposed = new List<ParameterInterval> { band.Profile.FirstParameters };
                foreach (var neighbor in bands)
                    if (neighbor != band && neighbor.Stations.Length > roundoff &&
                        neighbor.Stations.Contains(station, roundoff) &&
                        (!preserveVisitPairs || MatchesProfilePair(band, neighbor)) &&
                        (increasing ? neighbor.Stations.Max > station + roundoff : neighbor.Stations.Min < station - roundoff))
                        exposed = SubtractStations(exposed, neighbor.Profile.FirstParameters, AngularRoundoff);
                foreach (var span in exposed)
                    if (span.Length > AngularRoundoff)
                        EmitProfile(band, span, station, SplineSectionKind.CoincidentBoundary);
            }

            void EmitSide(ParallelBand band, double at, bool increasing)
            {
                var exposed = new List<ParameterInterval> { band.Stations };
                var point = a.Profile.Evaluate(at);
                foreach (var (neighbor, other) in BandsAt(bands, at, seam))
                {
                    if (neighbor == band && Math.Abs(other - at) <= AngularRoundoff || neighbor.Stations.Length <= roundoff)
                        continue;
                    if (preserveVisitPairs && Math.Abs(neighbor.SecondAt(other) - band.SecondAt(at)) > AngularRoundoff)
                        continue;
                    var range = neighbor.Profile.FirstParameters;
                    if (increasing ? range.Max <= other + AngularRoundoff : range.Min >= other - AngularRoundoff)
                        continue;
                    var offset = a.Profile.Evaluate(other).OffsetFrom(point).Dot(axis);
                    exposed = SubtractStations(exposed, ShiftStations(neighbor.Stations, offset), roundoff);
                }
                foreach (var span in exposed)
                    if (span.Length > roundoff)
                        EmitParallelGenerator(a, b, band.Axial, at, band.SecondAt(at), span, roundoff,
                            SplineSectionKind.CoincidentBoundary, band.ReverseWitnesses);
            }

            void EmitProfile(ParallelBand band, ParameterInterval domain, double station, SplineSectionKind kind)
            {
                var sites = new SortedSet<double> { domain.Min, domain.Max };
                foreach (var knot in a.Profile.Knots)
                    AddCut(knot);
                foreach (var knot in b.Profile.Knots)
                    AddCut(band.FirstAt(knot));
                var fit = new SectionTraceFit(_origin, tolerance);
                var start = domain.Min;
                foreach (var end in sites.Skip(1))
                {
                    var span = new ParameterInterval(start, end);
                    FitSpan(fit, span, fraction => band.Read(a, b, span.Evaluate(fraction), station));
                    start = end;
                }
                AddFit(fit, kind);

                void AddCut(double parameter)
                {
                    if (parameter > domain.Min + AngularRoundoff && parameter < domain.Max - AngularRoundoff &&
                        !sites.GetViewBetween(parameter - AngularRoundoff, parameter + AngularRoundoff).Any())
                        sites.Add(parameter);
                }
            }

            static bool MatchesProfilePair(ParallelBand first, ParallelBand second) =>
                first.Profile.FirstParameters.TryIntersect(second.Profile.FirstParameters, out var common) &&
                Math.Abs(first.SecondAt(common.Min) - second.SecondAt(common.Min)) <= AngularRoundoff &&
                Math.Abs(first.SecondAt(common.Midpoint) - second.SecondAt(common.Midpoint)) <= AngularRoundoff &&
                Math.Abs(first.SecondAt(common.Max) - second.SecondAt(common.Max)) <= AngularRoundoff;
        }

        private static IEnumerable<(ParallelBand Band, double At)> BandsAt(List<ParallelBand> bands, double u, bool seam)
        {
            var opposite = seam && u <= AngularRoundoff ? 1 : seam && u >= 1 - AngularRoundoff ? 0 : double.NaN;
            foreach (var band in bands)
            {
                var range = band.Profile.FirstParameters;
                if (range.Contains(u, AngularRoundoff))
                    yield return (band, range.Clamp(u));
                if (double.IsFinite(opposite) && range.Contains(opposite, AngularRoundoff))
                    yield return (band, range.Clamp(opposite));
            }
        }

        private static ParameterInterval ShiftStations(ParameterInterval stations, double offset) =>
            new(stations.Min + offset, stations.Max + offset);

        private static List<ParameterInterval> SubtractStations(List<ParameterInterval> spans, ParameterInterval cover, double roundoff)
        {
            var rest = new List<ParameterInterval>(spans.Count);
            foreach (var span in spans)
            {
                if (span.Length <= roundoff)
                {
                    if (!cover.Contains(span.Midpoint, roundoff))
                        rest.Add(span);
                    continue;
                }
                if (cover.Min >= span.Max - roundoff || cover.Max <= span.Min + roundoff || cover.Length <= roundoff)
                {
                    rest.Add(span);
                    continue;
                }
                if (cover.Min > span.Min + roundoff)
                    rest.Add(new(span.Min, cover.Min));
                if (cover.Max < span.Max - roundoff)
                    rest.Add(new(cover.Max, span.Max));
            }
            return rest;
        }

        private readonly record struct ParallelBand(SplineCurveOverlap Profile, ParallelStations Axial, ParameterInterval Stations,
            double ChartWeight, bool ReverseWitnesses = false)
        {
            internal double FirstAt(double second) => MapToFirstProfile(Profile, ChartWeight, second);

            internal double SecondAt(double first) => Profile.FirstParameters.Length == 0
                ? Profile.SecondStartParameter : MapToSecondProfile(Profile, ChartWeight, first);

            internal SectionUvPair Read(RuledChart a, RuledChart b, double first, double station, double endpointRoundoff = 0)
            {
                var site = Axial.ToInput(a, b, first, SecondAt(first), station, endpointRoundoff);
                return ReverseWitnesses ? new(site.Second, site.First) : site;
            }

            internal SplineSurfaceOverlap ReadDomains(RuledChart a, RuledChart b, double endpointRoundoff = 0)
            {
                var first = Profile.FirstParameters;
                var low = Read(a, b, first.Min, Stations.Min, endpointRoundoff);
                var high = Read(a, b, first.Max, Stations.Max, endpointRoundoff);
                return new(new(low.First, high.First), new(low.Second, high.Second));
            }
        }

        private static double MapToFirstProfile(SplineCurveOverlap pair, double weight, double second)
        {
            var fraction = Math.Clamp((second - pair.SecondStartParameter) /
                (pair.SecondEndParameter - pair.SecondStartParameter), 0, 1);
            return pair.FirstParameters.Evaluate(SplineChartMap.Projective(fraction, weight));
        }

        private static double MapToSecondProfile(SplineCurveOverlap pair, double weight, double first)
        {
            var fraction = Math.Clamp((first - pair.FirstParameters.Min) / pair.FirstParameters.Length, 0, 1);
            fraction = SplineChartMap.Projective(fraction, 1 / weight);
            return Math.Clamp(Math.FusedMultiplyAdd(fraction, pair.SecondEndParameter - pair.SecondStartParameter,
                pair.SecondStartParameter), 0, 1);
        }
    }
}
