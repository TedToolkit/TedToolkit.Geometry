namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static SplineSurfaceOverlap[] ReadCoincidentRuledRectangles(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, double tolerance) =>
        new SplinePairSection(first, firstDomain, second, secondDomain, tolerance, useTrimBoundaries: false)
            .ReadCoincidentRuledRectangles();

    private sealed partial class SplinePairSection
    {
        internal SplineSurfaceOverlap[] ReadCoincidentRuledRectangles()
        {
            var scale = Math.Max(1, Math.Max(first.GetControlNetBounds().Size.Length, second.GetControlNetBounds().Size.Length));
            var roundoff = Math.Min(tolerance / 256, AngularRoundoff * scale);
            var candidatesB = ReadRulings(second, secondDomain, roundoff).ToArray();
            if (candidatesB.Length == 0)
                return [];
            foreach (var a in ReadRulings(first, firstDomain, roundoff))
            {
                var axis = a.Ruling.Divide(a.Ruling.Length);
                foreach (var b in candidatesB)
                {
                    if (axis.Cross(b.Ruling).Length > Math.Min(roundoff, AngularRoundoff * b.Ruling.Length))
                        continue;
                    try
                    {
                        var projected = ProjectProfile(a.Profile, axis).IntersectCurve(ProjectProfile(b.Profile, axis), roundoff);
                        if (ReadParallelBands(a, b, axis, projected, roundoff) is { Count: > 0 } bands)
                            return bands.Where(band => band.Stations.Length > roundoff)
                                .Select(band => band.ReadDomains(a, b, roundoff)).ToArray();
                    }
                    catch (ArithmeticException)
                    {
                        // An unmeasurable projection supplies no overlap proof.
                    }
                }
            }
            return [];
        }

        private bool TryIntersectParallelRuled(RuledChart a, RuledChart b, Vector3d axis, double roundoff)
        {
            var alongA = a.Ruling.Dot(axis);
            var alongB = b.Ruling.Dot(axis);
            var profileA = ProjectProfile(a.Profile, axis);
            var profileB = ProjectProfile(b.Profile, axis);
            var section = profileA.IntersectCurve(profileB, roundoff);
            if (ReadParallelBands(a, b, axis, section, roundoff) is not { } bands)
                return false;

            if (useTrimBoundaries)
            {
                var cells = ReadParallelTrimCells(a, b, bands, roundoff);
                if (cells.Length != 0)
                    _trimCharts = ForTrimCells(cells);
            }
            var seam = bands.Count > 0 && HasSmoothSeam(profileA, roundoff);
            EmitParallelBands(a, b, axis, bands, seam, roundoff);

            var kept = new List<(Point3d ProfilePoint, ParameterInterval Stations)>();
            foreach (var hit in section.Points)
            {
                var startA = a.Profile.Evaluate(hit.FirstParameter, hit.FirstSide).OffsetFrom(_origin).Dot(axis);
                var startB = b.Profile.Evaluate(hit.SecondParameter, hit.SecondSide).OffsetFrom(_origin).Dot(axis);
                var axial = new ParallelStations(startA, alongA, startB, alongB);
                if (!axial.TryIntersect(roundoff, out var stations))
                    continue;
                var uncovered = new List<ParameterInterval> { stations };
                foreach (var (band, at) in BandsAt(bands, hit.FirstParameter, seam))
                {
                    var start = a.Profile.Evaluate(at).OffsetFrom(_origin).Dot(axis);
                    uncovered = SubtractStations(uncovered, ShiftStations(band.Stations, start), roundoff);
                }
                // A periodic profile can report the same generator at both
                // copies of a seam. Use one pair of source chart witnesses.
                foreach (var interval in uncovered)
                {
                    if (kept.Any(item => item.ProfilePoint.OffsetFrom(hit.FirstPoint).Length <= roundoff &&
                        Math.Abs(item.Stations.Min - interval.Min) <= roundoff && Math.Abs(item.Stations.Max - interval.Max) <= roundoff))
                        continue;
                    kept.Add((hit.FirstPoint, interval));
                    EmitParallelGenerator(a, b, axial, hit.FirstParameter, hit.SecondParameter, interval, roundoff);
                }
            }
            return true;
        }

        private static List<ParallelBand>? ReadParallelBands(RuledChart a, RuledChart b, Vector3d axis,
            SplineCurveIntersections section, double roundoff)
        {
            var alongA = a.Ruling.Dot(axis);
            var alongB = b.Ruling.Dot(axis);
            var bands = new List<ParallelBand>();
            foreach (var overlap in section.LinearOverlaps.Concat(section.CurvedOverlaps))
            {
                if (!TryReadAxialOffset(a.Profile, b.Profile, overlap, axis, roundoff, out var offset, out var chartWeight))
                    return null;
                var axial = new ParallelStations(0, alongA, offset, alongB);
                if (axial.TryIntersect(roundoff, out var common))
                    bands.Add(new(overlap, axial, common, chartWeight));
            }
            return bands;
        }

        private BSplineCurve ProjectProfile(BSplineCurve profile, Vector3d axis)
        {
            var points = new Point3d[profile.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
            {
                var offset = profile.ControlPoints[i].OffsetFrom(_origin);
                points[i] = offset.Subtract(axis.Scale(offset.Dot(axis))).AsPoint();
            }
            return new(profile.Degree, points, profile.Knots, profile.Weights);
        }

        private void EmitParallelGenerator(RuledChart a, RuledChart b, ParallelStations axial, double u, double s,
            ParameterInterval stations, double roundoff, SplineSectionKind? kind = null, bool reverseWitnesses = false)
        {
            var middle = Read(stations.Midpoint);
            if (stations.Length <= roundoff)
            {
                AddContact(middle);
                return;
            }

            var cuts = new SortedSet<double> { stations.Min, stations.Max };
            ReadCuts(a.AxialKnots, axial.StartA, axial.StepA);
            ReadCuts(b.AxialKnots, axial.StartB, axial.StepB);
            var fit = new SectionTraceFit(_origin, tolerance);
            var start = stations.Min;
            foreach (var end in cuts.Skip(1))
            {
                var span = new ParameterInterval(start, end);
                FitSpan(fit, span, fraction => Read(span.Evaluate(fraction)));
                start = end;
            }
            AddFit(fit, kind ?? (IsTangent(middle) ? SplineSectionKind.Tangent : SplineSectionKind.Crossing));

            SectionUvPair Read(double station)
            {
                var site = axial.ToInput(a, b, u, s, station);
                return reverseWitnesses ? new(site.Second, site.First) : site;
            }

            void ReadCuts(double[] knots, double offset, double step)
            {
                foreach (var knot in knots)
                {
                    var station = Math.FusedMultiplyAdd(knot, step, offset);
                    if (station > stations.Min + roundoff && station < stations.Max - roundoff &&
                        !cuts.GetViewBetween(station - roundoff, station + roundoff).Any())
                        cuts.Add(station);
                }
            }
        }

        private readonly record struct ParallelStations(double StartA, double StepA, double StartB, double StepB)
        {
            internal bool TryIntersect(double roundoff, out ParameterInterval stations)
            {
                var a = new ParameterInterval(StartA, StartA + StepA);
                var b = new ParameterInterval(StartB, StartB + StepB);
                if (a.TryIntersect(b, out stations))
                    return true;
                var low = Math.Max(a.Min, b.Min);
                var high = Math.Min(a.Max, b.Max);
                if (!(low - high <= roundoff))
                    return false;
                stations = new(high + (low - high) / 2);
                return true;
            }

            internal SectionUvPair ToInput(RuledChart a, RuledChart b, double u, double s, double station,
                double endpointRoundoff = 0) =>
                new(a.Map.ToInput(new Point2d(u, NormalizeStation(station - StartA, StepA, endpointRoundoff))),
                    b.Map.ToInput(new Point2d(s, NormalizeStation(station - StartB, StepB, endpointRoundoff))));

            private static double NormalizeStation(double offset, double step, double endpointRoundoff)
            {
                // Recognize a shared end at the scale of the ruling calculation, in model units.
                if (endpointRoundoff > 0)
                {
                    if (Math.Abs(offset) <= endpointRoundoff)
                        return 0;
                    if (Math.Abs(offset - step) <= endpointRoundoff)
                        return 1;
                }
                return Math.Clamp(offset / step, 0, 1);
            }
        }
    }
}
