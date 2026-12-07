namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static (SurfaceParameterAxis Axis, double Start, double End)? ReadAxialRuling(BSplineSurface support,
        Bounds2d domain, Point3d origin, Vector3d axis, double roundoff) =>
        SplinePairSection.ReadAxialRuling(support, domain, origin, axis, roundoff);

    private sealed partial class SplinePairSection
    {
        internal static (SurfaceParameterAxis Axis, double Start, double End)? ReadAxialRuling(BSplineSurface support,
            Bounds2d domain, Point3d origin, Vector3d axis, double roundoff)
        {
            foreach (var chart in ReadRulings(support, domain, roundoff))
            {
                if (chart.Ruling.Cross(axis).Length > roundoff)
                    continue;
                var anchor = chart.Profile.ControlPoints[0];
                var flat = true;
                foreach (var point in chart.Profile.ControlPoints)
                    flat &= Math.Abs(point.OffsetFrom(anchor).Dot(axis)) <= roundoff;
                if (!flat)
                    continue;
                var start = anchor.OffsetFrom(origin).Dot(axis);
                return (chart.Map.Swap ? SurfaceParameterAxis.U : SurfaceParameterAxis.V, start, start + chart.Ruling.Dot(axis));
            }
            return null;
        }

        private bool TryIntersectRuled()
        {
            var scale = Math.Max(1, Math.Max(first.GetControlNetBounds().Size.Length, second.GetControlNetBounds().Size.Length));
            var roundoff = Math.Min(tolerance / 256, AngularRoundoff * scale);
            var candidatesA = ReadRulings(first, firstDomain, roundoff).ToArray();
            if (candidatesA.Length == 0)
                return false;
            var candidatesB = ReadRulings(second, secondDomain, roundoff).ToArray();
            foreach (var a in candidatesA)
            foreach (var b in candidatesB)
            {
                var axisA = a.Ruling.Divide(a.Ruling.Length);
                var axisB = b.Ruling.Divide(b.Ruling.Length);
                var cross = axisA.Cross(axisB);
                try
                {
                    if (cross.Length <= AngularRoundoff)
                    {
                        if (axisA.Cross(b.Ruling).Length <= roundoff && TryIntersectParallelRuled(a, b, axisA, roundoff))
                            return true;
                    }
                    else if (roundoff / cross.Length <= tolerance / 32 && cross.TryNormalizeDirection(out var normal))
                    {
                        // Equality of the two profile heights eliminates both axial
                        // parameters. The dual basis then recovers their coordinates.
                        var frame = new RulingProjection(_origin, normal.Divide(scale),
                            axisB.Cross(normal).Divide(a.Ruling.Length * cross.Length),
                            normal.Cross(axisA).Divide(b.Ruling.Length * cross.Length));
                        if (TryIntersectCrossRuled(a, b, frame, roundoff, scale))
                            return true;
                    }
                }
                catch (ArithmeticException)
                {
                    // A rejected projection has no output. Retry with another
                    // ruling or let the general patch search handle the pair.
                    ResetSectionOutput();
                }
            }
            return false;
        }

        private bool TryIntersectCrossRuled(RuledChart a, RuledChart b, RulingProjection frame, double roundoff, double scale)
        {
            var heightsA = ReadMonotoneProfiles(a.Profile, frame, roundoff / scale);
            var heightsB = ReadMonotoneProfiles(b.Profile, frame, roundoff / scale);
            if (heightsA is null || heightsB is null)
                return false;
            var contacts = new List<SectionUvPair>();
            foreach (var spanA in heightsA)
            foreach (var spanB in heightsB)
                TraceRuledProfiles(a, spanA, b, spanB, frame, roundoff / scale, _segments, contacts);

            ReadRuledJunctions(_segments, roundoff);
            AssembleDistinctSections(point => _junctions.Any(junction => junction.Point.OffsetFrom(point).Length <= tolerance / 64));
            foreach (var contact in contacts)
                if (!_segments.Any(segment => SameSite(segment.Start, contact) || SameSite(segment.End, contact)))
                {
                    var point = first.Evaluate(contact.First.X, contact.First.Y);
                    if (_junctions.All(junction => junction.Point.OffsetFrom(point).Length > tolerance / 64))
                        AddContact(contact);
                }
            return true;
        }

        private static IEnumerable<RuledChart> ReadRulings(BSplineSurface surface, Bounds2d domain, double roundoff)
        {
            var active = surface.Extract(domain).Reparameterize(UnitSquare);
            if (TryReadRuling(active, new(domain, false, false, false), roundoff, out var alongV))
                yield return alongV;
            if (TryReadRuling(active.SwapUV(), new(domain, true, false, false), roundoff, out var alongU))
                yield return alongU;
        }

        private static bool TryReadRuling(BSplineSurface surface, SplineChartMap map, double roundoff, out RuledChart chart)
        {
            chart = default;
            if (HasDiscontinuity(surface.KnotsU, surface.DegreeU) || HasDiscontinuity(surface.KnotsV, surface.DegreeV))
                return false;
            var stride = surface.ControlPointCountV;
            var points = surface.ControlPoints;
            var weights = surface.Weights;
            var ruling = points[stride - 1].OffsetFrom(points[0]);
            if (!(ruling.Length > roundoff && double.IsFinite(ruling.Length)))
                return false;
            for (var j = 1; j < stride; j++)
            {
                var target = ruling.Scale(Greville(surface.KnotsV, j, surface.DegreeV));
                for (var i = 0; i < points.Length; i += stride)
                    if ((!weights.IsEmpty && weights[i] != weights[i + j]) ||
                        points[i + j].OffsetFrom(points[i]).Subtract(target).Length > roundoff)
                        return false;
            }
            chart = new(surface.CreateIsoCurveAtV(0), ruling, map, surface.KnotsV.ToArray().Distinct().ToArray());
            return true;
        }

        private static MonotoneProfile[]? ReadMonotoneProfiles(BSplineCurve profile, RulingProjection frame, double roundoff)
        {
            var result = new List<MonotoneProfile>();
            foreach (var interval in SplitAtKnots(profile.Knots, new(profile.DomainStart, profile.DomainEnd)))
            {
                var patch = profile.Extract(interval);
                var sites = BSplineCurve.CoordinateStationaryParameters(patch, frame.Height);
                var start = interval.Min;
                foreach (var fraction in sites.Skip(1))
                {
                    var end = fraction == 1 ? interval.Max : interval.Evaluate(fraction);
                    var resolution = 4 * AngularRoundoff * interval.Length;
                    if (end <= start || fraction < 1 && Math.Min(end - start, interval.Max - end) <= resolution)
                        continue;
                    var piece = patch.Extract(new(start, end));
                    var controls = piece.ControlPoints;
                    var min = frame.ReadHeight(controls[0]);
                    var max = frame.ReadHeight(controls[^1]);
                    if (Math.Abs(max - min) <= roundoff)
                        return null;
                    var order = Math.Sign(max - min);
                    var previous = min;
                    foreach (var point in controls[1..])
                    {
                        var value = frame.ReadHeight(point);
                        if (order * (value - previous) < -roundoff)
                            return null;
                        previous = value;
                    }
                    result.Add(new(piece, min, max));
                    start = end;
                }
            }
            return result.ToArray();
        }

        private void TraceRuledProfiles(RuledChart a, MonotoneProfile spanA, RuledChart b, MonotoneProfile spanB,
            RulingProjection frame, double roundoff, List<SplineSectionDraft> segments, List<SectionUvPair> contacts)
        {
            if (!spanA.Heights.TryIntersect(spanB.Heights, out var height))
            {
                var separation = Math.Max(spanA.Heights.Min, spanB.Heights.Min) - Math.Min(spanA.Heights.Max, spanB.Heights.Max);
                if (separation <= roundoff)
                {
                    var at = Math.Min(spanA.Heights.Max, spanB.Heights.Max) + separation / 2;
                    var contact = Read(at, endpoint: true);
                    if (Inside(contact.Axial))
                        contacts.Add(contact.Site);
                }
                return;
            }

            var cuts = new SortedSet<double> { height.Min, height.Max };
            if (height.Length > 0)
            {
                ReadCuts(frame.FirstDual, a.AxialKnots, sign: 1);
                ReadCuts(frame.SecondDual, b.AxialKnots, sign: -1);
            }
            var sites = cuts.ToArray();
            for (var i = 0; i < sites.Length; i++)
            {
                var at = sites[i];
                var site = Read(at, endpoint: true);
                if (Inside(site.Axial))
                    contacts.Add(site.Site);
                if (i == sites.Length - 1)
                    continue;
                var range = new ParameterInterval(at, sites[i + 1]);
                var middle = Read(range.Midpoint);
                if (!Inside(middle.Axial))
                    continue;
                var end = Read(range.Max, endpoint: true);
                if (!Inside(site.Axial) || !Inside(end.Axial))
                    throw new ArithmeticException("A projected ruling cut is outside its axial window.");
                segments.Add(new(site.Site, middle.Site, end.Site, EvaluateFirst(site.Site), EvaluateFirst(end.Site),
                    range, fraction =>
                    {
                        var eased = Math.Sin(Math.PI / 2 * fraction);
                        return Read(range.Evaluate(eased * eased)).Site;
                    }));
            }

            Point3d EvaluateFirst(SectionUvPair site) => first.Evaluate(site.First.X, site.First.Y);

            (SectionUvPair Site, Point2d Axial) Read(double level, bool endpoint = false)
            {
                // Two extrema at the same model height can differ by a few
                // ulps. Inverting those ulps at a stationary end would move
                // its UV by their square root and hide parallel normals.
                var snap = endpoint ? roundoff : 0;
                var u = spanA.Invert(level, frame, snap);
                var s = spanB.Invert(level, frame, snap);
                var offset = spanB.Curve.Evaluate(s).OffsetFrom(spanA.Curve.Evaluate(u));
                var v = offset.Dot(frame.FirstDual);
                var t = -offset.Dot(frame.SecondDual);
                return (new(a.Map.ToInput(new Point2d(u, Math.Clamp(v, 0, 1))),
                    b.Map.ToInput(new Point2d(s, Math.Clamp(t, 0, 1)))), new(v, t));
            }

            bool Inside(Point2d axial) => UnitSquare.Contains(axial, 8 * roundoff *
                Math.Max(frame.FirstDual.Length, frame.SecondDual.Length) / frame.Height.Length);

            void ReadCuts(Vector3d axial, double[] knots, int sign)
            {
                var projectedB = frame.Project(spanB.Curve, axial, 0);
                foreach (var knot in knots)
                {
                    var projectedA = frame.Project(spanA.Curve, axial, sign * knot);
                    var found = projectedA.IntersectCurve(projectedB, roundoff);
                    foreach (var hit in found.Points)
                        AddCut(hit.FirstPoint.X);
                    foreach (var overlap in found.LinearOverlaps.Concat(found.CurvedOverlaps))
                    {
                        AddCut(projectedA.Evaluate(overlap.FirstParameters.Min).X);
                        AddCut(projectedA.Evaluate(overlap.FirstParameters.Max).X);
                    }
                }
            }

            void AddCut(double value)
            {
                if (value > height.Min + roundoff && value < height.Max - roundoff &&
                    cuts.GetViewBetween(value - roundoff, value + roundoff).Count == 0)
                    cuts.Add(value);
            }
        }

        private void ReadRuledJunctions(List<SplineSectionDraft> segments, double roundoff)
        {
            var tangentEnds = new List<TangentSectionEnd>();
            foreach (var arc in segments)
            {
                ReadEnd(arc.Start, arc.StartPoint, 1d / 1024, arc.Read);
                ReadEnd(arc.End, arc.EndPoint, 1 - 1d / 1024, arc.Read);
            }
            RegisterJunctions(tangentEnds);

            void ReadEnd(SectionUvPair site, Point3d point, double probe, Func<double, SectionUvPair> read)
            {
                if (IsTangent(site))
                {
                    var near = read(probe);
                    var offset = first.Evaluate(near.First.X, near.First.Y).OffsetFrom(point);
                    if (offset.Length > roundoff && offset.TryNormalizeDirection(out var direction))
                        tangentEnds.Add(new(site, point, direction));
                }
            }
        }

        private readonly record struct RuledChart(BSplineCurve Profile, Vector3d Ruling, SplineChartMap Map, double[] AxialKnots);

        private readonly record struct MonotoneProfile(BSplineCurve Curve, double Start, double End)
        {
            internal ParameterInterval Heights => new(Math.Min(Start, End), Math.Max(Start, End));

            internal double Invert(double level, RulingProjection frame, double snap)
            {
                var increasing = Start < End;
                if (Math.Min(Math.Abs(level - Start), Math.Abs(level - End)) <= snap)
                    return Math.Abs(level - Start) <= Math.Abs(level - End) ? Curve.DomainStart : Curve.DomainEnd;
                if (increasing ? level <= Start : level >= Start)
                    return Curve.DomainStart;
                if (increasing ? level >= End : level <= End)
                    return Curve.DomainEnd;
                var low = Curve.DomainStart;
                var high = Curve.DomainEnd;
                for (var i = 0; i < 56; i++)
                {
                    var mid = low + (high - low) / 2;
                    if (!(low < mid && mid < high))
                        break;
                    var value = frame.ReadHeight(Curve.Evaluate(mid));
                    if (value == level)
                        return mid;
                    if (increasing == (value < level))
                        low = mid;
                    else
                        high = mid;
                }
                return low + (high - low) / 2;
            }
        }

        private readonly record struct RulingProjection(Point3d Origin, Vector3d Height, Vector3d FirstDual, Vector3d SecondDual)
        {
            internal double ReadHeight(Point3d point) => point.OffsetFrom(Origin).Dot(Height);

            internal BSplineCurve Project(BSplineCurve curve, Vector3d axial, double shift)
            {
                var coordinates = new Point3d[curve.ControlPoints.Length];
                for (var i = 0; i < coordinates.Length; i++)
                {
                    var offset = curve.ControlPoints[i].OffsetFrom(Origin);
                    coordinates[i] = new(offset.Dot(Height), offset.Dot(axial) + shift, 0);
                }
                return new(curve.Degree, coordinates, curve.Knots, curve.Weights);
            }
        }
    }
}
