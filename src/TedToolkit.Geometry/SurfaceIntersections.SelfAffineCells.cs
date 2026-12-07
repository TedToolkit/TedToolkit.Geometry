namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryIntersectSelfAffineCells(Bounds2d combined)
        {
            List<BezierSectionPatch> tiles = firstDomain.IsDisjointFrom(secondDomain)
                ? [.. MakePatches(first, firstDomain), .. MakePatches(second, secondDomain)]
                : ReadSelfTiles(combined);
            var scale = Math.Max(1, first.GetControlNetBounds().Size.Length);
            var roundoff = Math.Min(tolerance / 256, AngularRoundoff * scale);
            var uvRoundoff = AngularRoundoff * Math.Max(1, combined.MaximumMagnitude);
            var planes = new PlanarSurface3d[tiles.Count];
            for (var i = 0; i < tiles.Count; i++)
                if (!TryReadPlane(tiles[i].Surface, UnitSquare, roundoff, out planes[i]))
                    return false;

            var regions = new List<SurfaceIntersectionSample[]>();
            var segments = new List<AffineSectionSegment>();
            var points = new List<SurfaceIntersectionSample>();
            for (var i = 0; i < tiles.Count; i++)
            for (var j = i + 1; j < tiles.Count; j++)
            {
                var (a, b) = (i, j);
                if (!tiles[a].Domain.IsContainedBy(firstDomain) || !tiles[b].Domain.IsContainedBy(secondDomain))
                    (a, b) = (b, a);
                if (!tiles[a].Domain.IsContainedBy(firstDomain) || !tiles[b].Domain.IsContainedBy(secondDomain) ||
                    !tiles[a].Hull.Expand(roundoff).TryIntersect(tiles[b].Hull, out _))
                    continue;

                var hit = IntersectPlanes(planes[a], UnitSquare, planes[b], UnitSquare, Math.Max(double.Epsilon, 16 * roundoff));
                if (hit.Kind == PlanePlaneIntersectionKind.None)
                    continue;
                var sites = new SurfaceIntersectionSample[hit.Vertices.Length];
                for (var k = 0; k < sites.Length; k++)
                {
                    var vertex = hit.Vertices[k];
                    sites[k] = new(vertex.Point, tiles[a].ToInput(vertex.FirstParameters), tiles[b].ToInput(vertex.SecondParameters));
                }
                if (tiles[b].Domain.IsContainedBy(firstDomain) && tiles[a].Domain.IsContainedBy(secondDomain))
                    OrderInterchangeableVisits(sites, uvRoundoff);
                if (hit.Kind == PlanePlaneIntersectionKind.Region)
                    regions.Add(sites);
                else if (hit.Kind == PlanePlaneIntersectionKind.Segment && !IsSharedEdge(sites[0], sites[1]))
                    segments.Add(new(sites[0], sites[1], hit.SupportingPlanesCoincident ? SplineSectionKind.Tangent : SplineSectionKind.Crossing));
                else if (hit.Kind == PlanePlaneIntersectionKind.Point && sites[0].FirstParameters.DistanceTo(sites[0].SecondParameters) > uvRoundoff)
                    points.Add(sites[0]);
            }
            foreach (var region in regions)
            {
                if (TryReadRectangle(region, secondChart: false, uvRoundoff, out var a) &&
                    TryReadRectangle(region, secondChart: true, uvRoundoff, out var b))
                    _overlaps.Add(new(a, b));
                else
                    _overlapPolygons.Add(new(region));
                for (var i = 0; i < region.Length; i++)
                {
                    var start = region[i];
                    var end = region[(i + 1) % region.Length];
                    var segment = new AffineSectionSegment(start, end, SplineSectionKind.CoincidentBoundary);
                    foreach (var span in Exposed(segment, owner: region))
                        Emit(segment, span);
                }
            }
            AssembleDistinctSections(kind: SplineSectionKind.CoincidentBoundary, requireCollinear: true);
            _segments.Clear();

            var accepted = new List<AffineSectionSegment>();
            foreach (var segment in segments)
            {
                var spans = Exposed(segment, owner: null);
                foreach (var prior in accepted)
                    if (TryMatchSegment(segment, prior, uvRoundoff, out var common))
                        spans = SubtractStations(spans, common, AngularRoundoff);
                foreach (var span in spans)
                {
                    accepted.Add(segment.Restrict(span));
                    Emit(segment, span);
                }
            }
            AssembleDistinctSections();

            foreach (var point in points)
            {
                var station = new AffineSectionSegment(point, point, SplineSectionKind.Tangent);
                if (Exposed(station, owner: null).Count > 0 &&
                    accepted.All(segment => !TryMatchSegment(station, segment, uvRoundoff, out _)))
                    AddContact(new(point.FirstParameters, point.SecondParameters));
            }
            return true;

            bool IsSharedEdge(SurfaceIntersectionSample a, SurfaceIntersectionSample b) =>
                a.FirstParameters.DistanceTo(a.SecondParameters) <= uvRoundoff &&
                b.FirstParameters.DistanceTo(b.SecondParameters) <= uvRoundoff;

            List<ParameterInterval> Exposed(AffineSectionSegment segment, SurfaceIntersectionSample[]? owner)
            {
                var spans = new List<ParameterInterval> { UnitSquare.U };
                foreach (var region in regions)
                {
                    if (region == owner)
                        continue;
                    Subtract(region, reverse: false);
                    Subtract(region, reverse: true);
                    if (spans.Count == 0)
                        break;
                }
                return spans;

                void Subtract(SurfaceIntersectionSample[] region, bool reverse)
                {
                    if ((owner is null || OccupiesOutside(region, segment, reverse, uvRoundoff)) &&
                        ClipAffineCell(region, segment, reverse, uvRoundoff, out var covered))
                        spans = SubtractStations(spans, covered, AngularRoundoff);
                }
            }

            void Emit(AffineSectionSegment section, ParameterInterval span)
            {
                var edge = section.Restrict(span);
                if (edge.Start.Point.OffsetFrom(edge.End.Point).Length <= roundoff)
                    return;
                if (edge.Kind is SplineSectionKind.Crossing or SplineSectionKind.CoincidentBoundary)
                {
                    _segments.Add(new(edge.At(0), edge.At(.5), edge.At(1), edge.Start.Point, edge.End.Point, UnitSquare.U, edge.At));
                    return;
                }
                var fit = new SectionTraceFit(_origin, tolerance);
                FitSpan(fit, UnitSquare.U, edge.At);
                AddFit(fit, edge.Kind);
            }
        }

        private static void OrderInterchangeableVisits(SurfaceIntersectionSample[] sites, double margin)
        {
            // Use the actual witnesses. Two disjoint visits may share a tile interval
            // in one coordinate and have different interval order in a neighboring tile.
            var du = 0d;
            var dv = 0d;
            foreach (var site in sites)
            {
                du += site.FirstParameters.X - site.SecondParameters.X;
                dv += site.FirstParameters.Y - site.SecondParameters.Y;
            }
            var sameU = Math.Abs(du) <= margin * sites.Length;
            if (sameU ? dv <= 0 : du < 0)
                return;
            for (var i = 0; i < sites.Length; i++)
                sites[i] = new(sites[i].Point, sites[i].SecondParameters, sites[i].FirstParameters);
            if (sites.Length > 2 && ChartArea(sites, secondChart: false) < 0)
                Array.Reverse(sites);
        }

        private static double ChartArea(SurfaceIntersectionSample[] region, bool secondChart)
        {
            var origin = ReadChart(region[0], secondChart);
            var area = 0d;
            for (var i = 2; i < region.Length; i++)
                area += ReadChart(region[i - 1], secondChart).OffsetFrom(origin).Cross(ReadChart(region[i], secondChart).OffsetFrom(origin));
            return area;
        }

        private static Point2d ReadChart(SurfaceIntersectionSample vertex, bool secondChart) =>
            secondChart ? vertex.SecondParameters : vertex.FirstParameters;

        private static bool TryReadRectangle(SurfaceIntersectionSample[] vertices, bool secondChart, double margin, out Bounds2d bounds)
        {
            bounds = default;
            if (vertices.Length != 4)
                return false;
            var expected = new Bounds2d(Read(vertices[0]));
            foreach (var vertex in vertices.AsSpan(1))
                expected = expected.Include(Read(vertex));
            var cornerMask = 0;
            foreach (var vertex in vertices)
            {
                var uv = Read(vertex);
                var u = Math.Abs(uv.X - expected.U.Min) <= margin ? 0 : Math.Abs(uv.X - expected.U.Max) <= margin ? 1 : -1;
                var v = Math.Abs(uv.Y - expected.V.Min) <= margin ? 0 : Math.Abs(uv.Y - expected.V.Max) <= margin ? 2 : -1;
                if (u < 0 || v < 0)
                    return false;
                cornerMask |= 1 << (u + v);
            }
            bounds = expected;
            return cornerMask == 15;

            Point2d Read(SurfaceIntersectionSample vertex) => secondChart ? vertex.SecondParameters : vertex.FirstParameters;
        }

        private static bool OccupiesOutside(SurfaceIntersectionSample[] region, AffineSectionSegment edge, bool reverse, double margin)
        {
            var from = edge.Start.FirstParameters;
            var direction = edge.End.FirstParameters.OffsetFrom(from);
            var slack = margin * direction.Length;
            foreach (var vertex in region)
            {
                var uv = reverse ? vertex.SecondParameters : vertex.FirstParameters;
                if (direction.Cross(uv.OffsetFrom(from)) < -slack)
                    return true;
            }
            return false;
        }

        private static bool ClipAffineCell(SurfaceIntersectionSample[] region, AffineSectionSegment line, bool reverse,
            double margin, out ParameterInterval covered)
        {
            covered = default;
            var lo = 0d;
            var hi = 1d;
            if (!ClipChart(secondChart: false, line.Start.FirstParameters, line.End.FirstParameters) ||
                !ClipChart(secondChart: true, line.Start.SecondParameters, line.End.SecondParameters))
                return false;
            covered = new(lo, hi);
            return true;

            bool ClipChart(bool secondChart, Point2d start, Point2d end)
            {
                secondChart ^= reverse;
                var area = ChartArea(region, secondChart);
                if (area == 0)
                    return false;
                var positive = Math.Sign(area);
                for (var i = 0; i < region.Length; i++)
                {
                    var from = ReadChart(region[i], secondChart);
                    var edge = ReadChart(region[(i + 1) % region.Length], secondChart).OffsetFrom(from);
                    var slack = margin * edge.Length;
                    var a = positive * edge.Cross(start.OffsetFrom(from));
                    var b = positive * edge.Cross(end.OffsetFrom(from));
                    if (Math.Abs(a) <= slack)
                        a = 0;
                    if (Math.Abs(b) <= slack)
                        b = 0;
                    if (a < 0 && b < 0)
                        return false;
                    if (a < 0)
                        lo = Math.Max(lo, a / (a - b));
                    if (b < 0)
                        hi = Math.Min(hi, a / (a - b));
                    if (hi < lo)
                        return false;
                }
                return true;
            }

        }

        private static bool TryMatchSegment(AffineSectionSegment line, AffineSectionSegment other, double margin, out ParameterInterval common)
        {
            common = default;
            if (line.Start == line.End)
            {
                (line, other) = (other, line);
            }
            if (Compare(other.Start, other.End, out common))
                return true;
            return Compare(Reverse(other.Start), Reverse(other.End), out common);

            bool Compare(SurfaceIntersectionSample a, SurfaceIntersectionSample b, out ParameterInterval overlap)
            {
                overlap = default;
                var origin = line.Start.FirstParameters;
                var direction = line.End.FirstParameters.OffsetFrom(origin);
                var squared = direction.LengthSquared;
                if (!(squared > 0))
                    return false;
                var lo = a.FirstParameters.OffsetFrom(origin).Dot(direction) / squared;
                var hi = b.FirstParameters.OffsetFrom(origin).Dot(direction) / squared;
                var p = line.At(lo);
                var q = line.At(hi);
                if (!(p.First.DistanceTo(a.FirstParameters) <= margin && q.First.DistanceTo(b.FirstParameters) <= margin &&
                    p.Second.DistanceTo(a.SecondParameters) <= margin && q.Second.DistanceTo(b.SecondParameters) <= margin))
                    return false;
                return new ParameterInterval(lo, hi).TryIntersect(UnitSquare.U, out overlap);
            }

            static SurfaceIntersectionSample Reverse(SurfaceIntersectionSample site) =>
                new(site.Point, site.SecondParameters, site.FirstParameters);
        }

        private readonly record struct AffineSectionSegment(SurfaceIntersectionSample Start, SurfaceIntersectionSample End, SplineSectionKind Kind)
        {
            internal SectionUvPair At(double fraction) =>
                new(Point(Start.FirstParameters, End.FirstParameters, fraction), Point(Start.SecondParameters, End.SecondParameters, fraction));

            internal AffineSectionSegment Restrict(ParameterInterval span) => new(Read(span.Min), Read(span.Max), Kind);

            private SurfaceIntersectionSample Read(double t)
            {
                var uv = At(t);
                return new(Start.Point.Along(End.Point.OffsetFrom(Start.Point), t), uv.First, uv.Second);
            }
        }
    }
}
