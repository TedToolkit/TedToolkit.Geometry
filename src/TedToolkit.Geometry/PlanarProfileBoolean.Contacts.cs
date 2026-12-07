namespace TedToolkit.Geometry;

public static partial class PlanarProfileBoolean
{
    private sealed partial class ProfileArrangement
    {
        internal void CheckSeparatedRegions(IEnumerable<PlanarProfileRegion> regions)
        {
            var previous = new List<ProfileEdge>();
            foreach (var region in regions)
            {
                var operand = new Operand([region]);
                if (FindContacts(operand.Edges, [.. previous]))
                    throw new NotSupportedException("Planar material regions touch at a boundary.");
                previous.AddRange(operand.Edges);
            }
        }

        private bool FindContacts(ProfileEdge[] first, ProfileEdge[] second)
        {
            var ordered = second.OrderBy(edge => edge.Bounds.Min.X).ToArray();
            var found = false;
            foreach (var a in first)
            {
                CheckWork();
                foreach (var b in ordered)
                {
                    if (b.Bounds.Min.X > a.Bounds.Max.X + _contact)
                        break;
                    CheckWork();
                    if (!CellGridBoundaryIndex.Overlaps(a.Bounds, b.Bounds, _contact))
                        continue;
                    found |= a.Analytic is { } x && b.Analytic is { } y ? FindAnalytic(a, b, x, y) : FindSpline(a, b);
                }
            }
            return found;
        }

        private bool FindAnalytic(ProfileEdge a, ProfileEdge b, CellGridPiece x, CellGridPiece y)
        {
            Span<Point2d> hits = stackalloc Point2d[4];
            var sameSupport = OnSameSupport(x, y);
            var count = 0;
            if (sameSupport)
            {
                AddEndpoint(x.Start, y, hits, ref count);
                AddEndpoint(x.End, y, hits, ref count);
                AddEndpoint(y.Start, x, hits, ref count);
                AddEndpoint(y.End, x, hits, ref count);
            }
            else
                count = CellGridFreeClip.Intersections(x, y, hits);
            var pairs = new List<(double A, double B)>(count);
            for (var i = 0; i < count; i++)
            {
                var point = hits[i];
                if (!ReadAnalyticParameter(x, point, out var ta) || !ReadAnalyticParameter(y, point, out var tb))
                    continue;
                pairs.Add((ta, tb));
                a.Cuts.Add(ta);
                b.Cuts.Add(tb);
            }
            if (!sameSupport || pairs.Count < 2)
                return pairs.Count != 0;
            var sameDirection = x.IsArc ? x.Sweep * y.Sweep > 0 : x.End.OffsetFrom(x.Start).Dot(y.End.OffsetFrom(y.Start)) > 0;
            pairs.Sort(static (p, q) => p.A.CompareTo(q.A));
            for (var i = 1; i < pairs.Count; i++)
            {
                var lo = pairs[i - 1];
                var hi = pairs[i];
                if (!(hi.A > lo.A && Math.Abs(hi.B - lo.B) > 1e-14 &&
                      (hi.B > lo.B) == sameDirection))
                    continue;
                var center = a.Segment.Evaluate(double.Lerp(lo.A, hi.A, .5));
                if (y.DistanceTo(center) <= _contact)
                    AddOverlap(a, b, lo.A, hi.A, lo.B, hi.B);
            }
            return true;

            void AddEndpoint(Point2d point, CellGridPiece other, Span<Point2d> result, ref int written)
            {
                if (other.DistanceTo(point) <= _contact)
                    result[written++] = point;
            }
        }

        private bool OnSameSupport(CellGridPiece a, CellGridPiece b)
        {
            if (a.IsArc || b.IsArc)
                return a.IsArc && b.IsArc && a.Center.DistanceTo(b.Center) <= _contact * .5 &&
                    Math.Abs(a.Radius - b.Radius) <= _contact * .5;
            var x = a.End.OffsetFrom(a.Start);
            var y = b.End.OffsetFrom(b.Start);
            var length = x.Length;
            return Math.Abs(x.Cross(y)) <= 2e-9 * length * y.Length &&
                Math.Abs(b.Start.OffsetFrom(a.Start).Cross(x)) <= length * _contact &&
                Math.Abs(b.End.OffsetFrom(a.Start).Cross(x)) <= length * _contact;
        }

        private bool ReadAnalyticParameter(CellGridPiece piece, Point2d p, out double fraction)
        {
            if (p.DistanceTo(piece.Start) <= _contact)
                fraction = 0;
            else if (p.DistanceTo(piece.End) <= _contact)
                fraction = 1;
            else
                fraction = piece.GetFraction(p);
            return fraction is >= 0 and <= 1;
        }

        private bool FindSpline(ProfileEdge a, ProfileEdge b)
        {
            var first = a.Spline;
            var second = b.Spline;
            var hits = first.IntersectCurve(second, _contact);
            var found = false;
            foreach (var hit in hits.Points)
            {
                if (!Fraction(a, hit.FirstParameter, hit.FirstPoint, out var ta) ||
                    !Fraction(b, hit.SecondParameter, hit.SecondPoint, out var tb))
                    continue;
                found = true;
                a.Cuts.Add(ta);
                b.Cuts.Add(tb);
            }
            foreach (var overlap in hits.LinearOverlaps.Concat(hits.CurvedOverlaps))
            {
                var (lo, hi) = (overlap.FirstParameters.Min, overlap.FirstParameters.Max);
                var (start, end) = (overlap.SecondStartParameter, overlap.SecondEndParameter);
                if (!Fraction(a, lo, first.Evaluate(lo), out var a0) || !Fraction(a, hi, first.Evaluate(hi), out var a1) ||
                    !Fraction(b, start, second.Evaluate(start), out var b0) || !Fraction(b, end, second.Evaluate(end), out var b1))
                    continue;
                AddOverlap(a, b, a0, a1, b0, b1);
                found = true;
            }
            return found;

            bool Fraction(ProfileEdge edge, double parameter, Point3d point, out double fraction)
            {
                if (edge.Analytic is { IsArc: true } arc)
                    return ReadAnalyticParameter(arc, new(point.X, point.Y), out fraction);
                fraction = parameter;
                return fraction is >= 0 and <= 1;
            }
        }

        private void AddOverlap(ProfileEdge a, ProfileEdge b, double a0, double a1, double b0, double b1)
        {
            var sameDirection = (a1 > a0) == (b1 > b0);
            a.Overlaps.Add((new(a0, a1), sameDirection));
            b.Overlaps.Add((new(b0, b1), sameDirection));
            _history?.ObserveOverlap(a, b, new(a0, a1), new(b0, b1), sameDirection);
            a.Cuts.AddRange([a0, a1]);
            b.Cuts.AddRange([b0, b1]);
        }

        internal sealed class ProfileEdge
        {
            private BSplineCurve? _spline;
            internal PlanarProfileSegment Segment { get; }
            internal CellGridPiece? Analytic { get; }
            internal Bounds2d Bounds { get; }
            internal List<double> Cuts { get; } = [];
            internal List<(ParameterInterval Range, bool OtherOnLeft)> Overlaps { get; } = [];
            internal List<ProfileOverlap>? HistoryOverlaps { get; set; }
            internal BSplineCurve Spline => _spline ??= ToSpline();

            internal ProfileEdge(PlanarProfileSegment segment)
            {
                Segment = segment;
                Analytic = segment switch
                {
                    ProfileLine line => new CellGridPiece(line.Start, line.End),
                    ProfileArc arc => CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
                    _ => null,
                };
                if (Analytic is { } analytic)
                {
                    Bounds = analytic.GetBounds();
                    return;
                }
                var bounds = Bounds2d.Empty;
                foreach (var control in segment.BuildSpans()[0])
                    bounds = bounds.Include(PlanarProfileSegment.Project(control));
                Bounds = bounds;
            }

            internal bool? GetOverlappingSide(double fraction)
            {
                bool? same = null;
                foreach (var (range, otherOnLeft) in Overlaps)
                {
                    if (!(range.Min < fraction && fraction < range.Max))
                        continue;
                    if (same.HasValue && same != otherOnLeft)
                        throw new NotSupportedException("Coincident planar boundaries have conflicting winding.");
                    same = otherOnLeft;
                }
                return same;
            }

            internal IEnumerable<(double Start, double End)> Intervals(double tolerance)
            {
                var start = 0d;
                var first = Segment.Start;
                var last = Segment.End;
                foreach (var cut in Cuts.Order())
                {
                    if (!(cut > start && cut < 1))
                        continue;
                    var p = Segment.Evaluate(cut);
                    if (p.DistanceTo(first) <= tolerance || p.DistanceTo(last) <= tolerance)
                        continue;
                    yield return (start, cut);
                    start = cut;
                    first = p;
                }
                yield return (start, 1);
            }

            internal PlanarProfileSegment Extract(double lo, double hi)
            {
                if (lo == 0 && hi == 1)
                    return Segment;
                if (Segment is ProfileLine line)
                    return new ProfileLine(line.Evaluate(lo), line.Evaluate(hi));
                if (Segment is ProfileArc arc)
                    return arc with { StartAngleRadians = arc.StartAngleRadians + lo * arc.SweepRadians,
                        SweepRadians = (hi - lo) * arc.SweepRadians };
                var piece = Spline.Extract(new(lo, hi));
                var controls = piece.ControlPoints.ToArray().Select(p => new Point2d(p.X, p.Y)).ToArray();
                if (Segment is ProfileConic)
                {
                    var weights = piece.Weights;
                    var middle = weights.IsEmpty ? 1 : weights[1] / Math.Sqrt(weights[0] * weights[2]);
                    return new ProfileConic(controls[0], controls[1], controls[2], middle);
                }
                return new ProfileBezier([.. controls]);
            }

            private BSplineCurve ToSpline()
            {
                var placed = PlanarProfilePlacement.Lift(Segment, Frame3d.Identity);
                return placed.Curve switch
                {
                    LineSegment3d line => line.ToBSplineCurve(),
                    Circle3d circle => new CircularArc3d(circle, placed.Interval.Min, placed.Interval.Max).ToBSplineCurve(),
                    BSplineCurve spline => spline,
                    _ => throw new NotSupportedException("The profile segment cannot be used in a spline intersection."),
                };
            }
        }

        internal readonly record struct ProfileOverlap(ProfileEdge Other, ParameterInterval Range, ParameterInterval OtherRange, bool SameDirection);
    }
}
