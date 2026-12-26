using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private const double ParameterRoundoff = 1e-8;
        private readonly List<SplineSectionDraft> _segments = [];
        private readonly List<SectionUvPair> _contactCandidates = [];
        private List<WorkingBoundaryHit>? _naturalBoundaryHits;
        private int _visitedPairs;

        private void IntersectDistinctCharts(CancellationToken cancellationToken)
        {
            var patchesA = MakePatches(first, firstDomain, cancellationToken);
            var patchesB = MakePatches(second, secondDomain, cancellationToken);
            foreach (var a in patchesA)
            foreach (var b in patchesB)
                Search(a, b, 0, cancellationToken);
            AssembleDistinctSections(cancellationToken: cancellationToken);
            foreach (var point in _contactCandidates)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!_segments.Any(segment => SameSite(segment.Start, point) || SameSite(segment.End, point)))
                    AddContact(point);
            }
        }

        private static BezierSectionPatch[] MakePatches(BSplineSurface surface, Bounds2d domain,
            CancellationToken cancellationToken = default)
        {
            var patches = new List<BezierSectionPatch>();
            foreach (var u in SplitAtKnots(surface.KnotsU, domain.U))
            foreach (var v in SplitAtKnots(surface.KnotsV, domain.V))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var bounds = new Bounds2d(u, v);
                patches.Add(new(surface.Extract(bounds).Reparameterize(UnitSquare), bounds,
                    surface.ReadIntersectionControlProof(bounds)));
            }
            return patches.ToArray();
        }

        private void Search(BezierSectionPatch a, BezierSectionPatch b, int depth, CancellationToken cancellationToken = default)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++_visitedPairs > 100_000)
                throw new ArithmeticException("The spline intersection patch search did not converge.");
            var extent = Math.Max(a.Hull.Size.Length, b.Hull.Size.Length);
            var world = Math.Max(a.Hull.MaximumMagnitude, b.Hull.MaximumMagnitude);
            var roundoff = Math.Min(tolerance / 128, Math.Max(32 * (Math.BitIncrement(1) - 1) * world, extent * 1e-14));
            if (!a.Hull.Expand(roundoff).TryIntersect(b.Hull, out _) || HullsSeparated(a, b, roundoff))
                return;

            var ranges = ReadDerivativeRanges(a, b);
            var frame = RegularSlice.Create(ranges);
            if (frame is { } slice && TraceCell(a, b, slice, roundoff, cancellationToken))
                return;
            if (depth == 0 && frame is null)
                _stationarySeedPairs.Add(new(a.Domain, b.Domain));
            if (depth >= 72 || extent <= roundoff * 4)
                throw new ArithmeticException("A singular spline intersection cell cannot be resolved.");

            var axis = 0;
            for (var i = 1; i < ranges.Length; i++)
                if (ranges[i].Size > ranges[axis].Size)
                    axis = i;
            if (axis < 2)
            {
                var (left, right) = a.Split(axis == 0);
                Search(left, b, depth + 1, cancellationToken);
                Search(right, b, depth + 1, cancellationToken);
            }
            else
            {
                var (left, right) = b.Split(axis == 2);
                Search(a, left, depth + 1, cancellationToken);
                Search(a, right, depth + 1, cancellationToken);
            }
        }

        private static bool HullsSeparated(BezierSectionPatch a, BezierSectionPatch b, double roundoff)
        {
            var x = a.Surface.EvaluateWithDerivatives(.5, .5);
            var y = b.Surface.EvaluateWithDerivatives(.5, .5);
            return Separates(y.Point.OffsetFrom(x.Point)) ||
                Separates(x.DerivativeU.Cross(x.DerivativeV)) || Separates(y.DerivativeU.Cross(y.DerivativeV));

            bool Separates(Vector3d vector)
            {
                if (!vector.TryNormalizeDirection(out var axis))
                    return false;
                var xa = a.ControlProof.Project(x.Point, axis);
                var xb = b.ControlProof.Project(x.Point, axis);
                return xa is { } projectedA && xb is { } projectedB &&
                    (projectedA.Max + roundoff < projectedB.Min || projectedB.Max + roundoff < projectedA.Min);
            }
        }

        private IntervalVector[] ReadDerivativeRanges(BezierSectionPatch a, BezierSectionPatch b) =>
        [
            ReadDerivative(a, true), ReadDerivative(a, false),
            ReadDerivative(b, true).Negated(), ReadDerivative(b, false).Negated(),
        ];

        private IntervalVector ReadDerivative(BezierSectionPatch patch, bool alongU) =>
            new(patch.ControlProof.DerivativeRange(new(1, 0, 0), alongU),
                patch.ControlProof.DerivativeRange(new(0, 1, 0), alongU),
                patch.ControlProof.DerivativeRange(new(0, 0, 1), alongU));

        private bool TraceCell(BezierSectionPatch a, BezierSectionPatch b, RegularSlice slice, double roundoff,
            CancellationToken cancellationToken)
        {
            return TraceBoundaryIntervals(a, b, slice.Free, Solve, roundoff, cancellationToken);

            BoundSectionStatus Solve(double station, SectionUvPair guess, out SectionUvPair site) =>
                TrySolve(a.Surface, b.Surface, slice, station, guess, roundoff, out site)
                    ? BoundSectionStatus.Inside : BoundSectionStatus.Outside;
        }

        private delegate BoundSectionStatus BoundSectionSolve(double station, SectionUvPair guess, out SectionUvPair location);
        private enum BoundSectionStatus { Inside, Outside, Unresolved }

        private bool TraceBoundaryIntervals(BezierSectionPatch a, BezierSectionPatch b, int free, BoundSectionSolve solve,
            double roundoff, CancellationToken cancellationToken, List<SectionUvPair>? boundary = null)
        {
            var sites = boundary ?? [];
            var collect = boundary is null && _naturalBoundaryHits is not null;
            var firstEdges = collect ? WorkingEdgeMask(a.Domain, firstDomain) : 0;
            var secondEdges = collect ? WorkingEdgeMask(b.Domain, secondDomain) : 0;
            var boundaryPoints = (firstEdges | secondEdges) != 0 ? new List<WorkingBoundaryHit>() : null;
            if (boundary is null)
            {
                try
                {
                    ReadSectionEdges(a.Surface, b.Surface, true, roundoff, sites, cancellationToken, boundaryPoints, firstEdges);
                    ReadSectionEdges(b.Surface, a.Surface, false, roundoff, sites, cancellationToken, boundaryPoints, secondEdges);
                }
                catch (ArithmeticException)
                {
                    return false;
                }
            }
            sites.Sort((left, right) => At(left, free).CompareTo(At(right, free)));
            var unique = new List<SectionUvPair>();
            foreach (var item in sites)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (solve(At(item, free), item, out var refined) != BoundSectionStatus.Inside)
                    return false;
                if (unique.Count == 0 || !SameLocalSite(unique[^1], refined))
                    unique.Add(refined);
            }

            var found = new List<(SectionUvPair Start, SectionUvPair End, SectionUvPair Mid)>();
            for (var i = 1; i < unique.Count; i++)
            {
                var start = unique[i - 1];
                var end = unique[i];
                var from = At(start, free);
                var to = At(end, free);
                if (!(from < to))
                    continue;
                var guess = Interpolate(start, end, .5);
                var status = solve(At(guess, free), guess, out var mid);
                if (status == BoundSectionStatus.Unresolved)
                    return false;
                if (status == BoundSectionStatus.Inside)
                    found.Add((start, end, mid));
            }

            foreach (var (start, end, mid) in found)
            {
                var firstSite = ToInput(start);
                var lastSite = ToInput(end);
                var middleSite = ToInput(mid);
                if (_segments.Any(segment => SameSite(segment.Middle, middleSite) &&
                    (SameSite(segment.Start, firstSite) && SameSite(segment.End, lastSite) ||
                     SameSite(segment.Start, lastSite) && SameSite(segment.End, firstSite))))
                    continue;

                var range = new ParameterInterval(At(start, free), At(end, free));
                var startPoint = a.Surface.Evaluate(start.First.X, start.First.Y);
                var endPoint = a.Surface.Evaluate(end.First.X, end.First.Y);
                _segments.Add(new(firstSite, middleSite, lastSite, startPoint, endPoint, range, fraction =>
                {
                    if (fraction == 0)
                        return firstSite;
                    if (fraction == 1)
                        return lastSite;
                    var guess = Interpolate(start, end, fraction);
                    if (solve(range.Evaluate(fraction), guess, out var place) != BoundSectionStatus.Inside)
                    {
                        var uv = UnitSquare.Clamp(guess.First);
                        throw new SplineTraceContinuationException(a.Surface.Evaluate(uv.X, uv.Y));
                    }
                    return ToInput(place);
                }));
            }
            foreach (var site in unique)
                _contactCandidates.Add(ToInput(site));
            if (boundaryPoints is not null && _naturalBoundaryHits is { } natural)
                foreach (var hit in boundaryPoints)
                {
                    var site = ToInput(hit.Site);
                    if (!natural.Any(prior => prior.Edge == hit.Edge && SameSite(prior.Site, site)))
                        natural.Add(new(site, hit.Edge));
                }
            return true;

            SectionUvPair ToInput(SectionUvPair site) => new(a.ToInput(site.First), b.ToInput(site.Second));
        }

        private static void ReadSectionEdges(BSplineSurface owner, BSplineSurface other, bool firstOwns, double roundoff,
            List<SectionUvPair> sites, CancellationToken cancellationToken, List<WorkingBoundaryHit>? boundaryPoints = null,
            int workingEdges = 0)
        {
            foreach (var edge in ReadWorkingEdges(owner, UnitSquare))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var contacts = other.FindCurveContacts(edge.Curve, roundoff, null, null, includePoints: true, cancellationToken);
                foreach (var hit in contacts.Points)
                {
                    var site = edge.WithOther(hit.CurveParameter, hit.SurfaceParameters, firstOwns);
                    sites.Add(site);
                    if (boundaryPoints is not null && workingEdges != 0)
                    {
                        var side = (edge.Value == 0 ? 0 : 2) + (edge.FixedU ? 0 : 1);
                        if ((workingEdges & (1 << side)) != 0)
                            boundaryPoints.Add(new(site, (firstOwns ? 0 : 4) + side));
                    }
                }
                foreach (var overlap in contacts.Overlaps)
                {
                    var interval = overlap.CurveParameters;
                    sites.Add(edge.WithOther(interval.Min, overlap.Trace.EvaluateUv(interval.Min), firstOwns));
                    sites.Add(edge.WithOther(interval.Max, overlap.Trace.EvaluateUv(interval.Max, SplineKnotSide.Left), firstOwns));
                }
            }
        }

        private static int WorkingEdgeMask(Bounds2d tile, Bounds2d working)
        {
            var mask = 0;
            if (tile.U.Min == working.U.Min)
                mask |= 1;
            if (tile.V.Min == working.V.Min)
                mask |= 2;
            if (tile.U.Max == working.U.Max)
                mask |= 4;
            if (tile.V.Max == working.V.Max)
                mask |= 8;
            return mask;
        }

        private void AssembleDistinctSections(Func<Point3d, bool>? splits = null, SplineSectionKind kind = SplineSectionKind.Crossing,
            bool requireCollinear = false, CancellationToken cancellationToken = default)
        {
            var nodes = new List<SplineSectionNode>();
            var endpoints = new (int Start, int End)[_segments.Count];
            for (var i = 0; i < endpoints.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var segment = _segments[i];
                var a = FindNode(segment.Start, segment.StartPoint);
                var b = FindNode(segment.End, segment.EndPoint);
                endpoints[i] = (a, b);
                nodes[a].Edges.Add(i);
                nodes[b].Edges.Add(i);
            }
            var visited = new bool[_segments.Count];
            for (var i = 0; i < endpoints.Length; i++)
            {
                if (!CanJoin(endpoints[i].Start))
                    Walk(i, endpoints[i].Start);
                else if (!CanJoin(endpoints[i].End))
                    Walk(i, endpoints[i].End);
            }
            for (var i = 0; i < endpoints.Length; i++)
                Walk(i, endpoints[i].Start);

            bool CanJoin(int index)
            {
                var node = nodes[index];
                return node.Edges.Count == 2 && splits?.Invoke(node.Point) != true &&
                    (!requireCollinear || IsStraightContinuation(index, node));
            }

            bool IsStraightContinuation(int index, SplineSectionNode node)
            {
                return Direction(node.Edges[0]).TryNormalizeDirection(out var a) &&
                    Direction(node.Edges[1]).TryNormalizeDirection(out var b) &&
                    a.Dot(b) < 0 && a.Cross(b).Length <= AngularRoundoff;

                Vector3d Direction(int edge)
                {
                    var (start, end) = endpoints[edge];
                    return nodes[start == index ? end : start].Point.OffsetFrom(node.Point);
                }
            }

            int FindNode(SectionUvPair site, Point3d point)
            {
                for (var index = 0; index < nodes.Count; index++)
                    if (SameSite(site, nodes[index].Site) && nodes[index].Point.OffsetFrom(point).Length <= tolerance / 64)
                        return index;
                nodes.Add(new(site, point, []));
                return nodes.Count - 1;
            }

            void Walk(int index, int start)
            {
                if (visited[index])
                    return;
                var chain = new List<(int Edge, int From, int To)>();
                var node = start;
                do
                {
                    visited[index] = true;
                    var edge = endpoints[index];
                    var next = edge.Start == node ? edge.End : edge.Start;
                    chain.Add((index, node, next));
                    node = next;
                    if (node == start || !CanJoin(node))
                        break;
                    index = nodes[node].Edges.FirstOrDefault(part => !visited[part], -1);
                } while (index >= 0);

                if ((chain.Count > 1 || preferRegularRuledSections) && chain.All(part => _segments[part.Edge].RegularClock is not null) &&
                    TryFitRegularChain())
                    return;
                var fit = new SectionTraceFit(_origin, tolerance);
                foreach (var (part, from, to) in chain)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var segment = _segments[part];
                    var reversed = endpoints[part].Start != from;
                    FitSpan(fit, segment.Range, f => f == 0 ? nodes[from].Site : f == 1 ?
                        nodes[to].Site : segment.Read(reversed ? 1 - f : f));
                }
                AddFit(fit, kind);

                bool TryFitRegularChain()
                {
                    try
                    {
                        var regular = new SectionTraceFit(_origin, tolerance / 8);
                        foreach (var (part, from, to) in chain)
                        {
                            cancellationToken.ThrowIfCancellationRequested();
                            var segment = _segments[part];
                            var clock = segment.RegularClock!.Value;
                            var reversed = endpoints[part].Start != from;
                            FitSpan(regular, segment.Range, f => f == 0 ? nodes[from].Site : f == 1 ?
                                nodes[to].Site : clock.Read(reversed ? 1 - f : f), Rate, clock.Duration);

                            (Vector2d, Vector2d) Rate(double fraction)
                            {
                                var (one, two) = clock.Rate(reversed ? 1 - fraction : fraction);
                                return reversed ? (new(-one.X, -one.Y), new(-two.X, -two.Y)) : (one, two);
                            }
                        }
                        if (!TryCompactRegularSection(regular.Build(), out var curve) ||
                            !ClearsRegularity(curve.Curve) ||
                            !ClearsRegularity(curve.First, first, firstDomain) ||
                            !ClearsRegularity(curve.Second, second, secondDomain))
                            return false;
                        _curves.Add(new(curve.Curve, curve.First, curve.Second, curve.FirstBound, curve.SecondBound, kind));
                        return true;
                    }
                    catch (Exception error) when (error is ArithmeticException or ArgumentException)
                    {
                        return false;
                    }
                }
            }

            static bool ClearsRegularity(BSplineCurve curve, BSplineSurface? support = null, Bounds2d domain = default)
            {
                if (curve.FindFirstKnotContinuityIssue() is not null || curve.FindFirstLowSpeed() is not null)
                    return false;
                if (support is null)
                    return curve.FindSmallCurvatureRadius() is null;

                return ReadSectionTrimMetric(curve, support, domain) is { } metric &&
                    metric.FindSmallCurvatureRadius() is null;
            }
        }

        private sealed record SplineSectionDraft(SectionUvPair Start, SectionUvPair Middle, SectionUvPair End,
            Point3d StartPoint, Point3d EndPoint, ParameterInterval Range, Func<double, SectionUvPair> Read,
            bool IsTangent = false, SectionUvPair[]? Samples = null, RegularRuledClock? RegularClock = null);

        private sealed record SplineSectionNode(SectionUvPair Site, Point3d Point, List<int> Edges);

        private static bool TrySolve(BSplineSurface a, BSplineSurface b, RegularSlice slice, double at,
            SectionUvPair seed, double roundoff, out SectionUvPair result)
        {
            var site = With(seed, slice.Free, at);
            Span<Vector3d> columns = stackalloc Vector3d[4];
            for (var step = 0; step < 128; step++)
            {
                var left = a.EvaluateWithDerivatives(site.First.X, site.First.Y);
                var right = b.EvaluateWithDerivatives(site.Second.X, site.Second.Y);
                var residual = left.Point.OffsetFrom(right.Point);
                if (residual.Length <= roundoff)
                {
                    result = site;
                    return true;
                }
                columns[0] = left.DerivativeU;
                columns[1] = left.DerivativeV;
                columns[2] = right.DerivativeU.Scale(-1);
                columns[3] = right.DerivativeV.Scale(-1);
                var moved = site;
                if (step < 12 && SliceInverse.TryCreate(columns[slice.I], columns[slice.J], columns[slice.K], out var approximate))
                    moved = Step(site, approximate, residual);
                if (moved == site || step >= 12)
                    moved = Step(site, slice.Inverse, residual);
                if (moved == site)
                    break;
                site = moved;
            }
            result = site;
            return false;

            SectionUvPair Step(SectionUvPair start, SliceInverse inverse, Vector3d residual)
            {
                start = With(start, slice.I, Math.Clamp(At(start, slice.I) - inverse.A.Dot(residual), 0, 1));
                start = With(start, slice.J, Math.Clamp(At(start, slice.J) - inverse.B.Dot(residual), 0, 1));
                return With(start, slice.K, Math.Clamp(At(start, slice.K) - inverse.C.Dot(residual), 0, 1));
            }
        }

        private bool SameSite(SectionUvPair a, SectionUvPair b) =>
            Math.Abs(a.First.X - b.First.X) <= ParameterRoundoff * firstDomain.Width &&
            Math.Abs(a.First.Y - b.First.Y) <= ParameterRoundoff * firstDomain.Height &&
            Math.Abs(a.Second.X - b.Second.X) <= ParameterRoundoff * secondDomain.Width &&
            Math.Abs(a.Second.Y - b.Second.Y) <= ParameterRoundoff * secondDomain.Height;

        private static bool SameLocalSite(SectionUvPair a, SectionUvPair b) =>
            Math.Abs(a.First.X - b.First.X) <= ParameterRoundoff && Math.Abs(a.First.Y - b.First.Y) <= ParameterRoundoff &&
            Math.Abs(a.Second.X - b.Second.X) <= ParameterRoundoff && Math.Abs(a.Second.Y - b.Second.Y) <= ParameterRoundoff;

        private static double At(SectionUvPair uv, int index) => index switch
        {
            0 => uv.First.X,
            1 => uv.First.Y,
            2 => uv.Second.X,
            _ => uv.Second.Y,
        };

        private static SectionUvPair With(SectionUvPair uv, int index, double value) => index switch
        {
            0 => uv with { First = new(value, uv.First.Y) },
            1 => uv with { First = new(uv.First.X, value) },
            2 => uv with { Second = new(value, uv.Second.Y) },
            _ => uv with { Second = new(uv.Second.X, value) },
        };

        private static SectionUvPair Interpolate(SectionUvPair a, SectionUvPair b, double t) =>
            new(Point(a.First, b.First, t), Point(a.Second, b.Second, t));

        private static Point2d Point(Point2d a, Point2d b, double t) =>
            new(Math.FusedMultiplyAdd(t, b.X - a.X, a.X), Math.FusedMultiplyAdd(t, b.Y - a.Y, a.Y));

        private sealed class BezierSectionPatch(BSplineSurface surface, Bounds2d domain,
            SplineIntersectionControlProof? controlProof = null)
        {
            public BSplineSurface Surface { get; } = surface;
            public SplineIntersectionControlProof ControlProof { get; } =
                controlProof ?? surface.ReadIntersectionControlProof(surface.ActiveSurfaceBounds);
            public Bounds3d Hull => ControlProof.Hull;
            public Bounds2d Domain => domain;
            public SplineIntersectionBezierPiece Piece => new(Surface, false, false, ControlProof);

            public Point2d ToInput(Point2d uv) => new(domain.U.Evaluate(uv.X), domain.V.Evaluate(uv.Y));

            public BezierSectionPatch Restrict(Bounds2d local) =>
                new(Surface.Extract(local).Reparameterize(UnitSquare),
                    new(domain.U.Evaluate(local.Min.X), domain.V.Evaluate(local.Min.Y),
                        domain.U.Evaluate(local.Max.X), domain.V.Evaluate(local.Max.Y)), ControlProof.Restrict(UnitSquare, local));

            public (BezierSectionPatch First, BezierSectionPatch Second) Split(bool alongU)
            {
                var (left, right) = alongU ? Surface.SplitU(.5) : Surface.SplitV(.5);
                var range = alongU ? domain.U : domain.V;
                var u = new ParameterInterval(range.Min, range.Midpoint);
                var v = new ParameterInterval(range.Midpoint, range.Max);
                if (!(u.Length > 0 && v.Length > 0))
                    throw new ArithmeticException("The spline intersection cell cannot be subdivided.");
                return (new(left.Reparameterize(UnitSquare), alongU ? domain.WithU(u) : domain.WithV(u),
                        ControlProof.Restrict(UnitSquare, left.ActiveSurfaceBounds)),
                    new(right.Reparameterize(UnitSquare), alongU ? domain.WithU(v) : domain.WithV(v),
                        ControlProof.Restrict(UnitSquare, right.ActiveSurfaceBounds)));
            }
        }

        private readonly record struct IntervalVector(Interval X, Interval Y, Interval Z)
        {
            public Vector3d Midpoint => new(Middle(X), Middle(Y), Middle(Z));
            public double Size => double.Hypot(double.Hypot(X.Magnitude, Y.Magnitude), Z.Magnitude);
            public IntervalVector Negated() => new(new(-X.High, -X.Low), new(-Y.High, -Y.Low), new(-Z.High, -Z.Low));
            public Interval Dot(Vector3d row) => X * row.X + Y * row.Y + Z * row.Z;
            private static double Middle(Interval range) => range.Low + (range.High - range.Low) / 2;
        }

        private readonly record struct SliceInverse(Vector3d A, Vector3d B, Vector3d C)
        {
            public static bool TryCreate(Vector3d a, Vector3d b, Vector3d c, out SliceInverse inverse)
            {
                var row = b.Cross(c);
                var determinant = a.Dot(row);
                if (!(Math.Abs(determinant) > 64 * AngularRoundoff * a.Length * b.Length * c.Length))
                {
                    inverse = default;
                    return false;
                }
                inverse = new(row.Divide(determinant), c.Cross(a).Divide(determinant), a.Cross(b).Divide(determinant));
                return true;
            }
        }

        private readonly record struct RegularSlice(int Free, int I, int J, int K, SliceInverse Inverse)
        {
            public static RegularSlice? Create(IntervalVector[] derivatives)
            {
                // A fixed inverse with ||I - M J|| below one proves that each
                // slice in the free coordinate has at most one contact.
                var best = .8;
                RegularSlice? slice = null;
                for (var free = 0; free < 4; free++)
                {
                    var i = free == 0 ? 1 : 0;
                    var j = free <= 1 ? 2 : 1;
                    var k = free == 3 ? 2 : 3;
                    var a = derivatives[i];
                    var b = derivatives[j];
                    var c = derivatives[k];
                    if (!SliceInverse.TryCreate(a.Midpoint, b.Midpoint, c.Midpoint, out var inverse))
                        continue;
                    var bound = Math.Max((a.Dot(inverse.A) - 1).Magnitude + b.Dot(inverse.A).Magnitude + c.Dot(inverse.A).Magnitude,
                        Math.Max(a.Dot(inverse.B).Magnitude + (b.Dot(inverse.B) - 1).Magnitude + c.Dot(inverse.B).Magnitude,
                            a.Dot(inverse.C).Magnitude + b.Dot(inverse.C).Magnitude + (c.Dot(inverse.C) - 1).Magnitude));
                    if (bound >= best)
                        continue;
                    best = bound;
                    slice = new(free, i, j, k, inverse);
                }
                return slice;
            }
        }
    }
}
