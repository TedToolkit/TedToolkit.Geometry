using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class PlaneSectionSearch
    {
        private const int TraceDegree = 3;
        private int LiftDegree => TraceDegree * (surface.DegreeU + surface.DegreeV);

        private sealed class SectionChain
        {
            public readonly List<double> Breaks = [0];
            public readonly List<Point3d> Uv = [];
            public readonly List<Point3d> Points = [];
            public readonly List<Point3d> PlaneUv = [];
            public readonly List<double> Weights = [];
            public double SurfaceBound;
            public double PlaneBound;
        }

        private readonly record struct SectionLift(Point3d[] Points, Point3d[] PlaneUv, double[] Weights,
            double SurfaceBound, double PlaneBound);

        private void AssembleCurves()
        {
            AssembleBoundarySegments();
            var claimed = new bool[_edges.Count];
            for (var i = 0; i < _edges.Count; i++)
            {
                var edge = _edges[i];
                var coincident = edge.Segment.Coincident;
                if (Degree(edge.Start, coincident) != 2)
                    Walk(i, edge.Start);
                else if (Degree(edge.End, coincident) != 2)
                    Walk(i, edge.End);
            }
            for (var i = 0; i < _edges.Count; i++)
                Walk(i, _edges[i].Start);

            _points.RemoveAll(point => _curves.Any(curve => IsOnCurve(point, curve)));

            int Degree(int node, bool coincident) => _adjacent[node].Count(index => _edges[index].Segment.Coincident == coincident);

            void Walk(int index, int start)
            {
                if (claimed[index])
                    return;
                var traversal = new List<(int Edge, int Start)>();
                var coincident = _edges[index].Segment.Coincident;
                var node = start;
                while (!claimed[index])
                {
                    claimed[index] = true;
                    var edge = _edges[index];
                    traversal.Add((index, node));
                    node = node != edge.Start ? edge.Start : edge.End;
                    if (node == start || Degree(node, coincident) != 2)
                        break;
                    index = _adjacent[node].FirstOrDefault(candidate => !claimed[candidate] &&
                        _edges[candidate].Segment.Coincident == coincident, -1);
                    if (index < 0)
                        break;
                }
                // Anchor a clipped loop outside the plane window when an
                // excluded node is available. Its trace seam cannot split a kept arc.
                var seam = node == start ? traversal.FindIndex(visit => !clip.Contains(_nodes[visit.Start].SecondParameters)) : -1;
                var chain = new SectionChain();
                for (var i = 0; i < traversal.Count; i++)
                {
                    var visit = traversal[(i + Math.Max(0, seam)) % traversal.Count];
                    var edge = _edges[visit.Edge];
                    FitSegment(chain, edge.Segment, visit.Start != edge.Start);
                }
                EmitClipped(chain, coincident);
            }
        }

        private void AssembleBoundarySegments()
        {
            if (_boundarySegments.Count == 0)
                return;
            // Neighbors can subdivide a shared zero edge to different depths. Align their spans
            // before walking the graph so the same section cannot be followed back as a loop.
            var byU = _nodes.Select(point => point.FirstParameters).ToLookup(uv => uv.X, uv => uv.Y);
            var byV = _nodes.Select(point => point.FirstParameters).ToLookup(uv => uv.Y, uv => uv.X);
            foreach (var ((alongU, across), segments) in _boundarySegments)
            {
                var cuts = (alongU ? byV : byU)[across]
                    .Concat(segments.SelectMany(segment => new[] { segment.Range.Min, segment.Range.Max }))
                    .Distinct().Order().ToArray();
                var ordered = segments.OrderBy(segment => segment.Range.Min).ToArray();
                SectionBoundary? ordinary = null;
                SectionBoundary? coincident = null;
                var next = 0;
                for (var i = 1; i < cuts.Length; i++)
                {
                    var range = new ParameterInterval(cuts[i - 1], cuts[i]);
                    while (next < ordered.Length && ordered[next].Range.Min <= range.Min)
                    {
                        var item = ordered[next++];
                        ref var longest = ref (item.Coincident ? ref coincident : ref ordinary);
                        if (longest is null || item.Range.Max > longest.Value.Range.Max)
                            longest = item;
                    }
                    if ((Covers(coincident, range) ? coincident : ordinary) is not { } segment ||
                        segment.Range.Max < range.Max)
                        continue;
                    AddSegment(segment.Cell, t => alongU ? new(range.Evaluate(t), across) : new(across, range.Evaluate(t)),
                        segment.Coincident);
                }
            }

            static bool Covers(SectionBoundary? candidate, ParameterInterval range) =>
                candidate is { } segment && segment.Range.Max >= range.Max;
        }

        private bool IsOnCurve(SurfaceIntersectionSample sample, SplinePlaneIntersectionCurve curve)
        {
            var uv = sample.FirstParameters;
            var spatial = sample.Point;
            var atlas = curve.SurfaceParameters;
            var start = spatial.OffsetFrom(curve.Curve.ControlPoints[0]).Length;
            var end = spatial.OffsetFrom(curve.Curve.ControlPoints[^1]).Length;
            // The two copies of a periodic seam can have distinct UV
            // endpoints for the same spatial contact.
            var roundoff = Math.Min(tolerance / 4, 64 * DropRoundoff * Math.Max(scale, spatial.MaximumMagnitude));
            var atStart = start <= roundoff || start <= tolerance / 4 && SameUv(uv, ToUv(atlas.Evaluate(atlas.DomainStart)));
            var atEnd = end <= roundoff || end <= tolerance / 4 && SameUv(uv, ToUv(atlas.Evaluate(atlas.DomainEnd)));
            if (atStart || atEnd)
                return true;
            var target = new Point3d(uv.X, uv.Y, 0);
            var slack = Math.Max(UTolerance, VTolerance) * 8;
            return atlas.SolvePoint(target, new(SingleResult: true)).Any(solution => solution.Distance <= slack &&
                curve.Curve.Evaluate(solution.Parameters.Min).OffsetFrom(spatial).Length <= tolerance / 4);
        }

        private void FitSegment(SectionChain chain, SectionSegment segment, bool reverse)
        {
            var startTime = chain.Breaks[^1];
            var cell = segment.Cell;
            Fit(0, 1, 0);

            Point2d Read(double t) => segment.Read(reverse ? 1 - t : t);

            void Fit(double from, double to, int depth)
            {
                var a = chain.Uv.Count == 0 ? Read(from) : new(chain.Uv[^1].X, chain.Uv[^1].Y);
                var b = cell.Bounds.Clamp(Read(to));
                var length = to - from;
                var (c, d) = SurfaceIntersections.InterpolateCubicControls(a, b, Read(from + length / 3), Read(from + 2 * length / 3));
                Point2d[] uv = [a, cell.Bounds.Clamp(c), cell.Bounds.Clamp(d), b];
                if (InCell(a) && ComposeLift(chain, cell, uv) is { } lift &&
                    Math.Max(chain.PlaneBound, lift.PlaneBound) + Math.Max(chain.SurfaceBound, lift.SurfaceBound) <= tolerance &&
                    FollowsSection(uv, from, length))
                {
                    var skip = chain.Uv.Count == 0 ? 0 : 1;
                    foreach (var point in uv.AsSpan(skip))
                        chain.Uv.Add(new(point.X, point.Y, 0));
                    chain.Points.AddRange(lift.Points.AsSpan(skip));
                    chain.PlaneUv.AddRange(lift.PlaneUv.AsSpan(skip));
                    chain.Weights.AddRange(lift.Weights.AsSpan(skip));
                    chain.Breaks.Add(startTime + to);
                    chain.SurfaceBound = Math.Max(chain.SurfaceBound, lift.SurfaceBound);
                    chain.PlaneBound = Math.Max(chain.PlaneBound, lift.PlaneBound);
                    return;
                }
                var mid = from + length / 2;
                if (depth == 24 || !(startTime + from < startTime + mid && startTime + mid < startTime + to))
                    throw new ArithmeticException("The spline section could not be certified within tolerance.");
                Fit(from, mid, depth + 1);
                Fit(mid, to, depth + 1);
            }

            bool InCell(Point2d uv) => SameUv(cell.Bounds.Clamp(uv), uv);

            bool FollowsSection(Point2d[] uv, double from, double length)
            {
                for (var sample = 1; sample <= 3; sample++)
                {
                    var t = sample * .25;
                    var ab = InterpolateUv(uv[0], uv[1], t);
                    var bc = InterpolateUv(uv[1], uv[2], t);
                    var cd = InterpolateUv(uv[2], uv[3], t);
                    var fit = InterpolateUv(InterpolateUv(ab, bc, t), InterpolateUv(bc, cd, t), t);
                    if (Evaluate(cell, fit).OffsetFrom(Evaluate(cell, Read(from + length * t))).Length > tolerance / 4)
                        return false;
                }
                return true;
            }
        }

        private SectionLift? ComposeLift(SectionChain chain, PlaneCell cell, Point2d[] uv)
        {
            var controls = cell.LiftControls ??= ExtractSectionControls(surface, cell.Bounds, cell.SpanU, cell.SpanV, plane.Origin, scale);
            var lift = ComposeSectionControls(controls, uv, cell.Bounds, surface.DegreeU, surface.DegreeV);
            var spatial = new Point3d[lift.Length];
            var planeUv = new Point3d[lift.Length];
            var sw = new double[lift.Length];
            var share = chain.Weights.Count != 0;
            var factor = share ? chain.Weights[^1] / Midpoint(lift[0].Weight) : 1;
            var floor = double.PositiveInfinity;
            var weightError = 0d;
            var positionError = 0d;
            var planeError = 0d;
            var radius = 0d;
            for (var k = 0; k < lift.Length; k++)
            {
                var item = lift[k];
                var w = item.Weight * factor;
                if (!(w.Low > 0))
                    return null;
                var x = item.X / item.Weight * scale;
                var y = item.Y / item.Weight * scale;
                var z = item.Z / item.Weight * scale;
                var shared = k == 0 && share;
                var point = shared ? chain.Points[^1] :
                    new(plane.Origin.X + Midpoint(x), plane.Origin.Y + Midpoint(y), plane.Origin.Z + Midpoint(z));
                if (!point.IsFinite)
                    return null;
                var projection = shared ? new Point2d(chain.PlaneUv[^1].X, chain.PlaneUv[^1].Y) :
                    SurfaceIntersections.ProjectToPlane(plane, point);
                spatial[k] = point;
                planeUv[k] = new(projection.X, projection.Y, 0);
                sw[k] = shared ? chain.Weights[^1] : Midpoint(w);
                floor = Math.Min(floor, w.Low);
                weightError = Math.Max(weightError, (w - sw[k]).Magnitude);
                var px = (Interval)point.X - plane.Origin.X;
                var py = (Interval)point.Y - plane.Origin.Y;
                var pz = (Interval)point.Z - plane.Origin.Z;
                positionError = Math.Max(positionError, SurfaceIntersections.Magnitude(x - px, y - py, z - pz));
                radius = Math.Max(radius, SurfaceIntersections.Magnitude(px, py, pz));
                planeError = Math.Max(planeError, SurfaceIntersections.BoundPlaneLift(plane, projection, point));
            }
            // Positive weights bound the effect of rounded Cartesian controls
            // and the change in their convex coefficients independently.
            var surfaceError = ((Interval)positionError + (Interval)radius * 2 * weightError / floor).High;
            return new(spatial, planeUv, sw, surfaceError, planeError);

            static double Midpoint(Interval range) => range.Low + (range.High - range.Low) / 2;
        }

        private void EmitClipped(SectionChain chain, bool coincident)
        {
            var knots = SurfaceIntersections.ClampedKnots(chain.Breaks, LiftDegree);
            var weights = chain.Weights.ToArray();
            var curve = new BSplineCurve(LiftDegree, chain.Points.ToArray(), knots, weights);
            var planar = new BSplineCurve(LiftDegree, chain.PlaneUv.ToArray(), knots, weights);
            var uv = new BSplineCurve(TraceDegree, chain.Uv.ToArray(), SurfaceIntersections.ClampedKnots(chain.Breaks, TraceDegree));
            var roundoff = 64 * DropRoundoff * Math.Max(1, clip.MaximumMagnitude);
            var cuts = new SortedSet<double> { planar.DomainStart, planar.DomainEnd };
            AddCuts(new(new(clip.U.Min, 0, 0), new(1, 0, 0)));
            AddCuts(new(new(clip.U.Max, 0, 0), new(1, 0, 0)));
            AddCuts(new(new(0, clip.V.Min, 0), new(0, 1, 0)));
            AddCuts(new(new(0, clip.V.Max, 0), new(0, 1, 0)));
            var sites = cuts.ToArray();
            var kept = new List<ParameterInterval>();
            var contacts = new List<double>();
            var spatialResolution = Math.Min(tolerance / 8, 64 * DropRoundoff * scale);
            double? first = null;
            var before = false;
            for (var i = 0; i < sites.Length; i++)
            {
                var t = sites[i];
                var after = i + 1 < sites.Length && Inside(t + (sites[i + 1] - t) / 2);
                if (after)
                    first ??= t;
                else if (first is { } start)
                {
                    var range = new ParameterInterval(start, t);
                    var piece = curve.Extract(range);
                    if (piece.GetEdgeControlBounds(range).Size.Length <= spatialResolution)
                        contacts.Add(range.Midpoint);
                    else
                    {
                        kept.Add(range);
                        _curves.Add(new(piece, uv.Extract(range), planar.Extract(range), chain.SurfaceBound, chain.PlaneBound, coincident));
                    }
                    first = null;
                }
                else if (!before && Inside(t))
                    contacts.Add(t);
                before = after;
            }
            foreach (var contact in contacts)
                if (!kept.Any(range => ContinuesToKeptArc(contact, range)))
                    AddPoint(ToUv(uv.Evaluate(contact)), curve.Evaluate(contact));

            bool ContinuesToKeptArc(double at, ParameterInterval range)
            {
                var limit = range.Clamp(at);
                // A roundoff fragment on this chain can precede a clipped
                // endpoint by a tiny interval of the fitted trace.
                if (limit == at)
                    return true;
                var gap = new ParameterInterval(Math.Min(limit, at), Math.Max(limit, at));
                return curve.Extract(gap).GetEdgeControlBounds(gap).Size.Length <= tolerance / 8;
            }

            bool Inside(double t)
            {
                var point = planar.Evaluate(t);
                return SurfaceIntersections.SectionContains(clip.U, point.X) && SurfaceIntersections.SectionContains(clip.V, point.Y);
            }

            void AddCuts(Plane3d boundary)
            {
                foreach (var hit in planar.IntersectPlane(boundary, coplanarTolerance: roundoff))
                {
                    cuts.Add(hit.Parameters.Min);
                    cuts.Add(hit.Parameters.Max);
                }
            }
        }

        private static Point2d ToUv(Point3d point) => new(point.X, point.Y);
    }
}
