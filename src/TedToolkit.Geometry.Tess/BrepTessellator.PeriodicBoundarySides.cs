using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool TryRecoverApexConeSeam(BrepFace support, BrepFaceId face, BrepLoopId loop,
            PeriodicFaceChart periodic, List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans,
            HashSet<EdgeSpan> collisions, IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates,
            out ChartTriangle[] triangles, out bool reduced)
        {
            triangles = [];
            reduced = false;
            if ((periodic.UPeriod > 0) == (periodic.VPeriod > 0))
                return false;
            var poles = new SurfaceChartPoles(support.Surface, periodic, SurfaceChartPoles.BoundaryTolerance(body, support),
                allowRoundoff: true);
            if (!TryGetApexConeBoundary(support.Surface, loop, periodic, points, vertices, rings[0], spans[0],
                    collisions, poles, out var weldedRing))
                return false;

            // Like the native Display grid, seed the full chart with the sampled seams held.
            // The UV proof keeps both copies of the pole; the spatial proof reduces that authored side.
            return TryCommitPeriodicGrid(support, face.Index, points, vertices, rings, spans, poleCandidates, poles,
                weldedRing, out triangles, out reduced);
        }

        private bool TryGetApexConeBoundary(BSplineSurface surface, BrepLoopId loop, PeriodicFaceChart periodic,
            List<Point2d> points, List<int> vertices, int[] ring, ChartSpan?[] spans, HashSet<EdgeSpan> collisions,
            SurfaceChartPoles poles, out int[] weldedRing)
        {
            weldedRing = [];
            var authored = body.GetLoop(loop);
            if (authored.TrimCount != 4 || authored.Edges.Length != 3)
                return false;
            var poleTrimIndex = 0;
            while (poleTrimIndex < authored.TrimCount && authored.GetTrim(poleTrimIndex).Edge.HasValue)
                poleTrimIndex++;
            if (poleTrimIndex == authored.TrimCount)
                return false;
            var poleTrim = authored.GetTrim(poleTrimIndex);
            var firstSeam = authored.GetTrim((poleTrimIndex + 1) % 4);
            var secondSeam = authored.GetTrim((poleTrimIndex + 3) % 4);
            var rimTrim = authored.GetTrim((poleTrimIndex + 2) % 4);
            if (!IsLinear(poleTrim.ParameterCurve) || poleTrim.SingularVertex is not { } apex ||
                firstSeam is not { Edge: { } seam, SingularVertex: null } ||
                secondSeam.Edge != seam || secondSeam.SingularVertex.HasValue || firstSeam.IsReversed == secondSeam.IsReversed ||
                rimTrim is not { Edge: { } rim, SingularVertex: null } || rim == seam)
                return false;
            var rimEdge = body.GetEdge(rim);
            var seamEdge = body.GetEdge(seam);
            if (seamEdge.Curve is not LineSegment3d || rimEdge.StartVertex is not { } rimVertex ||
                rimEdge.EndVertex != rimVertex || rimVertex == apex ||
                !(seamEdge.StartVertex == apex && seamEdge.EndVertex == rimVertex ||
                  seamEdge.EndVertex == apex && seamEdge.StartVertex == rimVertex))
                return false;

            var domain = surface.ActiveSurfaceBounds;
            var chart = StructuredFaceGrid.TryCreate(Array.ConvertAll(ring, i => points[i]));
            if (chart is null || chart.Domain != domain)
                return false;
            var poleStart = body.EvaluateParameterTrim(poleTrim, 0);
            var poleEnd = body.EvaluateParameterTrim(poleTrim, 1);
            var alongU = periodic.UPeriod > 0;
            var across = alongU ? domain.V : domain.U;
            var atPole = Across(poleStart);
            if (!IsWholePeriodPair(poleStart, poleEnd, domain, periodic) || atPole != across.Min && atPole != across.Max)
                return false;
            var atStart = atPole == across.Min;
            var atRim = atStart ? across.Max : across.Min;
            var apexPoint = body.GetVertex(apex).Point;
            if (!HasClampedApexRow(surface, alongU, atStart, atPole, apexPoint) ||
                !poles.TryClassify(atStart ? domain.Max : domain.Min, alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V,
                    reach: 0, out var rimCollapsed) || rimCollapsed)
                return false;

            var heldApex = _topologicalVertices[apex.Index];
            if (heldApex < 0)
                return false;
            var apexRoot = CoincidentRoot(heldApex);
            if (_vertices[apexRoot] != new Coordinate3(apexPoint.X, apexPoint.Y, apexPoint.Z))
                return false;
            var first = new Dictionary<EdgeSpan, int>();
            var paired = new HashSet<EdgeSpan>();
            var omitted = -1;
            for (var i = 0; i < ring.Length; i++)
            {
                var next = (i + 1) % ring.Length;
                var (a, b) = (ring[i], ring[next]);
                if (spans[i] is not { } use)
                {
                    if (omitted >= 0 || Root(a) != apexRoot || Root(b) != apexRoot ||
                        points[a] != poleStart || points[b] != poleEnd)
                        return false;
                    omitted = next;
                }
                else if (use.Edge.Edge == seam.Index)
                {
                    if (first.TryAdd(use.Edge, i))
                        continue;
                    var j = first[use.Edge];
                    if (!paired.Add(use.Edge) || spans[j]!.Value.IsReversed == use.IsReversed ||
                        !Opposite(a, ring[(j + 1) % ring.Length]) || !Opposite(b, ring[j]))
                        return false;
                }
                else if (use.Edge.Edge != rim.Index || Across(points[a]) != atRim || Across(points[b]) != atRim ||
                         Root(a) == apexRoot || Root(b) == apexRoot)
                    return false;
            }
            if (omitted < 0 || paired.Count != first.Count || !collisions.IsSubsetOf(paired))
                return false;

            weldedRing = [.. ring.Take(omitted), .. ring.Skip(omitted + 1)];
            return true;

            int Root(int index) => CoincidentRoot(vertices[index]);

            double Across(Point2d point) => alongU ? point.Y : point.X;

            bool Opposite(int a, int b) => Root(a) == Root(b) &&
                (Across(points[a]) == atPole) == (Root(a) == apexRoot) &&
                IsWholePeriodPair(points[a], points[b], domain, periodic);

            static bool IsLinear(ICurve3d curve) => curve is LineSegment3d or
                BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } or
                BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true };
        }

        private static bool HasClampedApexRow(BSplineSurface surface, bool alongU, bool atStart, double parameter, Point3d apex)
        {
            var knots = alongU ? surface.KnotsV : surface.KnotsU;
            if ((atStart ? knots[0] : knots[^1]) != parameter)
                return false;
            var count = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
            var stride = alongU ? surface.ControlPointCountV : 1;
            var offset = atStart ? 0 : alongU ? surface.ControlPointCountV - 1 :
                (surface.ControlPointCountU - 1) * surface.ControlPointCountV;
            for (var i = 0; i < count; i++)
                if (surface.ControlPoints[offset + i * stride] != apex)
                    return false;
            return true;
        }

        // SolidCore's mesher/mod.rs seeds a clipped chart before closed_boundary and the seam
        // diagonal pass in sag.rs. A pair whose two triangles collapse needs that earlier step.
        private bool TryRecoverClippedConeSeam(BrepFace support, int face, PeriodicFaceChart periodic,
            List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans, ChartTriangle[] original,
            HashSet<EdgeSpan>? collisions, IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates,
            out ChartTriangle[] triangles, out bool reduced, out bool openQuotient)
        {
            triangles = original;
            reduced = false;
            openQuotient = false;
            var raw = rings[0];
            var uses = spans[0];
            // Most irregular cones do not have any of the collapsed seam pairs in this retry.
            if ((collisions is null && !original.Any(t => HasCollapsedPeriodicPair(t))) ||
                StructuredFaceGrid.TryCreate(Array.ConvertAll(raw, i => points[i])) is not null)
                return false;
            var poles = new SurfaceChartPoles(support.Surface, periodic, SurfaceChartPoles.BoundaryTolerance(body, support),
                allowRoundoff: true);
            if (!HasOpposedConeSeam(raw, uses, points, vertices, support.Surface.ActiveSurfaceBounds, periodic,
                    poles.BindReach(options!.ChordTolerance, poleCandidates), collisions, out var copies))
                return false;
            if (collisions is null)
            {
                openQuotient = original.Any(t => copies.Contains(Side.Of(t.A, t.B)) ||
                    copies.Contains(Side.Of(t.B, t.C)) || copies.Contains(Side.Of(t.C, t.A))) &&
                    !HasWeldedPeriodicIncidence(raw, vertices, original);
                if (!openQuotient)
                    return false;
            }

            if (!TryCommitPeriodicGrid(support, face, points, vertices, rings, spans, poleCandidates, poles, raw,
                    out var candidate, out var reducedGrid))
                return false;
            triangles = candidate;
            reduced = reducedGrid;
            openQuotient = false;
            return true;

            bool HasCollapsedPeriodicPair(ChartTriangle triangle) =>
                Wraps(triangle.A, triangle.B) || Wraps(triangle.B, triangle.C) || Wraps(triangle.C, triangle.A);

            bool Wraps(int a, int b) => CoincidentRoot(vertices[a]) == CoincidentRoot(vertices[b]) &&
                IsWholePeriodPair(points[a], points[b], support.Surface.ActiveSurfaceBounds, periodic);
        }

        private bool TryCommitPeriodicGrid(BrepFace support, int face, List<Point2d> points, List<int> vertices,
            int[][] rings, ChartSpan?[][] spans, IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates,
            SurfaceChartPoles poles, int[] weldedRing, out ChartTriangle[] triangles, out bool reduced, bool requireInterior = false,
            BrepTessellationOptions? fixedSphereSettings = null)
        {
            triangles = [];
            reduced = false;
            var trialPoints = new List<Point2d>(points);
            var trialVertices = new List<int>(vertices);
            var vertexBase = _vertices.Count;
            var limitBase = _faceLimits.Count;
            var accepted = false;
            try
            {
                if (TryFillStructured(support, face, trialPoints, trialVertices, rings, spans, planar: false, poleCandidates, poles,
                        out var trialReduced, fixedSphereSettings) is not { } candidate || poles.FirstRefusal is not null ||
                    (requireInterior && trialPoints.Count == points.Count) ||
                    FindPeriodicBoundarySideCollisions(rings, spans, trialVertices, candidate) is not null ||
                    !FollowsReducedBoundary(rings, spans, trialVertices, candidate) ||
                    !HasWeldedPeriodicIncidence(weldedRing, trialVertices, candidate))
                    return false;

                points.AddRange(trialPoints.Skip(points.Count));
                vertices.AddRange(trialVertices.Skip(vertices.Count));
                triangles = candidate;
                reduced = trialReduced;
                accepted = true;
                return true;
            }
            catch (Exception error) when (IsGeometryRefusal(error))
            {
                return false;
            }
            finally
            {
                if (!accepted)
                {
                    _vertices.RemoveRange(vertexBase, _vertices.Count - vertexBase);
                    _faceLimits.RemoveRange(limitBase, _faceLimits.Count - limitBase);
                }
            }
        }

        private bool HasOpposedConeSeam(int[] ring, ChartSpan?[] uses, List<Point2d> points, List<int> vertices,
            Bounds2d domain, PeriodicFaceChart periodic, Func<Point2d, SurfaceParameterAxis, bool> collapsed,
            HashSet<EdgeSpan>? collisions, out HashSet<Side> copies)
        {
            copies = [];
            if ((periodic.UPeriod > 0) == (periodic.VPeriod > 0))
                return false;
            var first = new Dictionary<EdgeSpan, int>();
            var paired = new HashSet<EdgeSpan>();
            int? seam = null;
            for (var i = 0; i < ring.Length; i++)
            {
                var use = uses[i]!.Value;
                if (first.TryAdd(use.Edge, i))
                    continue;
                var j = first[use.Edge];
                var a = ring[i];
                var b = ring[(i + 1) % ring.Length];
                var end = ring[(j + 1) % ring.Length];
                var start = ring[j];
                if (!paired.Add(use.Edge) || seam is int edge && edge != use.Edge.Edge ||
                    uses[j]!.Value.IsReversed == use.IsReversed || !Pair(a, end) || !Pair(b, start))
                    return false;
                seam = use.Edge.Edge;
                copies.Add(Side.Of(a, end));
                copies.Add(Side.Of(b, start));
            }
            return seam is not null && (collisions is null || collisions.IsSubsetOf(paired));

            bool Pair(int a, int b) => CoincidentRoot(vertices[a]) == CoincidentRoot(vertices[b]) &&
                IsWholePeriodPair(points[a], points[b], domain, periodic) &&
                !collapsed(points[a], SurfaceParameterAxis.U) && !collapsed(points[a], SurfaceParameterAxis.V) &&
                !collapsed(points[b], SurfaceParameterAxis.U) && !collapsed(points[b], SurfaceParameterAxis.V);
        }

        private static bool IsWholePeriodPair(Point2d a, Point2d b, Bounds2d domain, PeriodicFaceChart periodic) =>
            periodic.UPeriod > 0
                ? periodic.VPeriod == 0 && a.Y == b.Y && Ends(a.X, b.X, domain.U)
                : periodic.VPeriod > 0 && a.X == b.X && Ends(a.Y, b.Y, domain.V);

        private static bool Ends(double a, double b, ParameterInterval interval) =>
            a == interval.Min && b == interval.Max || a == interval.Max && b == interval.Min;

        private bool HasWeldedPeriodicIncidence(int[] ring, List<int> vertices, ChartTriangle[] triangles) =>
            HasWeldedPeriodicIncidence([ring], vertices, triangles);

        private bool HasWeldedPeriodicIncidence(int[][] rings, List<int> vertices, ChartTriangle[] triangles)
        {
            var roots = vertices.Select(CoincidentRoot).ToArray();
            var authored = new Dictionary<Side, (int Count, int Direction)>();
            foreach (var ring in rings)
                for (var i = 0; i < ring.Length; i++)
                {
                    var a = roots[ring[i]];
                    var b = roots[ring[(i + 1) % ring.Length]];
                    if (a == b)
                        return false;
                    var side = Side.Of(a, b);
                    var previous = authored.GetValueOrDefault(side);
                    authored[side] = (previous.Count + 1, previous.Direction + (a < b ? 1 : -1));
                }

            var uses = new Dictionary<Side, (int Count, int Direction, int Triangle)>();
            var parents = Enumerable.Range(0, triangles.Length).ToArray();
            var components = 0;
            for (var i = 0; i < triangles.Length; i++)
            {
                var (first, second, third) = triangles[i];
                var (a, b, c) = (roots[first], roots[second], roots[third]);
                if (a == b || b == c || c == a)
                    continue;
                if (_vertices[a] == _vertices[b] || _vertices[b] == _vertices[c] || _vertices[c] == _vertices[a])
                    return false;
                components++;
                if (!Add(a, b, i) || !Add(b, c, i) || !Add(c, a, i))
                    return false;
            }
            return components == 1 && authored.All(pair => uses.TryGetValue(pair.Key, out var seen) &&
                seen.Count == pair.Value.Count && seen.Direction == pair.Value.Direction) &&
                uses.All(pair => authored.ContainsKey(pair.Key) || pair.Value is { Count: 2, Direction: 0 });

            bool Add(int a, int b, int triangle)
            {
                var side = Side.Of(a, b);
                var prior = uses.GetValueOrDefault(side);
                if (prior.Count == 2)
                    return false;
                if (prior.Count == 1)
                {
                    var first = FindReducedChartRoot(parents, prior.Triangle);
                    var second = FindReducedChartRoot(parents, triangle);
                    if (first != second)
                    {
                        parents[second] = first;
                        components--;
                    }
                }
                uses[side] = (prior.Count + 1, prior.Direction + (a < b ? 1 : -1), triangle);
                return true;
            }
        }

        private HashSet<EdgeSpan>? FindPeriodicBoundarySideCollisions(int[][] rings, ChartSpan?[][] spans,
            List<int> vertices, ChartTriangle[] triangles)
        {
            var chartBoundary = new HashSet<Side>();
            var spatialBoundary = new Dictionary<Side, EdgeSpan>();
            for (var i = 0; i < rings.Length; i++)
            {
                var ring = rings[i];
                for (var j = 0; j < ring.Length; j++)
                {
                    var a = ring[j];
                    var b = ring[(j + 1) % ring.Length];
                    chartBoundary.Add(Side.Of(a, b));
                    if (spans[i][j] is { } span)
                        spatialBoundary.TryAdd(SpatialSide(a, b), span.Edge);
                }
            }

            // The two copies of a seam vertex share a mesh index. An interior diagonal in
            // the chart can therefore acquire the same endpoints as a real boundary side.
            HashSet<EdgeSpan>? collisions = null;
            foreach (var triangle in triangles)
            {
                Visit(triangle.A, triangle.B);
                Visit(triangle.B, triangle.C);
                Visit(triangle.C, triangle.A);
            }
            return collisions;

            Side SpatialSide(int a, int b) => Side.Of(CoincidentRoot(vertices[a]), CoincidentRoot(vertices[b]));

            void Visit(int a, int b)
            {
                if (chartBoundary.Contains(Side.Of(a, b)))
                    return;
                var side = SpatialSide(a, b);
                if (side.A != side.B && spatialBoundary.TryGetValue(side, out var edge))
                    (collisions ??= []).Add(edge);
            }
        }
    }
}
