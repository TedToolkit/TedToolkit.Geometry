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

        private bool TryRecoverSplineApexSeam(BrepFace support, BrepFaceId face, BrepLoopId loop,
            PeriodicFaceChart periodic, List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans,
            HashSet<EdgeSpan> collisions, IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, bool reverse,
            out ChartTriangle[] triangles, out bool reduced)
        {
            triangles = [];
            reduced = false;
            var surface = support.Surface;
            var alongU = periodic.UPeriod > 0;
            if (alongU == (periodic.VPeriod > 0) || support is not { SurfaceLabel: null, Plane: null,
                    ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
                (alongU ? (surface.DegreeU, surface.DegreeV, surface.ControlPointCountU)
                    : (surface.DegreeV, surface.DegreeU, surface.ControlPointCountV)) != (2, 3, 9) ||
                surface.Weights.IsEmpty || options is not { MaximumInteriorPointsPerFace: > 0 })
                return false;

            var poles = new SurfaceChartPoles(surface, periodic, SurfaceChartPoles.BoundaryTolerance(body, support),
                allowRoundoff: true);
            if (!TryGetApexConeBoundary(surface, loop, periodic, points, vertices, rings[0], spans[0],
                    collisions, poles, out var weldedRing, splineFace: face))
                return false;
            return TryCommitPeriodicGrid(support, face.Index, points, vertices, rings, spans, poleCandidates, poles,
                weldedRing, out triangles, out reduced, requireInterior: true,
                requirePositiveNormals: true, reverse: reverse);
        }

        private bool TryFillPeriodicSplineBand(BrepFace support, BrepFaceId face, BrepLoopId loop,
            PeriodicFaceChart periodic, List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans,
            IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, SurfaceChartPoles poles, bool reverse,
            out ChartTriangle[] triangles, out bool reduced)
        {
            triangles = [];
            reduced = false;
            var surface = support.Surface;
            if (periodic is not { UPeriod: 0, VPeriod: > 0 } ||
                support is not { SurfaceLabel: null, Plane: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
                surface is not { DegreeU: 3, DegreeV: 2, ControlPointCountV: 9, ControlPointCountU: >= 4 and <= 128 } ||
                options is not { MaximumInteriorPointsPerFace: > 0 } settings ||
                spans[0].Any(span => !span.HasValue))
                return false;

            var authored = body.GetLoop(loop);
            var domain = surface.ActiveSurfaceBounds;
            if (authored.TrimCount != 4 ||
                !domain.U.HasSameBounds(surface.KnotsU[0], surface.KnotsU[^1]) ||
                !domain.V.HasSameBounds(surface.KnotsV[0], surface.KnotsV[^1]) ||
                StructuredFaceGrid.TryCreate(Array.ConvertAll(rings[0], index => points[index]))?.Domain != domain)
                return false;
            var reach = Math.Min(settings.ChordTolerance / 16, SurfaceChartPoles.BoundaryTolerance(body, support));
            if (!(reach > 0) || !IsRegularRevolvedBand(surface, reach))
                return false;

            // One meridian is used twice. Each orbit belongs to this face and a distinct face use.
            // Classify the four authored trims by their exact affine UV functions.
            var sides = new BrepTrim[4];
            var occupied = 0;
            for (var i = 0; i < sides.Length; i++)
            {
                var trim = authored.GetTrim(i);
                if (trim is not { Edge: { } id, SingularVertex: null })
                    return false;
                var edge = body.GetEdge(id);
                if (!TryReadBandSide(trim, edge.Interval, domain, out var side, out var increasing) ||
                    (occupied & 1 << side) != 0)
                    return false;
                var iso = side switch
                {
                    0 => surface.CreateIsoCurveAtV(domain.Min.Y),
                    1 => surface.CreateIsoCurveAtV(domain.Max.Y),
                    2 => surface.CreateIsoCurveAtU(domain.Min.X),
                    _ => surface.CreateIsoCurveAtU(domain.Max.X),
                };
                if (!HasBandBoundaryLift(edge, iso, increasing, reach))
                    return false;
                sides[side] = trim;
                occupied |= 1 << side;
            }
            if (sides[0].Edge is not { } seam || sides[1].Edge != seam || sides[0].IsReversed == sides[1].IsReversed ||
                sides[2].Edge is not { } firstRim || sides[3].Edge is not { } secondRim ||
                firstRim == seam || secondRim == seam || firstRim == secondRim ||
                body.GetRadialEdgeUses(seam) is not [var first, var second] || first.Face != face || second.Face != face ||
                !IsHeldRim(firstRim, out var lower) || !IsHeldRim(secondRim, out var upper) || lower == upper)
                return false;

            var raw = rings[0];
            var boundChart = poles.BindReach(settings.ChordTolerance, poleCandidates);
            if (!HasOpposedConeSeam(face, raw, spans[0], points, vertices, domain, periodic, boundChart, null, out _))
                return false;
            // The default planar chart fill can weld a diagonal onto a distant copy of the seam.
            // Keep the same shared samples and check the completed quotient before using its facets.
            return TryCommitPeriodicGrid(support, face.Index, points, vertices, rings, spans, poleCandidates, poles,
                raw, out triangles, out reduced, requireInterior: true, requirePositiveNormals: true, reverse: reverse);

            bool IsHeldRim(BrepEdgeId edgeId, out BrepVertexId vertex)
            {
                vertex = default;
                var edge = body.GetEdge(edgeId);
                if (edge.StartVertex is not { } start || start != edge.EndVertex ||
                    body.GetRadialEdgeUses(edgeId) is not [var a, var b] || (a.Face == face) == (b.Face == face))
                    return false;
                vertex = start;
                return true;
            }
        }

        private static bool TryReadBandSide(BrepTrim trim, ParameterInterval range, Bounds2d domain,
            out int side, out bool increasing)
        {
            side = -1;
            increasing = false;
            if (!range.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not
                    { Degree: 1, ControlPoints.Length: >= 2 and <= 128 } uv)
                return false;
            var start = uv.ControlPoints[0];
            var finish = uv.ControlPoints[^1];
            var alongU = start.Y == finish.Y && Ends(start.X, finish.X, domain.U);
            var alongV = start.X == finish.X && Ends(start.Y, finish.Y, domain.V);
            if (alongU == alongV)
                return false;
            var fixedValue = alongU ? start.Y : start.X;
            var fixedRange = alongU ? domain.V : domain.U;
            var movingRange = alongU ? domain.U : domain.V;
            if (!range.HasSameBounds(movingRange) || fixedValue != fixedRange.Min && fixedValue != fixedRange.Max)
                return false;
            increasing = alongU ? start.X < finish.X : start.Y < finish.Y;
            if (!(uv.Weights.IsEmpty || uv.Weights[0] > 0))
                return false;
            var ends = FloatingPointExpansion.AddWithResidual(range.Min, range.Max);
            for (var i = 0; i < uv.ControlPoints.Length; i++)
            {
                var point = uv.ControlPoints[i];
                var moving = alongU ? point.X : point.Y;
                if ((alongU ? point.Y : point.X) != fixedValue || point.Z != 0 ||
                    !uv.Weights.IsEmpty && uv.Weights[i] != uv.Weights[0] ||
                    (increasing ? moving != uv.Knots[i + 1] :
                        FloatingPointExpansion.AddWithResidual(moving, uv.Knots[i + 1]) != ends))
                    return false;
            }
            side = (alongU ? 0 : 2) + (fixedValue == fixedRange.Min ? 0 : 1);
            return true;
        }

        private static bool HasBandBoundaryLift(BrepEdge edge, BSplineCurve iso, bool increasing, double reach)
        {
            var range = edge.Interval;
            if (!range.HasSameBounds(iso.DomainStart, iso.DomainEnd))
                return false;

            if (edge.Curve is BSplineCurve spatial)
                return CurveGapQueries.TryBoundAlignedSplineControls(PolynomialBoundaryClock(spatial), PolynomialBoundaryClock(iso),
                    out var gap, increasing ? null : range) && gap <= reach;

            if (edge.Curve is not HomogeneousBSplineCurve homogeneous || homogeneous.Degree != iso.Degree ||
                homogeneous.Knots.Length != iso.Knots.Length || iso.Weights.Length != homogeneous.ControlPoints.Length)
                return false;
            var ends = FloatingPointExpansion.AddWithResidual(range.Min, range.Max);
            for (var i = 0; i < iso.Knots.Length; i++)
                if (increasing ? homogeneous.Knots[i] != iso.Knots[i] :
                    FloatingPointExpansion.AddWithResidual(homogeneous.Knots[i], iso.Knots[^(i + 1)]) != ends)
                    return false;
            for (var i = 0; i < homogeneous.ControlPoints.Length; i++)
            {
                var point = homogeneous.ControlPoints[i];
                var match = increasing ? i : iso.ControlPoints.Length - i - 1;
                if (!(point.Weight > 0 && point.Weight == iso.Weights[match]) ||
                    !((new RoundedVector3d(point.Numerator) / point.Weight - new RoundedVector3d(iso.ControlPoints[match]))
                        .ScaledLength().High <= reach))
                    return false;
            }
            return true;
        }

        private static bool IsRegularRevolvedBand(BSplineSurface surface, double reach)
        {
            // Four full angular quarters with a common positive radial meridian.
            var angle = surface.ActiveSurfaceBounds.V;
            if (!surface.KnotsV.SequenceEqual([angle.Min, angle.Min, angle.Min, angle.Evaluate(.25), angle.Evaluate(.25),
                    angle.Midpoint, angle.Midpoint, angle.Evaluate(.75), angle.Evaluate(.75), angle.Max, angle.Max, angle.Max]) ||
                surface.Weights.Length != surface.ControlPoints.Length)
                return false;
            var points = surface.ControlPoints;
            var reference = points[0].Along(points[4].OffsetFrom(points[0]), .5);
            if (!points[0].OffsetFrom(reference).TryNormalizeDirection(out var x) ||
                !points[2].OffsetFrom(reference).TryNormalizeDirection(out var y))
                return false;
            var a = new RoundedVector3d(x);
            var b = new RoundedVector3d(y);
            var origin = new RoundedVector3d(points[0]) * .5 + new RoundedVector3d(points[4]) * .5;
            ReadOnlySpan<int> signsX = [1, 1, 0, -1, -1, -1, 0, 1, 1];
            ReadOnlySpan<int> signsY = [0, 1, 1, 1, 0, -1, -1, -1, 0];
            for (var row = 0; row < surface.ControlPointCountU; row++)
            {
                var at = row * 9;
                var first = new RoundedVector3d(points[at]);
                var center = first * .5 + new RoundedVector3d(points[at + 4]) * .5;
                var offset = center - origin;
                var radius = (first - center).Dot(a);
                if (!(radius.Low > reach) || offset.Dot(a).Magnitude > reach || offset.Dot(b).Magnitude > reach ||
                    (a.Dot(b) * radius).Magnitude > reach)
                    return false;
                for (var i = 0; i < 9; i++)
                {
                    var expected = center + a * (radius * signsX[i]) + b * (radius * signsY[i]);
                    var weight = (i & 1) == 0 ? 1 : Math.Sqrt(.5);
                    if (surface.Weights[at + i] != weight ||
                        !((new RoundedVector3d(points[at + i]) - expected).ScaledLength().High <= reach))
                        return false;
                }
            }
            return true;
        }

        private static BSplineCurve PolynomialBoundaryClock(BSplineCurve curve)
        {
            var weights = curve.Weights;
            if (weights.IsEmpty)
                return curve;
            for (var i = 1; i < weights.Length; i++)
                if (weights[i] != weights[0])
                    return curve;
            return weights[0] > 0 ? new BSplineCurve(curve.Degree, curve.ControlPoints, curve.Knots) : curve;
        }

        private bool ProvesSplineApexClocks(BSplineSurface surface, BrepFaceId owner, bool alongU,
            BrepEdgeId seam, BrepEdgeId rim, BrepTrim first, BrepTrim second)
        {
            if (body.GetRadialEdgeUses(seam) is not [var s0, var s1] || s0.Face != owner || s1.Face != owner ||
                body.GetRadialEdgeUses(rim) is not [var r0, var r1] || r0.Face == r1.Face ||
                r0.Face != owner && r1.Face != owner)
                return false;
            var edge = body.GetEdge(seam);
            var range = edge.Interval;
            if (edge.Curve is not BSplineCurve spatial || !range.HasSameBounds(spatial.DomainStart, spatial.DomainEnd))
                return false;

            var domain = surface.ActiveSurfaceBounds;
            var period = alongU ? domain.U : domain.V;
            var sweep = alongU ? domain.V : domain.U;
            var periodKnots = alongU ? surface.KnotsU : surface.KnotsV;
            if (!period.HasSameBounds(periodKnots[0], periodKnots[^1]) || !sweep.HasSameBounds(range) ||
                !ReadSeam(first, out var a, out var aAscending) || !ReadSeam(second, out var b, out var bAscending) ||
                a == b || aAscending != bAscending)
                return false;
            var reach = Math.Min(options!.ChordTolerance / 16, SurfaceChartPoles.BoundaryTolerance(body, body.GetFace(owner)));
            return reach > 0 && CloseSide(a) && CloseSide(b);

            bool ReadSeam(BrepTrim trim, out double side, out bool ascending)
            {
                side = default;
                ascending = false;
                if (trim.ParameterCurve.DomainStart != range.Min || trim.ParameterCurve.DomainEnd != range.Max ||
                    BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not { Degree: 1 } uv)
                    return false;
                var start = uv.ControlPoints[0];
                var end = uv.ControlPoints[^1];
                side = alongU ? start.X : start.Y;
                var from = alongU ? start.Y : start.X;
                var to = alongU ? end.Y : end.X;
                ascending = from < to;
                if (!(side == period.Min || side == period.Max) || !Ends(from, to, sweep))
                    return false;
                var weight = uv.Weights.IsEmpty ? 1 : uv.Weights[0];
                if (!(weight > 0))
                    return false;
                var reflected = FloatingPointExpansion.AddWithResidual(range.Min, range.Max);
                for (var i = 0; i < uv.ControlPoints.Length; i++)
                {
                    var point = uv.ControlPoints[i];
                    var coordinate = alongU ? point.Y : point.X;
                    if ((alongU ? point.X : point.Y) != side || point.Z != 0 ||
                        !uv.Weights.IsEmpty && uv.Weights[i] != weight ||
                        (ascending ? coordinate != uv.Knots[i + 1] :
                            FloatingPointExpansion.AddWithResidual(coordinate, uv.Knots[i + 1]) != reflected))
                        return false;
                }
                return true;
            }

            bool CloseSide(double side)
            {
                var curve = alongU ? surface.CreateIsoCurveAtU(side) : surface.CreateIsoCurveAtV(side);
                return range.HasSameBounds(curve.DomainStart, curve.DomainEnd) &&
                    CurveGapQueries.TryBoundAlignedSplineControls(PolynomialBoundaryClock(spatial), PolynomialBoundaryClock(curve), out var gap,
                        aAscending ? null : range) &&
                    gap <= reach;
            }

        }

        private bool HasPositivePeriodicFacetNormals(BSplineSurface surface, List<Point2d> points, List<int> vertices,
            ChartTriangle[] triangles, bool reverse)
        {
            foreach (var triangle in triangles)
            {
                var a = CoincidentRoot(vertices[triangle.A]);
                var b = CoincidentRoot(vertices[triangle.B]);
                var c = CoincidentRoot(vertices[triangle.C]);
                if (a == b || b == c || c == a)
                    continue;
                var ab = Model(b) - Model(a);
                var ac = Model(c) - Model(a);
                var uv0 = points[triangle.A];
                var uv1 = points[triangle.B];
                var uv2 = points[triangle.C];
                var u = ((RoundedInterval)uv0.X + uv1.X + uv2.X).TightDivide(3);
                var v = ((RoundedInterval)uv0.Y + uv1.Y + uv2.Y).TightDivide(3);
                if (!SurfaceCertification.TryEncloseNormal(surface, u, v,
                        reversed: reverse, out var normal, includeBothLimits: true) ||
                    !(ab.Cross(ac).Dot(normal * (reverse ? -1 : 1)).Low > 0))
                    return false;
            }
            return true;

            RoundedVector3d Model(int index)
            {
                var point = _vertices[index];
                return new RoundedVector3d(new Point3d(point.X, point.Y, point.Z));
            }
        }

        private bool TryGetApexConeBoundary(BSplineSurface surface, BrepLoopId loop, PeriodicFaceChart periodic,
            List<Point2d> points, List<int> vertices, int[] ring, ChartSpan?[] spans, HashSet<EdgeSpan> collisions,
            SurfaceChartPoles poles, out int[] weldedRing, BrepFaceId? splineFace = null)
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
            if ((splineFace is { } owner ? !ProvesSplineApexClocks(surface, owner, periodic.UPeriod > 0, seam, rim, firstSeam, secondSeam)
                    : seamEdge.Curve is not LineSegment3d) || rimEdge.StartVertex is not { } rimVertex ||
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
            if (StructuredFaceGrid.TryCreate(Array.ConvertAll(raw, i => points[i])) is not null)
                return false;
            var poles = new SurfaceChartPoles(support.Surface, periodic, SurfaceChartPoles.BoundaryTolerance(body, support),
                allowRoundoff: true);
            if (!HasOpposedConeSeam(new(face), raw, uses, points, vertices, support.Surface.ActiveSurfaceBounds, periodic,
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
        }

        private bool TryCommitPeriodicGrid(BrepFace support, int face, List<Point2d> points, List<int> vertices,
            int[][] rings, ChartSpan?[][] spans, IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates,
            SurfaceChartPoles poles, int[] weldedRing, out ChartTriangle[] triangles, out bool reduced, bool requireInterior = false,
            BrepTessellationOptions? fixedSphereSettings = null, bool requirePositiveNormals = false, bool reverse = false)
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
                    !HasWeldedPeriodicIncidence(weldedRing, trialVertices, candidate) ||
                    requirePositiveNormals && !HasPositivePeriodicFacetNormals(support.Surface, trialPoints, trialVertices, candidate, reverse))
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

        private bool HasOpposedConeSeam(BrepFaceId face, int[] ring, ChartSpan?[] uses, List<Point2d> points, List<int> vertices,
            Bounds2d domain, PeriodicFaceChart periodic, Func<Point2d, SurfaceParameterAxis, bool> collapsed,
            HashSet<EdgeSpan>? collisions, out HashSet<Side> copies)
        {
            copies = [];
            if ((periodic.UPeriod > 0) == (periodic.VPeriod > 0))
                return false;
            var alongU = periodic.UPeriod > 0;
            var along = alongU ? domain.U : domain.V;
            var acrossRoundoff = SurfaceChartPoles.BoundedEndpointRoundoff(alongU ? domain.V : domain.U);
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
                var opposite = uses[j]!.Value;
                if (!paired.Add(use.Edge) || seam is int edge && edge != use.Edge.Edge ||
                    opposite.IsReversed == use.IsReversed ||
                    !Pair(a, end, use.Trim, opposite.Trim) || !Pair(b, start, use.Trim, opposite.Trim))
                    return false;
                seam = use.Edge.Edge;
                copies.Add(Side.Of(a, end));
                copies.Add(Side.Of(b, start));
            }
            return seam is not null && (collisions is null || collisions.IsSubsetOf(paired));

            bool Pair(int a, int b, BrepTrim trim, BrepTrim opposite)
            {
                var p = points[a];
                var q = points[b];
                if (CoincidentRoot(vertices[a]) != CoincidentRoot(vertices[b]))
                    return false;
                if (!IsWholePeriodPair(p, q, domain, periodic) && !AuthoredStationRoundoff(p, q, trim, opposite))
                    return false;
                return !collapsed(p, SurfaceParameterAxis.U) && !collapsed(p, SurfaceParameterAxis.V) &&
                    !collapsed(q, SurfaceParameterAxis.U) && !collapsed(q, SurfaceParameterAxis.V);
            }

            bool AuthoredStationRoundoff(Point2d p, Point2d q, BrepTrim trim, BrepTrim opposite)
            {
                // A loop node can carry the outgoing rim trim's station at the end of the seam.
                var firstEnd = alongU ? p.X : p.Y;
                var secondEnd = alongU ? q.X : q.Y;
                var delta = alongU ? p.Y - q.Y : p.X - q.X;
                return Ends(firstEnd, secondEnd, along) && Math.Abs(delta) <= acrossRoundoff &&
                    TryReadAuthoredSeamEnd(face, trim, periodic, out _, out var authoredFirst) && authoredFirst == firstEnd &&
                    TryReadAuthoredSeamEnd(face, opposite, periodic, out _, out var authoredSecond) && authoredSecond == secondEnd;
            }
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
