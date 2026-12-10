// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open_at_pole in solidcore-tess/src/mesher/mod.rs for a hemisphere with held edge samples.

using TedToolkit.Geometry.Record;
using ChartTriangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private sealed record SphericalCapChart(BrepTessellationOptions Options, Point3d Center, double Radius, Bounds2d Domain,
            BrepEdgeId Seam, BrepVertexId Pole, BrepEdgeId FirstRim, BrepEdgeId SecondRim, BrepFaceId Disk, double Reach);

        private SphericalCapChart? ReadSphericalCap(BrepFaceId id, BrepFace face, BrepLoopId loopId,
            BrepTessellationOptions? settings = null)
        {
            if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (2, 3, 3) || !body.IsManifoldSolid ||
                face is not { SurfaceLabel: SphereFaceLabel { Radius: > 0 and < double.PositiveInfinity } sphere,
                    ModeledDomain: { } chart, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
                face.Surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9 } surface ||
                PeriodicFaceChart.FromSurface(surface) is not { UPeriod: > 0, VPeriod: 0 } periodic ||
                periodic.UPeriod != chart.Width || chart.U != surface.ActiveSurfaceBounds.U ||
                !surface.ActiveSurfaceBounds.Contains(chart.Min) || !surface.ActiveSurfaceBounds.Contains(chart.Max))
                return null;
            var reach = SurfaceChartPoles.BoundaryTolerance(body, face);
            if (!(reach > 0 && reach < sphere.Radius / 8) ||
                !surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)))
                return null;

            var boundary = body.GetLoop(loopId);
            if (boundary is not { Vertex: null, TrimCount: 4 or 5 } || boundary.Edges.Length != 4)
                return null;
            var carriers = Enumerable.Range(0, boundary.TrimCount).Select(boundary.GetTrim)
                .Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge!.Value).OrderBy(group => group.Count()).ToArray();
            if (carriers.Length != 3 || carriers[0].Count() != 1 || carriers[1].Count() != 1 || carriers[2].Count() != 2)
                return null;
            var firstRim = carriers[0].Key;
            var secondRim = carriers[1].Key;
            var seam = carriers[2].Key;
            var radial = body.GetRadialEdgeUses(seam);
            if (radial is not [var a, var b] || a.Face != id || b.Face != id || a.IsUpper == b.IsUpper ||
                body.GetEdge(seam) is not { CurveLabel: Circle3d, StartVertex: { } first, EndVertex: { } last } || first == last ||
                !ReadRim(firstRim, out var capFace, out var rimStart, out var rimEnd) ||
                !ReadRim(secondRim, out var otherCapFace, out var otherStart, out var otherEnd) ||
                capFace != otherCapFace || rimStart == rimEnd || rimStart != otherEnd || rimEnd != otherStart)
                return null;

            var disk = body.GetFace(capFace);
            if (disk.Plane is not { } plane || disk.Loops is not [var diskLoop] ||
                body.GetLoop(diskLoop) is not { TrimCount: 2, Edges: [var diskFirst, var diskLast] } ||
                !(diskFirst.Edge == firstRim && diskLast.Edge == secondRim || diskFirst.Edge == secondRim && diskLast.Edge == firstRim) ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var planeNormal) ||
                planeNormal.Cross(sphere.Frame.ZAxis).Length * sphere.Radius > reach ||
                Math.Abs(sphere.Frame.Origin.OffsetFrom(plane.Origin).Dot(planeNormal)) > reach)
                return null;

            var beginsOnRim = first == rimStart || first == rimEnd;
            var endsOnRim = last == rimStart || last == rimEnd;
            if (beginsOnRim == endsOnRim)
                return null;
            var pole = beginsOnRim ? last : first;
            var poleOffset = body.GetVertex(pole).Point.OffsetFrom(sphere.Frame.Origin);
            if (Math.Abs(poleOffset.Length - sphere.Radius) > reach || poleOffset.Cross(sphere.Frame.ZAxis).Length > reach)
                return null;
            for (var i = 0; i < boundary.TrimCount; i++)
            {
                var trim = boundary.GetTrim(i);
                ParameterInterval range;
                if (trim.Edge is { } edge)
                {
                    var carrier = body.GetEdge(edge);
                    range = carrier.Interval;
                    if (carrier.Tolerance > 0)
                        reach = Math.Min(reach, carrier.Tolerance);
                }
                else if (trim.SingularVertex == pole)
                    range = new(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
                else
                    return null;
                if (!range.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not
                        { Degree: 1, ControlPoints.Length: 2 } guide ||
                    !guide.Weights.IsEmpty && !(guide.Weights[0] > 0 && guide.Weights[0] == guide.Weights[1]))
                    return null;
            }

            if (settings is null)
            {
                var divisions = Math.Min(curvedEdgeSegments, 32);
                var halfChordAngle = Math.Sin(Math.PI / (4 * divisions));
                var chord = Math.Max(double.Epsilon, sphere.Radius * (2 * halfChordAngle * halfChordAngle));
                settings = new(chord);
            }
            return new(settings, sphere.Frame.Origin, sphere.Radius, chart, seam, pole, firstRim, secondRim, capFace, reach);

            bool ReadRim(BrepEdgeId edgeId, out BrepFaceId planeFace, out BrepVertexId start, out BrepVertexId end)
            {
                planeFace = default;
                start = default;
                end = default;
                var uses = body.GetRadialEdgeUses(edgeId);
                if (uses is not [var primary, var secondary] || (primary.Face == id) == (secondary.Face == id) ||
                    body.GetEdge(edgeId) is not { CurveLabel: Circle3d circle, StartVertex: { } from, EndVertex: { } to } ||
                    Math.Abs(circle.Radius - sphere.Radius) > reach || circle.Center.OffsetFrom(sphere.Frame.Origin).Length > reach ||
                    circle.Frame.ZAxis.Cross(sphere.Frame.ZAxis).Length * sphere.Radius > reach)
                    return false;
                planeFace = primary.Face == id ? secondary.Face : primary.Face;
                start = from;
                end = to;
                return body.GetFace(planeFace).Plane is not null;
            }
        }

        private bool TryReadSphericalCapRing(BrepFace face, SphericalCapChart cap, SurfaceChartPoles poles,
            PeriodicFaceChart periodic, List<Point2d> points, List<int> vertices, int[] ring, ChartSpan?[] spans,
            IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, out int[] welded)
        {
            welded = [];
            var pole = CoincidentRoot(TopologicalVertex(cap.Pole));
            var collapsed = poles.BindReach(cap.Reach, poleCandidates);
            var omit = -1;
            var firstCopies = new Dictionary<int, int>();
            var opposite = new HashSet<int>();
            var firstRim = new HashSet<int>();
            var secondRim = new HashSet<int>();
            var poleRow = double.NaN;
            var rimRow = double.NaN;
            var surface = face.Surface;

            for (var i = 0; i < ring.Length; i++)
            {
                var next = (i + 1) % ring.Length;
                var (a, b) = (ring[i], ring[next]);
                var (from, to) = (points[a], points[b]);
                if (!cap.Domain.Contains(from) || !LiftMatches(from, Root(a)))
                    return false;
                if (spans[i] is not { } span)
                {
                    if (omit >= 0 || Root(a) != pole || Root(b) != pole ||
                        !IsWholePeriodPair(from, to, cap.Domain, periodic) ||
                        !collapsed(from, SurfaceParameterAxis.U) || !collapsed(to, SurfaceParameterAxis.U))
                        return false;
                    omit = next;
                    poleRow = from.Y;
                    continue;
                }

                var station = span.Edge.Start;
                if (span.Edge.Edge == cap.Seam.Index)
                {
                    if (from.X != to.X || from.X != cap.Domain.Min.X && from.X != cap.Domain.Max.X || from.Y == to.Y)
                        return false;
                    if (firstCopies.TryAdd(station, i))
                        continue;
                    var mate = firstCopies[station];
                    if (!opposite.Add(station) || spans[mate]!.Value.IsReversed == span.IsReversed ||
                        !Paired(a, ring[(mate + 1) % ring.Length]) || !Paired(b, ring[mate]))
                        return false;
                }
                else
                {
                    var rim = span.Edge.Edge == cap.FirstRim.Index ? firstRim : span.Edge.Edge == cap.SecondRim.Index ? secondRim : null;
                    if (rim is null || !rim.Add(station) || from.Y != to.Y || from.X == to.X ||
                        double.IsFinite(rimRow) && rimRow != from.Y ||
                        (from.Y == cap.Domain.Min.Y ? from.X >= to.X : from.X <= to.X))
                        return false;
                    rimRow = from.Y;
                }
            }

            if (omit < 0 || !Ends(poleRow, rimRow, cap.Domain.V) ||
                !Complete(cap.Seam, firstCopies.Keys) || !Complete(cap.Seam, opposite) ||
                !Complete(cap.FirstRim, firstRim) || !Complete(cap.SecondRim, secondRim) || poles.FirstRefusal is not null)
                return false;
            welded = ring.Where((_, index) => index != omit).ToArray();
            return true;

            int Root(int index) => CoincidentRoot(vertices[index]);

            bool Paired(int a, int b) => Root(a) == Root(b) && IsWholePeriodPair(points[a], points[b], cap.Domain, periodic);

            bool Complete(BrepEdgeId edge, IEnumerable<int> spans)
            {
                var count = _edges[edge.Index].Vertices.Length - 1;
                return count > 0 && spans.Order().SequenceEqual(Enumerable.Range(0, count));
            }

            bool LiftMatches(Point2d uv, int index)
            {
                if (!surface.TryGetPointBounds(uv, out var bounds))
                    return false;
                var lifted = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X), new(bounds.Min.Y, bounds.Max.Y),
                    new(bounds.Min.Z, bounds.Max.Z));
                var held = _vertices[index];
                return (lifted - new RoundedVector3d(new Point3d(held.X, held.Y, held.Z))).ScaledLength().High <= cap.Reach;
            }
        }

        private bool TryCommitCoarseFixedSphericalCap(BrepFace support, int face, SphericalCapChart cap,
            List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans,
            IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, int[] welded, bool reverse,
            out ChartTriangle[] triangles, out bool reduced)
        {
            triangles = [];
            reduced = false;
            var chord = cap.Options.ChordTolerance;
            if (!RimExceedsChord(cap.FirstRim) && !RimExceedsChord(cap.SecondRim))
                return false;

            var ring = rings[0];
            var boundary = Array.ConvertAll(ring, index => points[index]);
            if (StructuredFaceGrid.TryCreate(boundary) is not { } chart || chart.Domain != cap.Domain)
                return false;

            // A long held chord can exceed the face criterion regardless of the interior samples.
            // Seed one full angular turn at the nominal chord spacing and use the actual held meridian rows.
            var angularDivisions = 2 * Math.Min(curvedEdgeSegments, 32);
            var u = Enumerable.Range(1, angularDivisions - 1)
                .Select(i => cap.Domain.U.Evaluate(i / (double)angularDivisions)).ToArray();
            var v = boundary.Where(uv => uv.X == cap.Domain.Min.X && uv.Y > cap.Domain.Min.Y && uv.Y < cap.Domain.Max.Y)
                .Select(uv => uv.Y).Distinct().Order().ToArray();
            if (v.Length == 0 || (long)u.Length * v.Length > cap.Options.MaximumInteriorPointsPerFace ||
                chart.Triangulate(u, v) is not { } grid)
                return false;

            var held = Array.ConvertAll(ring, index => Spatial(CoincidentRoot(vertices[index])));
            var evaluator = TessellationSurfaceChart.AuthoredEvaluator(support);
            var trialVertices = new List<int>(vertices);
            var vertexBase = _vertices.Count;
            var accepted = false;
            try
            {
                foreach (var uv in grid.Interior)
                {
                    var point = evaluator.Evaluate(uv.X, uv.Y);
                    if (!point.IsFinite)
                        return false;
                    trialVertices.Add(Add(point));
                }

                var retained = grid.Triangles.Where(triangle =>
                    Distinct(triangle.A, triangle.B) && Distinct(triangle.B, triangle.C) && Distinct(triangle.C, triangle.A)).ToArray();
                var candidate = Array.ConvertAll(retained, triangle => new ChartTriangle(Map(triangle.A), Map(triangle.B), Map(triangle.C)));
                if (FindPeriodicBoundarySideCollisions(rings, spans, trialVertices, candidate) is not null ||
                    !FollowsReducedBoundary(rings, spans, trialVertices, candidate) ||
                    !HasWeldedPeriodicIncidence(welded, trialVertices, candidate) ||
                    !HasSphericalFacetOrientation(cap.Center, trialVertices, candidate, reverse, outward: true))
                    return false;

                var poles = new SurfaceChartPoles(support.Surface, PeriodicFaceChart.FromSurface(support.Surface), cap.Reach,
                    allowRoundoff: true);
                var sag = new StructuredMeshSag(ReadSample, poles.BindReach(chord, poleCandidates));
                var measured = sag.MeasureLimit(face, boundary, held,
                    new(grid with { Triangles = retained }, Capped: false, Blocked: false, BoundaryResidual: true), chord, thinning: null);
                if (poles.FirstRefusal is not null)
                    return false;

                points.AddRange(grid.Interior);
                vertices.AddRange(trialVertices.Skip(vertices.Count));
                if (measured is { } limit)
                    _faceLimits.Add(limit);
                triangles = candidate;
                reduced = retained.Length != grid.Triangles.Length;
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
                    _vertices.RemoveRange(vertexBase, _vertices.Count - vertexBase);
            }

            bool RimExceedsChord(BrepEdgeId edge)
            {
                var samples = _edges[edge.Index].Vertices;
                var center = new RoundedVector3d(cap.Center);
                for (var i = 1; i < samples.Length; i++)
                {
                    var first = new RoundedVector3d(Spatial(samples[i - 1])) - center;
                    var second = new RoundedVector3d(Spatial(samples[i])) - center;
                    var midpoint = (first + second) * .5;
                    var inward = ((RoundedInterval)cap.Radius).TightSubtract(midpoint.ScaledLength())
                        .TightSubtract(cap.Reach);
                    if (inward.Low > chord)
                        return true;
                }
                return false;
            }

            int Map(int index) => index < ring.Length ? ring[index] : points.Count + index - ring.Length;

            bool Distinct(int a, int b) => CoincidentRoot(trialVertices[Map(a)]) != CoincidentRoot(trialVertices[Map(b)]);

            Point3d Spatial(int index)
            {
                var point = _vertices[index];
                return new(point.X, point.Y, point.Z);
            }

            StructuredMeshSag.Sample? ReadSample(Point2d uv)
            {
                var (point, tangentU, tangentV) = evaluator.EvaluateWithDerivatives(uv.X, uv.Y);
                if (!point.IsFinite)
                    return null;
                var cross = tangentU.Cross(tangentV);
                return new(point, cross.TryGetLengthAndDirection(out var length, out var direction) && length > 1e-9 ? direction : null);
            }
        }

        private bool TryImproveAdaptiveSphericalCap(BrepFaceId face, BrepFace support, BrepLoopId loop,
            PeriodicFaceChart periodic, List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans,
            IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, bool reverse, ChartTriangle[] baseline,
            out ChartTriangle[] triangles, out bool reduced)
        {
            triangles = [];
            reduced = false;
            if (refusals is { Faces.Count: > 0 } or { Edges.Count: > 0 } or { CrossingFaces.Count: > 0 } ||
                _seamCuts.ContainsKey(face.Index) ||
                options is not { UsesFaceRefinement: false, UseStructuredFaceGrids: false, UseFaceSizing: false,
                    UseQualityMeshSizing: false, FacetAngleRadians: null, MaximumEdgeLength: null,
                    MaximumInteriorPointsPerFace: > 0 } settings ||
                ReadSphericalCap(face, support, loop, settings) is not { } cap ||
                !HasRadialViolation(baseline, vertices, checkWholeFacet: false))
                return false;

            var poles = new SurfaceChartPoles(support.Surface, periodic, cap.Reach, allowRoundoff: true);
            if (!TryReadSphericalCapRing(support, cap, poles, periodic, points, vertices, rings[0], spans[0],
                    poleCandidates, out var welded))
                return false;

            var candidatePoints = new List<Point2d>(points);
            var candidateVertices = new List<int>(vertices);
            var vertexBase = _vertices.Count;
            var limitBase = _faceLimits.Count;
            var accepted = false;
            try
            {
                // Available planning can fill the dome before discovering that its disk has a refused trim.
                if (refusals is not null && cap.Disk.Index > face.Index && CheckFaceBoundary(cap.Disk) is not null)
                    return false;
                if (!TryCommitPeriodicGrid(support, face.Index, candidatePoints, candidateVertices, rings, spans,
                        poleCandidates, poles, welded, out var candidate, out var candidateReduced, requireInterior: true) ||
                    !HasSphericalFacetOrientation(cap.Center, candidateVertices, candidate, reverse, outward: true) ||
                    HasRadialViolation(candidate, candidateVertices, checkWholeFacet: true))
                    return false;

                points.AddRange(candidatePoints.Skip(points.Count));
                vertices.AddRange(candidateVertices.Skip(vertices.Count));
                triangles = candidate;
                reduced = candidateReduced;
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

            bool HasRadialViolation(ChartTriangle[] facets, List<int> vertexIndices, bool checkWholeFacet)
            {
                var center = new RoundedVector3d(cap.Center);
                var radius = (RoundedInterval)cap.Radius;
                var third = ((RoundedInterval)1) / 3;
                foreach (var (a, b, c) in facets)
                {
                    var first = CoincidentRoot(vertexIndices[a]);
                    var second = CoincidentRoot(vertexIndices[b]);
                    var last = CoincidentRoot(vertexIndices[c]);
                    if (first == second || second == last || last == first)
                        continue;
                    var facet = new Triangle3d(Point(first), Point(second), Point(last));
                    var p = Relative(facet.First);
                    var q = Relative(facet.Second);
                    var r = Relative(facet.Third);
                    if (checkWholeFacet)
                    {
                        if (!WithinFacet(facet, p, q, r))
                            return true;
                    }
                    else if (ExceedsChord((p + q) * .5) || ExceedsChord((q + r) * .5) || ExceedsChord((r + p) * .5) ||
                        ExceedsChord((p + q + r) * third))
                        return true;
                }
                return false;

                Point3d Point(int index)
                {
                    var point = _vertices[index];
                    return new(point.X, point.Y, point.Z);
                }

                RoundedVector3d Relative(Point3d point) => new RoundedVector3d(point) - center;

                bool ExceedsChord(RoundedVector3d sample)
                {
                    var difference = radius.TightSubtract(sample.ScaledLength());
                    var minimum = difference.Low > 0 ? difference.Low : difference.High < 0 ? -difference.High : 0;
                    return ((RoundedInterval)minimum).TightSubtract(cap.Reach).Low > settings.ChordTolerance;
                }

                bool WithinFacet(Triangle3d facet, RoundedVector3d p, RoundedVector3d q, RoundedVector3d r)
                {
                    // Any unit direction supplies a supporting lower bound for radial distance.
                    // The closest point only chooses that direction. The interval projections prove the bound.
                    var direction = Relative(facet.ClosestPointTo(cap.Center).Point);
                    var length = direction.ScaledLength();
                    if (!(length.Low > 0))
                        return false;
                    var minimum = Math.Max(0, Math.Min((direction.Dot(p) / length).Low,
                        Math.Min((direction.Dot(q) / length).Low, (direction.Dot(r) / length).Low)));
                    var maximum = Math.Max(p.ScaledLength().High, Math.Max(q.ScaledLength().High, r.ScaledLength().High));
                    var error = radius.TightSubtract(new(minimum, maximum));
                    return (((RoundedInterval)error.Magnitude) + cap.Reach).High <= settings.ChordTolerance;
                }
            }
        }
    }
}
