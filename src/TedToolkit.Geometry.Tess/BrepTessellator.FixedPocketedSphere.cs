// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trimmed polar chart in solidcore-tess/src/mesher/mod.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private readonly record struct PocketSphere(BrepEdgeId Seam, BrepVertexId Pole, Point3d Center,
            BrepTessellationOptions Settings);

        private PocketSphere? ReadPocketSphere(BrepFaceId id, BrepFace face, BrepLoopId loopId, int[] orientations)
        {
            if (options is { } adaptive)
            {
                if (refusals is not null || _readAuthoredGuideTrimParameters || adaptive is not
                    {
                        FacetAngleRadians: null, MaximumEdgeLength: null, UsesFaceRefinement: false,
                        UseFaceSizing: false, UseQualityMeshSizing: false, UseStructuredFaceGrids: false,
                    })
                    return null;
            }
            else if (curvedEdgeSegments is < 3 or > 512)
                return null;

            if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (6, 14, 10) ||
                face.SurfaceLabel is not SphereFaceLabel { Radius: > 0 and < double.PositiveInfinity } label ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.Surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 5 } surface ||
                Math.Abs(orientations[id.Index]) != 1 || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
                return null;
            var loop = body.GetLoop(loopId);
            if (loop is not { TrimCount: 8, Vertex: null } || loop.Edges.Length != 7)
                return null;
            var trims = Enumerable.Range(0, 8).Select(loop.GetTrim).ToArray();
            var singularIndex = Array.FindIndex(trims, trim => trim.SingularVertex.HasValue);
            if (singularIndex < 0 || trims[singularIndex] is not { Edge: null, SingularVertex: { } pole } ||
                trims.Any(trim => !HasBoundedSpline(trim.ParameterCurve) ||
                    trim.Edge is { } edge && !HasBoundedSpline(body.GetEdge(edge).Curve)))
                return null;
            var firstSeam = trims[(singularIndex + 7) % 8];
            var secondSeam = trims[(singularIndex + 1) % 8];
            if (firstSeam.Edge is not { } seam || secondSeam.Edge != seam || firstSeam.IsReversed == secondSeam.IsReversed ||
                body.GetEdge(seam) is not { CurveLabel: Circle3d, StartVertex: { } start, EndVertex: { } end } ||
                start == end || start != pole && end != pole)
                return null;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                // Both mesh paths use these material-side reversals for the sphere, walls and pocket floor.
                var uses = body.GetRadialEdgeUses(new(i));
                if (uses is not [var a, var b] || (a.Face == b.Face) != (i == seam.Index) ||
                    Math.Abs(orientations[a.Face.Index]) != 1 || Math.Abs(orientations[b.Face.Index]) != 1 ||
                    (a.IsUpper ^ (orientations[a.Face.Index] < 0)) == (b.IsUpper ^ (orientations[b.Face.Index] < 0)))
                    return null;
            }

            var periodic = PeriodicFaceChart.FromSurface(surface);
            var bounds = surface.ActiveSurfaceBounds;
            if (!(periodic.UPeriod > 0 && periodic.VPeriod == 0) ||
                !TryReadAuthoredSeamEnd(id, firstSeam, periodic, out _, out var firstSide) ||
                !TryReadAuthoredSeamEnd(id, secondSeam, periodic, out _, out var secondSide) ||
                firstSide != bounds.U.Min || secondSide != bounds.U.Max ||
                !surface.LiesOnAnalyticSupport(new SphereSurface3d(label.Frame, label.Radius)))
                return null;

            var reach = SurfaceChartPoles.BoundaryTolerance(body, face);
            var south = label.Frame.Origin.Along(label.Frame.ZAxis, -label.Radius);
            if (!(reach > 0 && reach < label.Radius / 8 && body.GetVertex(pole).Point.OffsetFrom(south).Length <= reach))
                return null;
            var rimEdges = new HashSet<BrepEdgeId>();
            var walls = new HashSet<BrepFaceId>();
            for (var offset = 2; offset <= 6; offset++)
            {
                var trim = trims[(singularIndex + offset) % 8];
                if (trim.Edge is not { } edge || edge == seam || !rimEdges.Add(edge) ||
                    body.GetEdge(edge) is not { CurveLabel: Circle3d, StartVertex: { } a, EndVertex: { } b } || a == b)
                    return null;
                var uses = body.GetRadialEdgeUses(edge);
                if (uses is not [var first, var second] || (first.Face != id && second.Face != id))
                    return null;
                var other = first.Face == id ? second.Face : first.Face;
                if (body.GetFace(other).Plane is not { } wall ||
                    !wall.AxisU.Cross(wall.AxisV).TryNormalizeDirection(out var normal) ||
                    !(Math.Abs(normal.Dot(label.Frame.ZAxis)) <= 1e-10))
                    return null;
                walls.Add(other);
            }
            if (walls.Count != 4)
                return null;

            if (options is { } settings)
                return new(seam, pole, label.Frame.Origin, settings);

            var divisions = Math.Clamp(curvedEdgeSegments, 12, 64);
            var halfChordAngle = Math.Sin(Math.PI / (4 * divisions));
            var chord = Math.Max(double.Epsilon, label.Radius * (2 * halfChordAngle * halfChordAngle));
            return new(seam, pole, label.Frame.Origin, new(chord) { MaximumInteriorPointsPerFace = 20_000 });

            static bool HasBoundedSpline(ICurve3d curve)
            {
                if (curve is BoundedUvCurve window)
                    curve = window.Source;
                return curve switch
                {
                    Line3d or LineSegment3d => true,
                    BSplineCurve spline => Within(spline.Degree, spline.ControlPoints.Length),
                    BSplineCurve2d spline => Within(spline.Degree, spline.ControlPoints.Length),
                    HomogeneousBSplineCurve spline => Within(spline.Degree, spline.ControlPoints.Length),
                    HomogeneousBSplineCurve2d spline => Within(spline.Degree, spline.ControlPoints.Length),
                    _ => false,
                };

                static bool Within(int degree, int count) => degree is >= 1 and <= 4 && count <= 64;
            }
        }

        private bool TryReadPocketSphereRing(BrepFace support, PocketSphere pocket, SurfaceChartPoles poles,
            List<Point2d> points, List<int> vertices, int[] ring, ChartSpan?[] spans, out int[] welded)
        {
            welded = [];
            var bounds = support.Surface.ActiveSurfaceBounds;
            var pole = _topologicalVertices[pocket.Pole.Index];
            var seamSegments = _edges[pocket.Seam.Index].Vertices.Length - 1;
            if (pole < 0 || seamSegments < 1)
                return false;
            var collapsed = poles.BindReach(pocket.Settings.ChordTolerance, null);
            var seam = new (int First, int Last, bool Reverse, bool Matched)?[seamSegments];
            var joinU = SurfaceChartPoles.BoundedEndpointRoundoff(bounds.U, 4);
            var joinV = SurfaceChartPoles.BoundedEndpointRoundoff(bounds.V, 4);
            var reach = SurfaceChartPoles.BoundaryTolerance(body, support);
            var omitted = -1;
            for (var i = 0; i < ring.Length; i++)
            {
                var a = ring[i];
                var b = ring[(i + 1) % ring.Length];
                var start = points[a];
                var end = points[b];
                if (spans[i] is not { } span)
                {
                    if (omitted >= 0 || vertices[a] != pole || vertices[b] != pole ||
                        start != new Point2d(bounds.U.Min, bounds.V.Min) || end != new Point2d(bounds.U.Max, bounds.V.Min) ||
                        !collapsed(start, SurfaceParameterAxis.U) || !collapsed(end, SurfaceParameterAxis.U))
                        return false;
                    omitted = i;
                    continue;
                }
                var (samples, fractions) = _edges[span.Edge.Edge];
                var segments = samples.Length - 1;
                if (segments < 1 || (uint)span.Edge.Start >= (uint)segments ||
                    (options is null ? segments != curvedEdgeSegments : fractions?.Length != samples.Length))
                    return false;
                var first = span.IsReversed ? span.Edge.Start + 1 : span.Edge.Start;
                var last = span.IsReversed ? span.Edge.Start : span.Edge.Start + 1;
                var edge = body.GetEdge(new(span.Edge.Edge));
                var lift = Math.Max(reach, edge.Tolerance) + 1e-6;
                if (!Matches(a, first) || !Matches(b, last))
                    return false;
                if (span.Edge.Edge != pocket.Seam.Index)
                {
                    if (!(start.X > end.X && start.Y > bounds.V.Min && end.Y > bounds.V.Min))
                        return false;
                    continue;
                }
                if (seam[span.Edge.Start] is not { } held)
                    seam[span.Edge.Start] = (a, b, span.IsReversed, false);
                else
                {
                    if (held.Matched || held.Reverse == span.IsReversed || !Opposite(start, points[held.Last]) ||
                        !Opposite(end, points[held.First]))
                        return false;
                    seam[span.Edge.Start] = (held.First, held.Last, held.Reverse, true);
                }

                bool Matches(int index, int sample)
                {
                    if (vertices[index] != samples[sample])
                        return false;
                    var fraction = fractions is null ? sample / (double)segments : fractions[sample];
                    var authored = body.EvaluateParameterTrim(span.Trim with { IsReversed = false }, fraction);
                    var uv = points[index];
                    var heldPoint = _vertices[vertices[index]];
                    return bounds.Contains(uv) && Math.Abs(uv.X - authored.X) <= joinU && Math.Abs(uv.Y - authored.Y) <= joinV &&
                        support.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(new Point3d(heldPoint.X, heldPoint.Y, heldPoint.Z)).Length <= lift;
                }

                bool Opposite(Point2d firstPoint, Point2d secondPoint) =>
                    Ends(firstPoint.X, secondPoint.X, bounds.U) && Math.Abs(firstPoint.Y - secondPoint.Y) <= joinV;
            }
            if (omitted < 0 || seam.Any(span => !span.HasValue || !span.Value.Matched))
                return false;
            welded = [.. ring.Take(omitted), .. ring.Skip(omitted + 1)];
            return true;
        }

    }
}
