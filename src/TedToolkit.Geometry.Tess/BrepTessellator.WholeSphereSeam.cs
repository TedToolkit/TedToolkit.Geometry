// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curved grid following open_pole_to_pole in solidcore-tess/src/mesher/mod.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private (BrepTessellationOptions Options, Point3d? VoidCenter)? ReadFixedSphereSettings(
            BrepFaceId id, BrepFace support, BrepLoopId loop, int[] orientations)
        {
            if (support.SurfaceLabel is not SphereFaceLabel { Radius: > 0 and < double.PositiveInfinity } sphere ||
                body.GetLoop(loop) is not { Vertex: null, TrimCount: 4 } boundary ||
                boundary.Edges is not [var forward, var backward] || forward.Edge != backward.Edge || forward.IsReversed == backward.IsReversed)
                return null;
            var cavity = body.Faces.Length > 1;
            if (cavity ? !IsFixedSphericalVoid(id, support, sphere, forward.Edge, orientations) :
                !body.TryCertifyOutwardPrimitive(new BrepPrimitiveTemplate.Sphere(sphere.Frame, sphere.Radius), out _))
                return null;

            // A nominal meridian chord sets the interior target. Bound the requested interior resolution independently of the held edge.
            var divisions = Math.Min(curvedEdgeSegments, 32);
            var halfChordAngle = Math.Sin(Math.PI / (4 * divisions));
            var chord = Math.Max(double.Epsilon, sphere.Radius * (2 * halfChordAngle * halfChordAngle));
            var options = cavity ? new BrepTessellationOptions(chord) { MaximumInteriorPointsPerFace = 20_000 } :
                new BrepTessellationOptions(chord);
            Point3d? voidCenter = cavity ? sphere.Frame.Origin : null;
            return (options, voidCenter);
        }

        private bool IsFixedSphericalVoid(BrepFaceId id, BrepFace support, SphereFaceLabel sphere, BrepEdgeId seam, int[] orientations)
        {
            if (curvedEdgeSegments is < 3 or > 512 ||
                (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (7, 13, 10) ||
                (body.Shells.Length, body.Regions.Length) != (4, 3) || body.GetMaterialCensus() != (1, 1) || !body.IsManifoldSolid ||
                support.Surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 5 } surface ||
                support.Loops is not [var sphereLoop] ||
                support.ProceduralBlend is not null || support.ProceduralSweep is not null || support.DraftedSurface is not null ||
                Math.Abs(orientations[id.Index]) != 1 ||
                body.GetEdge(seam) is not { CurveLabel: Circle3d, StartVertex: { } first, EndVertex: { } last } meridian ||
                first == last || meridian.Curve is not (Circle3d or CircularArc3d or BSplineCurve { Degree: 2, ControlPoints.Length: <= 9 } or
                    HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: <= 9 }))
                return false;
            var boundary = body.GetLoop(sphereLoop);
            for (var i = 0; i < boundary.TrimCount; i++)
            {
                var curve = boundary.GetTrim(i).ParameterCurve;
                if (curve is BoundedUvCurve window)
                    curve = window.Source;
                if (curve is not (Line3d or LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 } or
                    HomogeneousBSplineCurve { Degree: 1, ControlPoints.Length: 2 } or BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } or
                    HomogeneousBSplineCurve2d { Degree: 1, ControlPoints.Length: 2 }))
                    return false;
            }
            if (!HasFixedSphereVoidClearance(id, first, last, sphere, orientations))
                return false;

            bool? materialSide = null;
            bool? voidSide = null;
            foreach (var shell in body.Shells)
            {
                foreach (var use in shell.Faces)
                {
                    if (use.Face != id)
                        continue;
                    var region = body.GetRegion(shell.Region);
                    if (region.IsExterior || shell.Faces.Length != 1 || shell.Vertex is not null || !shell.WireEdges.IsEmpty)
                        return false;
                    if (region.IsVoid)
                    {
                        if (voidSide.HasValue || region.Shells.Length != 1)
                            return false;
                        voidSide = use.IsReversed;
                    }
                    else
                    {
                        if (materialSide.HasValue || region.Shells.Length != 2)
                            return false;
                        materialSide = use.IsReversed;
                    }
                }
            }
            if (materialSide is not { } material || voidSide is not { } enclosedVoid || material == enclosedVoid ||
                (orientations[id.Index] > 0) != material)
                return false;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var uses = body.GetRadialEdgeUses(new(i));
                if (uses is not [var a, var b] || (a.Face == b.Face) != (i == seam.Index) ||
                    Math.Abs(orientations[a.Face.Index]) != 1 || Math.Abs(orientations[b.Face.Index]) != 1 ||
                    (a.IsUpper ^ (orientations[a.Face.Index] < 0)) == (b.IsUpper ^ (orientations[b.Face.Index] < 0)))
                    return false;
            }
            var lift = body.Tolerance;
            if (support.Tolerance > 0)
                lift = Math.Min(lift, support.Tolerance);
            if (meridian.Tolerance > 0)
                lift = Math.Min(lift, meridian.Tolerance);
            if (!(lift > 0 && double.IsFinite(lift)) || !body.TryBoundEdgeTrimGap(seam, lift, out _))
                return false;

            // The regular chart and the material use must give the cavity an inward radial normal.
            var uv = surface.ActiveSurfaceBounds.Midpoint;
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            var radial = du.Cross(dv).Dot(point.OffsetFrom(sphere.Frame.Origin));
            return double.IsFinite(radial) && (material ? radial < 0 : radial > 0);
        }

        private bool HasFixedSphereVoidClearance(BrepFaceId cavity, BrepVertexId firstPole, BrepVertexId lastPole,
            SphereFaceLabel sphere, int[] orientations)
        {
            var bounds = Bounds3d.Empty;
            for (var i = 0; i < body.Vertices.Length; i++)
                if (i != firstPole.Index && i != lastPole.Index)
                    bounds = bounds.Include(body.Vertices[i].Point);
            var width = bounds.Max.OffsetFrom(bounds.Min);
            if (!(width.IsFinite && width.X > 0 && width.Y > 0 && width.Z > 0))
                return false;
            Span<int> corners = stackalloc int[10];
            corners.Fill(-1);
            var cornerMask = 0;
            for (var i = 0; i < corners.Length; i++)
            {
                if (i == firstPole.Index || i == lastPole.Index)
                    continue;
                var point = body.Vertices[i].Point;
                var x = End(point.X, bounds.Min.X, bounds.Max.X, 1);
                var y = End(point.Y, bounds.Min.Y, bounds.Max.Y, 2);
                var z = End(point.Z, bounds.Min.Z, bounds.Max.Z, 4);
                if (x < 0 || y < 0 || z < 0)
                    return false;
                var corner = x | y | z;
                if ((cornerMask & (1 << corner)) != 0)
                    return false;
                cornerMask |= 1 << corner;
                corners[i] = corner;
            }
            if (cornerMask != byte.MaxValue)
                return false;

            var sides = 0;
            for (var i = 0; i < body.Faces.Length; i++)
            {
                if (i == cavity.Index)
                    continue;
                if (Math.Abs(orientations[i]) != 1 || body.Faces[i] is not { Plane: { } plane, Loops: [var loopId] } ||
                    body.GetLoop(loopId) is not { TrimCount: 4, Edges.Length: 4 } loop)
                    return false;
                var u = plane.AxisU;
                var v = plane.AxisV;
                var axis = u.X == 0 && v.X == 0 ? 0 : u.Y == 0 && v.Y == 0 ? 1 : u.Z == 0 && v.Z == 0 ? 2 : -1;
                if (axis < 0)
                    return false;
                var normal = new RoundedVector3d(u).Cross(new RoundedVector3d(v));
                var component = axis == 0 ? normal.X : axis == 1 ? normal.Y : normal.Z;
                if (!(component.Low > 0 || component.High < 0))
                    return false;
                var upper = (component.Low > 0) != (orientations[i] < 0);
                var side = 1 << (2 * axis + (upper ? 1 : 0));
                var level = Coordinate(upper ? bounds.Max : bounds.Min, axis);
                if ((sides & side) != 0 || Coordinate(plane.Origin, axis) != level)
                    return false;
                sides |= side;

                // With an exact cardinal outward normal, these directed differences enclose the normal clearance.
                var center = Coordinate(sphere.Frame.Origin, axis);
                var distance = upper ? ((RoundedInterval)level).TightSubtract(center) : ((RoundedInterval)center).TightSubtract(level);
                if (!(distance.TightSubtract(sphere.Radius).Low > 0))
                    return false;

                var faceCorners = 0;
                BrepVertexId? start = null;
                BrepVertexId? previous = null;
                var planeBit = 1 << axis;
                var planeValue = upper ? planeBit : 0;
                foreach (var use in loop.Edges)
                {
                    var edge = body.GetEdge(use.Edge);
                    if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || !IsAffineSegment(edge.Curve) ||
                        edge.Curve.Evaluate(edge.Interval.Min) != body.GetVertex(a).Point ||
                        edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left) != body.GetVertex(b).Point)
                        return false;
                    if (use.IsReversed)
                        (a, b) = (b, a);
                    var from = corners[a.Index];
                    var to = corners[b.Index];
                    if (from < 0 || to < 0 || (from ^ to) is not (1 or 2 or 4) ||
                        (from & planeBit) != planeValue || (to & planeBit) != planeValue ||
                        (faceCorners & (1 << from)) != 0 || previous is { } tail && a != tail)
                        return false;
                    faceCorners |= 1 << from;
                    start ??= a;
                    previous = b;
                }
                if (previous != start)
                    return false;
            }
            return sides == 0b11_1111;

            static int End(double value, double minimum, double maximum, int bit) =>
                value == minimum ? 0 : value == maximum ? bit : -1;

            static double Coordinate(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
        }

        private bool HasSphericalFacetOrientation(Point3d center, List<int> vertices,
            PlanarTriangulation.ChartTriangle[] triangles, bool reverse, bool outward)
        {
            foreach (var (first, second, third) in triangles)
            {
                var a = CoincidentRoot(vertices[first]);
                var b = CoincidentRoot(vertices[second]);
                var c = CoincidentRoot(vertices[third]);
                if (a == b || b == c || c == a)
                    continue;
                var p = Held(a);
                var signed = Held(b).OffsetFrom(p).Cross(Held(c).OffsetFrom(p)).Dot(p.OffsetFrom(center));
                signed = reverse ? -signed : signed;
                if (!(double.IsFinite(signed) && (outward ? signed > 0 : signed < 0)))
                    return false;
            }
            return true;

            Point3d Held(int index)
            {
                var point = _vertices[index];
                return new(point.X, point.Y, point.Z);
            }
        }

        private bool TryReadWholeSphereSeam(BrepFace support, BrepFaceId face, BrepLoopId loop, PeriodicFaceChart periodic,
            List<Point2d> points, List<int> vertices, int[] ring, ChartSpan?[] spans,
            IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, double chordTolerance,
            [NotNullWhen(true)] out SurfaceChartPoles? poles, out int[] weldedRing)
        {
            poles = null;
            weldedRing = [];
            if (support.SurfaceLabel is not SphereFaceLabel sphere || (periodic.UPeriod > 0) == (periodic.VPeriod > 0))
                return false;

            var surface = support.Surface;
            var alongU = periodic.UPeriod > 0;
            if (surface is not { DegreeU: 2, DegreeV: 2 } ||
                (alongU ? (surface.ControlPointCountU, surface.ControlPointCountV) : (surface.ControlPointCountV, surface.ControlPointCountU)) != (9, 5))
                return false;

            var authored = body.GetLoop(loop);
            if (authored is not { Vertex: null, TrimCount: 4 } ||
                authored.Edges is not [var forward, var backward] || forward.Edge != backward.Edge || forward.IsReversed == backward.IsReversed)
                return false;
            var uses = body.GetRadialEdgeUses(forward.Edge);
            if (uses is not [var firstUse, var secondUse] || firstUse.Face != face || secondUse.Face != face || firstUse.IsUpper == secondUse.IsUpper)
                return false;
            var seam = body.GetEdge(forward.Edge);
            if (seam.StartVertex is not { } north || seam.EndVertex is not { } south || north == south)
                return false;
            var firstVertex = _topologicalVertices[north.Index];
            var secondVertex = _topologicalVertices[south.Index];
            if (firstVertex < 0 || secondVertex < 0)
                return false;

            var domain = surface.ActiveSurfaceBounds;
            var across = alongU ? domain.V : domain.U;
            var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
            var tolerance = SurfaceChartPoles.BoundaryTolerance(body, support);
            var spherical = new SphereSurface3d(sphere.Frame, sphere.Radius);
            if (!surface.LiesOnAnalyticSupport(spherical))
                return false;
            var firstPole = body.GetVertex(north).Point.OffsetFrom(sphere.Frame.Origin);
            var secondPole = body.GetVertex(south).Point.OffsetFrom(sphere.Frame.Origin);
            if (!(tolerance < sphere.Radius / 8 &&
                  Math.Abs(firstPole.Length - sphere.Radius) <= tolerance &&
                  Math.Abs(secondPole.Length - sphere.Radius) <= tolerance &&
                  firstPole.Add(secondPole).Length <= tolerance))
                return false;

            var detector = new SurfaceChartPoles(surface, periodic, tolerance, allowRoundoff: true);
            var collapsed = detector.BindReach(chordTolerance, poleCandidates);
            var firstRoot = CoincidentRoot(firstVertex);
            var secondRoot = CoincidentRoot(secondVertex);
            var sampleSpans = _edges[forward.Edge.Index].Vertices.Length - 1;
            var firstCopies = new Dictionary<int, int>();
            var paired = new HashSet<int>();
            var collapsedRows = new HashSet<double>();
            var remove = new HashSet<int>();
            for (var i = 0; i < ring.Length; i++)
            {
                var next = (i + 1) % ring.Length;
                var (a, b) = (ring[i], ring[next]);
                if (spans[i] is not { } span)
                {
                    var row = alongU ? points[a].Y : points[a].X;
                    var root = Root(a);
                    if ((row != across.Min && row != across.Max) || !collapsedRows.Add(row) ||
                        (root != firstRoot && root != secondRoot) || root != Root(b) ||
                        !IsWholePeriodPair(points[a], points[b], domain, periodic) ||
                        !collapsed(points[a], axis) || !collapsed(points[b], axis))
                        return false;
                    remove.Add(next);
                    continue;
                }

                var segment = span.Edge.Start;
                if (span.Edge.Edge != forward.Edge.Index || (uint)segment >= (uint)sampleSpans)
                    return false;
                if (firstCopies.TryAdd(segment, i))
                    continue;
                var j = firstCopies[segment];
                if (!paired.Add(segment) || spans[j]!.Value.IsReversed == span.IsReversed ||
                    !Opposite(a, ring[(j + 1) % ring.Length]) || !Opposite(b, ring[j]))
                    return false;
            }

            if (collapsedRows.Count != 2 || sampleSpans <= 0 || paired.Count != sampleSpans || firstCopies.Count != sampleSpans ||
                detector.FirstRefusal is not null)
                return false;
            weldedRing = ring.Where((_, index) => !remove.Contains(index)).ToArray();
            poles = detector;
            return true;

            int Root(int index) => CoincidentRoot(vertices[index]);
            bool Opposite(int a, int b) => Root(a) == Root(b) && IsWholePeriodPair(points[a], points[b], domain, periodic);
        }
    }
}
