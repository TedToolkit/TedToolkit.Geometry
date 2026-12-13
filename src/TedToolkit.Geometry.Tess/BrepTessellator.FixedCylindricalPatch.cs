// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the held-boundary cylindrical patch fill in solidcore-tess/src/mesher/mod.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool TryFillFixedCylindricalPatch(BrepFaceId id, BrepFace face, BrepLoopId loopId, bool reverse)
        {
            if (face is not { SurfaceLabel: CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } cylinder,
                    ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
                face.Surface is not { DegreeU: 2, DegreeV: 1 } surface ||
                body.GetLoop(loopId) is not { Vertex: null, TrimCount: 3, Edges.Length: 3 })
                return false;
            var chart = face.ModeledDomain ?? surface.ActiveSurfaceBounds;
            var authored = face.NurbsForm.ActiveSurfaceBounds;
            var uRoundoff = SurfaceChartPoles.BoundedEndpointRoundoff(chart.U);
            var joinU = JoinRoundoff(chart.U, authored.U);
            var joinV = JoinRoundoff(chart.V, authored.V);
            if (!(chart.Width > 0 && chart.Height > 0 && double.IsFinite(chart.Width) && double.IsFinite(chart.Height)) ||
                !surface.ActiveSurfaceBounds.Contains(chart.Min) || !surface.ActiveSurfaceBounds.Contains(chart.Max) ||
                !HasOneAngularSpan(surface.KnotsU) || !surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                return false;
            var middle = chart.Midpoint;
            var (point, tangentU, tangentV) = surface.EvaluateWithDerivatives(middle.X, middle.Y);
            if (!Radial(point).TryNormalizeDirection(out var direction) ||
                !SurfaceIntersections.CertifyInjectiveProjection(surface, chart, direction))
                return false;
            var normalSign = tangentU.Cross(tangentV).Dot(direction);
            if (!double.IsFinite(normalSign) || normalSign == 0)
                return false;

            var rows = new (Node[] Samples, double Reach)[3];
            var uses = new HashSet<BrepEdgeId>();
            var sides = 0;
            var rim = -1;
            var reach = SurfaceChartPoles.BoundaryTolerance(body, face);
            if (body.Tolerance > 0)
                reach = Math.Min(reach, body.Tolerance);
            if (face.Tolerance > 0)
                reach = Math.Min(reach, face.Tolerance);
            if (!(reach > 0 && reach < cylinder.Radius / 8))
                return false;

            for (var i = 0; i < rows.Length; i++)
            {
                var trim = body.GetLoopTrim(new(id, false), loopId, i);
                if (trim is not { Edge: { } edgeId, SingularVertex: null } || !uses.Add(edgeId))
                    return false;
                var edge = body.GetEdge(edgeId);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                    !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not { IsClamped: true } guide)
                    return false;

                var side = ReadSide(edge, guide);
                if (side == 0 || (sides & side) != 0)
                    return false;
                sides |= side;
                if (side == 1)
                    rim = i;

                var trimReach = edge.Tolerance > 0 ? Math.Min(reach, edge.Tolerance) : reach;
                var nodes = ReadBoundary(id, trim, allowCollapsed: false, useSharedEdgeClock: true);
                for (var j = 0; j < nodes.Length; j++)
                {
                    var uv = SurfaceChartPoles.ClampEndpointRoundoff(nodes[j].Uv, chart);
                    if (!chart.Contains(uv) || !FitsHeldSample(uv, nodes[j].Vertex, trimReach))
                        return false;
                    nodes[j] = nodes[j] with { Uv = uv };
                }
                rows[i] = (nodes, trimReach);
            }

            var points = new List<Point2d>();
            var vertices = new List<int>();
            var near = Radial(Held(rows[rim].Samples[0].Vertex));
            for (var i = 0; i < rows.Length; i++)
            {
                var (incoming, incomingReach) = rows[i];
                var (outgoing, outgoingReach) = rows[(i + 1) % rows.Length];
                var end = incoming[^1];
                var next = outgoing[0];
                if (end.Vertex != next.Vertex || Math.Abs(end.Uv.X - next.Uv.X) > joinU ||
                    Math.Abs(end.Uv.Y - next.Uv.Y) > joinV || !FitsHeldSample(next.Uv, end.Vertex, Math.Min(incomingReach, outgoingReach)))
                    return false;

                // The outgoing chart representative also fits the incoming edge's held point.
                for (var j = 0; j < incoming.Length - 1; j++)
                {
                    var node = incoming[j];
                    if (!(near.Dot(Radial(Held(node.Vertex))) > 0))
                        return false;
                    points.Add(node.Uv);
                    vertices.Add(node.Vertex);
                }
            }

            if (vertices.Distinct().Count() != vertices.Count || points.Distinct().Count() != points.Count)
                return false;
            var ring = Enumerable.Range(0, vertices.Count).ToArray();
            if (PlanarTriangulation.Triangulate(points, [ring]) is not { } triangles ||
                !HasWeldedPeriodicIncidence(ring, vertices, triangles))
                return false;

            var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
            var axisSquared = axis.Dot(axis);
            var center = new RoundedVector3d(cylinder.Frame.Origin);
            foreach (var (a, b, c) in triangles)
            {
                var (p, q, r) = (points[a], points[b], points[c]);
                var uvArea = (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
                var first = new RoundedVector3d(Held(vertices[a]));
                var second = new RoundedVector3d(Held(vertices[b]));
                var third = new RoundedVector3d(Held(vertices[c]));
                var normal = (second - first).Cross(third - first);
                // The projected axial offset is affine over the spatial facet, so all corners bound its winding.
                if (!(uvArea > 0 && double.IsFinite(uvArea)) || !FacesRadially(normal, first) ||
                    !FacesRadially(normal, second) || !FacesRadially(normal, third))
                    return false;
            }
            foreach (var (a, b, c) in triangles)
                Triangle(id, reverse, new(points[a], vertices[a]), new(points[b], vertices[b]), new(points[c], vertices[c]));
            return true;

            // Each trim can accumulate roundoff against the original chart before the surface is clipped.
            static double JoinRoundoff(ParameterInterval modeled, ParameterInterval original) =>
                Math.Min(Math.ScaleB(modeled.Length, -10), SurfaceChartPoles.BoundedEndpointRoundoff(original, 2));

            bool FacesRadially(RoundedVector3d normal, RoundedVector3d vertex)
            {
                var offset = vertex - center;
                var radial = offset * axisSquared - axis * offset.Dot(axis);
                var signed = normal.Dot(radial);
                return normalSign > 0 ? signed.Low > 0 : signed.High < 0;
            }

            int ReadSide(BrepEdge edge, BSplineCurve guide)
            {
                var controls = guide.ControlPoints;
                var weights = guide.Weights;
                if (guide.Degree == 1 && controls.Length == 2 &&
                    (weights.IsEmpty || weights[0] > 0 && weights[0] == weights[1]))
                {
                    if (controls[0].Y == controls[1].Y && controls[0].X != controls[1].X &&
                        edge.CurveLabel is Circle3d circle && Math.Abs(circle.Radius - cylinder.Radius) <= reach &&
                        circle.Center.OffsetFrom(cylinder.Frame.Origin).Cross(cylinder.Frame.ZAxis).Length <= reach &&
                        circle.Frame.ZAxis.Cross(cylinder.Frame.ZAxis).Length * cylinder.Radius <= reach)
                        return 1;
                    if (controls[0].X == controls[1].X && controls[0].Y != controls[1].Y && IsAffineSegment(edge.Curve))
                        return 2;
                }
                if (guide.Degree != 4 || controls.Length != 5 || weights.IsEmpty)
                    return 0;
                // Ordered Cartesian controls with positive weights make the single rational span monotone in both axes.
                var increasingU = controls[0].X < controls[^1].X;
                var increasingV = controls[0].Y < controls[^1].Y;
                for (var i = 0; i < controls.Length; i++)
                    if (!(weights[i] > 0) || i > 0 &&
                        (!(increasingU ? controls[i - 1].X < controls[i].X : controls[i - 1].X > controls[i].X) ||
                         !(increasingV ? controls[i - 1].Y < controls[i].Y : controls[i - 1].Y > controls[i].Y)))
                        return 0;
                return 4;
            }

            bool HasOneAngularSpan(ReadOnlySpan<double> knots)
            {
                var spans = 0;
                for (var i = 1; i < knots.Length; i++)
                    if (Math.Min(knots[i], chart.Max.X) - Math.Max(knots[i - 1], chart.Min.X) > uRoundoff)
                        spans++;
                return spans == 1;
            }

            bool FitsHeldSample(Point2d uv, int index, double tolerance)
            {
                if (!surface.TryGetPointBounds(uv, out var bounds))
                    return false;
                var lift = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X), new(bounds.Min.Y, bounds.Max.Y),
                    new(bounds.Min.Z, bounds.Max.Z));
                return (lift - new RoundedVector3d(Held(index))).ScaledLength().High <= tolerance;
            }

            Point3d Held(int index)
            {
                var point = _vertices[index];
                return new(point.X, point.Y, point.Z);
            }

            Vector3d Radial(Point3d point)
            {
                var offset = point.OffsetFrom(cylinder.Frame.Origin);
                var axis = cylinder.Frame.ZAxis;
                return offset.Subtract(axis.Scale(offset.Dot(axis)));
            }
        }
    }
}
