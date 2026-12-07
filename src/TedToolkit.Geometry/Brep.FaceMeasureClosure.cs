// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts gap_closure in mass/integrator/properties.rs for affine planes and straight boundary rails.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed partial class FaceIntegration
    {
        private readonly (Brep Body, BrepFace Face)? _closureBoundary;

        private readonly record struct ClosureEnds(Point2d UvStart, Point2d UvEnd,
            Vector3d LiftStart, Vector3d LiftEnd, Vector3d EdgeStart, Vector3d EdgeEnd, Vector3d Corner);

        private void IntegrateBoundaryClosure(Brep body, BrepFace face)
        {
            var trimOffset = 0;
            foreach (var id in face.Loops)
            {
                var loop = body.GetLoop(id);
                var start = trimOffset;
                trimOffset += loop.TrimCount;
                if (loop.TrimCount == 0)
                    continue;

                if (face.Plane is not { } plane || !TryIntegrateAffineClosure(body, loop, plane, start))
                    IntegrateCurvedClosure(body, loop, face.Plane, start);
            }
        }

        private bool TryIntegrateAffineClosure(Brep body, BrepLoop loop, PlanarSurface3d plane, int trimOffset)
        {
            var sides = new ClosureEnds[loop.TrimCount];
            for (var i = 0; i < sides.Length; i++)
            {
                var trim = loop.GetTrim(i);
                var uv = _trims[trimOffset + i].Curve;
                if (uv.Degree != 1 || uv.ControlPoints.Length != 2 || !uv.IsClamped ||
                    !TryReadAffineClosureSide(body, trim, uv, plane, out sides[i]))
                    return false;
            }
            for (var i = 0; i < sides.Length; i++)
            {
                var side = sides[i];
                var next = sides[(i + 1) % sides.Length];
                IntegrateClosurePolygon([side.LiftStart, side.EdgeStart, side.EdgeEnd, side.LiftEnd]);
                if (side.UvEnd != next.UvStart)
                    IntegrateClosingUvSegment(side.UvEnd, next.UvStart);
                IntegrateClosurePolygon([side.LiftEnd, side.EdgeEnd, next.Corner, next.EdgeStart, next.LiftStart]);
            }
            return true;
        }

        private bool TryReadAffineClosureSide(Brep body, BrepTrim trim, BSplineCurve uv, PlanarSurface3d plane,
            out ClosureEnds side)
        {
            side = default;
            var start = uv.ControlPoints[trim.IsReversed ? 1 : 0];
            var end = uv.ControlPoints[trim.IsReversed ? 0 : 1];
            Vector3d edgeStart;
            Vector3d edgeEnd;
            Vector3d corner;
            if (trim.Edge is { } id)
            {
                var edge = body.GetEdge(id);
                if (edge.Curve is not (LineSegment3d or Line3d or BSplineCurve { Degree: 1, IsClamped: true, ControlPoints.Length: 2 }) ||
                    (trim.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } vertex)
                    return false;
                edgeStart = Normalize(edge.Curve.Evaluate(trim.IsReversed ? edge.Interval.Max : edge.Interval.Min));
                edgeEnd = Normalize(edge.Curve.Evaluate(trim.IsReversed ? edge.Interval.Min : edge.Interval.Max));
                corner = Normalize(body.GetVertex(vertex).Point);
            }
            else if (trim.SingularVertex is { } vertex)
                edgeStart = edgeEnd = corner = Normalize(body.GetVertex(vertex).Point);
            else
                return false;
            side = new(new(start.X, start.Y), new(end.X, end.Y), Normalize(plane.Evaluate(start.X, start.Y)),
                Normalize(plane.Evaluate(end.X, end.Y)), edgeStart, edgeEnd, corner);
            return true;
        }

        private Vector3d Normalize(Point3d point) => point.OffsetFrom(_origin).Divide(_scale);

        private BSplineCurve IntegrateClosingUvSegment(Point2d start, Point2d end)
        {
            var segment = new LineSegment3d(new(start.X, start.Y, 0), new(end.X, end.Y, 0)).ToBSplineCurve();
            IntegrateTrim(segment, -1);
            return segment;
        }

        private void IntegrateClosurePolygon(ReadOnlySpan<Vector3d> corners)
        {
            var center = default(Vector3d);
            foreach (var corner in corners)
                center = center.Add(corner);
            center = center.Divide(corners.Length);
            for (var i = 0; i < corners.Length; i++)
                IntegrateClosureTriangle(center, corners[i], corners[(i + 1) % corners.Length]);
        }

        private void IntegrateClosureTriangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var ab = b.Subtract(a);
            var ac = c.Subtract(a);
            var normal = ab.Cross(ac);
            if (normal.Z == 0)
                return;
            if (_integral == FaceIntegral.Volume)
            {
                _total[0].Add(normal.Z * (a.Z + b.Z + c.Z) / 6);
                return;
            }

            // Map a square to the triangle. Three Gauss points per axis integrate all volume moments.
            ReadOnlySpan<double> nodes = [.1127016653792583, .5, .8872983346207417];
            ReadOnlySpan<double> weights = [5d / 18, 4d / 9, 5d / 18];
            Span<double> density = stackalloc double[_total.Length];
            for (var u = 0; u < nodes.Length; u++)
            {
                var remaining = 1 - nodes[u];
                var basePoint = a.Add(ab.Scale(nodes[u]));
                for (var v = 0; v < nodes.Length; v++)
                {
                    var point = basePoint.Add(ac.Scale(remaining * nodes[v]));
                    EvaluateMassDensity(point, normal.Scale(remaining * weights[u] * weights[v]), density);
                    for (var component = 1; component < _total.Length; component++)
                        _total[component].Add(density[component]);
                }
            }
        }
    }
}
