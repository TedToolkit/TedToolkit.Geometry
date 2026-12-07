// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the endpoint fit and single-sector choice in topology/proto_topology/p2/imprint_ends.rs and topology/face/p4.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (BSplineCurve Curve, double EdgeTolerance)? FitSectionEndpoints(BrepFace face, BrepEdge section, BrepVertexId start,
        BrepVertexId end, BSplineCurve trim, double resolution, double tolerance, CancellationToken cancellationToken)
    {
        if (!trim.IsClamped || trim.ControlPoints.Length < 2)
            return null;
        foreach (var weight in trim.Weights)
            if (!(weight > 0))
                return null;

        var domain = face.Surface.ActiveSurfaceBounds;
        var controls = trim.ControlPoints;
        var first = FindBoundaryPoint(start, controls[0], out var uniqueFirst);
        var last = FindBoundaryPoint(end, controls[^1], out var uniqueLast);
        if (first == controls[0] && last == controls[^1])
            return null;

        var window = Bounds2d.Empty.Include(new(first.X, first.Y)).Include(new(last.X, last.Y));
        foreach (var p in controls)
            window = window.Include(new(p.X, p.Y));
        var proof = new SurfaceDropBoundaryRepair(face.Surface, domain, cancellationToken);
        if (!proof.TryBoundPartials(new(domain.U.Clamp(window.Min.X), domain.U.Clamp(window.Max.X)),
                new(domain.V.Clamp(window.Min.Y), domain.V.Clamp(window.Max.Y)), out var slope))
            return null;

        // Positive spline basis functions bound the UV difference by the changed control coordinates.
        var u = Math.Max(Delta(first.X, controls[0].X), Delta(last.X, controls[^1].X));
        var v = Math.Max(Delta(first.Y, controls[0].Y), Delta(last.Y, controls[^1].Y));
        var bound = ((Interval)u * slope.X + (Interval)v * slope.Y).High;
        var limit = Math.Max(tolerance, section.Tolerance);
        var roundoffOnly = bound <= tolerance / 16;

        // The native editor uses the sole sector of a known vertex. Keep our explicit loop closed
        // by moving its UV endpoint only when the recorded vertex and edge zones cover the result.
        if (!roundoffOnly &&
            (!CoversEndpoint(start, first != controls[0], uniqueFirst, section.Interval.Min, SplineKnotSide.Right) ||
            !CoversEndpoint(end, last != controls[^1], uniqueLast, section.Interval.Max, SplineKnotSide.Left)))
            return null;
        var adjusted = controls.ToArray();
        adjusted[0] = first;
        adjusted[^1] = last;
        var fitted = BSplineCurve.FromControlNet(trim.Degree, adjusted, trim.Knots, trim.Weights);
        if (roundoffOnly)
            return (fitted, ((Interval)limit + bound).High);
        var spatial = section.Curve is Line3d or LineSegment3d
            ? BrepCurveGeometry.ReadExactAffineSpline(section.Curve, section.Interval)!.Reparameterize(section.Interval)
            : section.Curve;
        return spatial.TryBoundLiftGap(fitted, face.Surface, out var gap, section.Interval, sufficientBound: limit,
            cancellationToken: cancellationToken) && gap <= limit ? (fitted, limit) : null;

        static double Delta(double a, double b) => ((Interval)a).TightSubtract(b).Magnitude;

        bool CoversEndpoint(BrepVertexId id, bool changed, bool unique, double parameter, SplineKnotSide side)
        {
            if (!changed)
                return true;
            var vertex = GetVertex(id);
            if (!unique || !(vertex.Tolerance > 0))
                return false;
            var point = section.Curve.Evaluate(parameter, side);
            var roundoff = CertifiedGeometry.Gamma(8) * (point.OffsetFrom(default).Length + vertex.Point.OffsetFrom(default).Length);
            return point.OffsetFrom(vertex.Point).Length + roundoff <= vertex.Tolerance;
        }

        Point3d FindBoundaryPoint(BrepVertexId vertex, Point3d point, out bool unique)
        {
            unique = false;
            Point3d? match = null;
            var best = double.PositiveInfinity;
            var isInChart = domain.Contains(new Point2d(point.X, point.Y));
            var sectors = 0;
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                if (loop.Vertex == vertex)
                    return point;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var boundary = loop.GetTrim(i);
                    var atStart = boundary.Edge is { } edge
                        ? boundary.IsReversed ? GetEdge(edge).EndVertex : GetEdge(edge).StartVertex
                        : boundary.SingularVertex;
                    if (atStart != vertex)
                        continue;
                    sectors++;
                    var curve = boundary.ParameterCurve;
                    var uv = boundary.IsReversed ? curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left) : curve.Evaluate(curve.DomainStart);
                    var gap = double.Hypot(uv.X - point.X, uv.Y - point.Y);
                    // Even a rounded endpoint can cut a spurious interval outside the natural chart
                    // when its trace approaches a chart side at a shallow angle.
                    if (gap <= resolution * 8 && isInChart)
                        return point;
                    if (!domain.Contains(new Point2d(uv.X, uv.Y)))
                        continue;
                    if (gap + resolution < best)
                    {
                        best = gap;
                        match = new(uv.X, uv.Y, 0);
                    }
                    else if (Math.Abs(gap - best) <= resolution)
                        match = null;
                }
            }
            unique = sectors == 1;
            return match ?? point;
        }
    }
}
