// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts retention of existing seam intervals in topology/face/p4.rs and intersect/curve_class/p6.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryPlaceCoincidentSeamEdges(BrepFaceId id, BrepFace face, SurfaceParameterAxis axis, bool deferTransverseSeam,
        out Brep body, out Dictionary<BrepEdgeId, ParameterInterval> coincident, CancellationToken cancellationToken)
    {
        body = this;
        coincident = [];
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var fixedU = axis == SurfaceParameterAxis.U;
        var wrap = fixedU ? domain.U : domain.V;
        var vary = fixedU ? domain.V : domain.U;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var slack = resolution * 8;
        BSplineCurve? lower = null;
        BSplineCurve? upper = null;
        BrepLoop[]? loops = null;
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            BrepTrim[]? trims = null;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } idEdge)
                    continue;
                var edge = GetEdge(idEdge);
                if (edge.Interval.Length <= 0)
                    continue;
                var uv = trim.ParameterCurve;
                var authored = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                var spline = BSplineSurface.ProjectToUvPlane(BrepCurveGeometry.ToBoundedSpline(uv, authored, resolution));
                var first = spline.Evaluate(spline.DomainStart);
                var last = spline.Evaluate(spline.DomainEnd, SplineKnotSide.Left);
                var fixedFirst = fixedU ? first.X : first.Y;
                var fixedLast = fixedU ? last.X : last.Y;
                var turn = Math.Round((fixedFirst - wrap.Min) / wrap.Length);
                var seamCoordinate = Math.FusedMultiplyAdd(turn, wrap.Length, wrap.Min);
                if (Math.Abs(fixedFirst - seamCoordinate) > slack || Math.Abs(fixedLast - seamCoordinate) > slack)
                    continue;

                var from = fixedU ? first.Y : first.X;
                var to = fixedU ? last.Y : last.X;
                var span = new ParameterInterval(from, to);
                if (span.Length <= slack || !spline.FitsAlignedCurve(new BSplineCurve(1,
                        [InChart(seamCoordinate, from), InChart(seamCoordinate, to)],
                        [spline.DomainStart, spline.DomainStart, spline.DomainEnd, spline.DomainEnd]), resolution))
                    continue;
                var alongSeam = (to > from) != trim.IsReversed;
                // The retained material lies to the left of the oriented boundary.
                var useUpper = alongSeam == fixedU;
                var side = useUpper ? wrap.Max : wrap.Min;
                var iso = useUpper ? upper ??= IsoAt(side) : lower ??= IsoAt(side);
                var guide = vary.Contains(span.Min) && vary.Contains(span.Max) ? iso.Extract(span) :
                    deferTransverseSeam ? LiftPeriodicIsoCurve(iso, vary, span) : null;
                if (guide is null)
                    continue;
                if (from > to)
                    guide = guide.Reverse();
                var spatial = edge.Curve switch
                {
                    BSplineCurve cartesian => cartesian.Extract(edge.Interval),
                    HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var cartesian) => cartesian.Extract(edge.Interval),
                    Line3d or LineSegment3d or Polyline3d => BrepCurveGeometry.ToBoundedSpline(edge, 0),
                    _ => null
                };
                if (spatial is null || !spatial.FitsAlignedCurve(guide, Math.Max(Tolerance, edge.Tolerance)))
                    continue;
                if (!coincident.TryAdd(idEdge, span) && coincident[idEdge] != span)
                    return false;

                var points = spline.ControlPoints.ToArray();
                for (var k = 0; k < points.Length; k++)
                    points[k] = InChart(side, fixedU ? points[k].Y : points[k].X);
                if (points.AsSpan().SequenceEqual(spline.ControlPoints))
                    continue;
                trims ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                var placed = BSplineCurve.FromControlNet(spline.Degree, points, spline.Knots, spline.Weights).Reparameterize(authored);
                trims[i] = trim with { ParameterCurve = placed };
            }

            if (trims is null)
                continue;
            for (var i = 0; i < _faces.Length; i++)
                if (i != id.Index && _faces[i].Loops.Contains(loopId))
                    return false;
            loops ??= (BrepLoop[])_loops.Clone();
            loops[loopId.Index] = new(trims, loop.Vertex);
        }
        if (loops is not null)
            body = new(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return coincident.Count > 0;

        Point3d InChart(double coordinate, double along) => fixedU ? new(coordinate, along, 0) : new(along, coordinate, 0);
        BSplineCurve IsoAt(double coordinate) => fixedU ? surface.CreateIsoCurveAtU(coordinate) : surface.CreateIsoCurveAtV(coordinate);
    }
}
