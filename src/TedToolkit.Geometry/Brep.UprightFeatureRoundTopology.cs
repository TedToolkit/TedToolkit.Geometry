// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Joins the continued circular wall to the two certified crossings of the retained band.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? AttachUprightRoundWall(BrepFaceId band, Frame3d foot, double radius, double rollRadius, double height,
        RoundFootprintHalf[] sections, double bound, CancellationToken token)
    {
        var label = new CylinderFaceLabel(foot, radius);
        var form = SurfaceSplineForm.Create(label, new(0, Math.Min(-rollRadius, height), Math.Tau, Math.Max(0, height))).Spline;
        var wallUv = new BSplineCurve[2];
        for (var i = 0; i < 2; i++)
        {
            var half = sections[i];
            var offset = i * 2d;
            wallUv[i] = Remap(half.WallUv, p => new(p.X + offset, p.Y, 0));
            if (!half.Spatial.TryBoundLiftGap(wallUv[i], form, out var gap, new(half.Spatial.DomainStart, half.Spatial.DomainEnd),
                resolution: bound / 8, sufficientBound: bound, cancellationToken: token) || !(gap <= bound)) return null;
        }
        var c0 = sections[0].Spatial;
        var c1 = sections[1].Spatial;
        var s0 = c0.Evaluate(c0.DomainStart);
        var s1 = c1.Evaluate(c1.DomainStart);
        var h0 = wallUv[0].Evaluate(c0.DomainStart).Y;
        var upper = form.CreateIsoCurveAtV(height);
        var upperPoint = upper.Evaluate(upper.DomainStart);
        if (s0.OffsetFrom(c1.Evaluate(c1.DomainEnd)).Length > bound || s1.OffsetFrom(c0.Evaluate(c0.DomainEnd)).Length > bound ||
            s0.OffsetFrom(form.Evaluate(0, h0)).Length > bound || !(upperPoint.OffsetFrom(s0).Length > 32 * bound)) return null;
        BrepVertexId v0 = new(_vertices.Length), v1 = new(_vertices.Length + 1), v2 = new(_vertices.Length + 2);
        BrepVertex[] vertices = [.._vertices, new(s0) { Tolerance = 2 * bound }, new(s1) { Tolerance = 2 * bound }, new(upperPoint)];
        var seam = new LineSegment3d(form.Evaluate(0, h0), upperPoint).ToBSplineCurve();
        BrepEdgeId e0 = new(_edges.Length), e1 = new(_edges.Length + 1), seamId = new(_edges.Length + 2), capRim = new(_edges.Length + 3);
        BrepEdge[] edges = [.._edges, Edge(c0, v0, v1, bound), Edge(c1, v1, v0, bound),
            Edge(seam, v0, v2, bound), Edge(upper, v2, v2, bound)];

        var reverseBand = !ReadOutwardFaceUse(band).IsReversed;
        var hole = reverseBand ? new BrepEdgeUse[] { new(e1, true, sections[1].BandUv), new(e0, true, sections[0].BandUv) } :
            [new(e0, false, sections[0].BandUv), new(e1, false, sections[1].BandUv)];
        var seam0 = Line(0, h0, 0, height, seam);
        var seam4 = Line(4, h0, 4, height, seam);
        var high = Line(0, height, 4, height, upper);
        var boss = height > 0;
        var outer = boss ? new BrepEdgeUse[] { new(e0, false, wallUv[0]), new(e1, false, wallUv[1]),
            new(seamId, false, seam4), new(capRim, true, high), new(seamId, true, seam0) } :
            [new(capRim, false, high), new(seamId, true, seam4), new(e1, true, wallUv[1]),
             new(e0, true, wallUv[0]), new(seamId, false, seam0)];
        var capFrame = foot.Translate(foot.ZAxis.Scale(height));
        var capUv = Remap(upper, p =>
        {
            var q = capFrame.ToLocal(p);
            return new(q.X, q.Y, 0);
        });
        BrepLoopId holeId = new(_loops.Length), wallLoop = new(_loops.Length + 1), capLoop = new(_loops.Length + 2);
        BrepLoop[] loops = [.._loops, new(hole), new(outer), new(new BrepEdgeUse[] { new(capRim, false, capUv) })];
        BrepFaceId wallId = new(_faces.Length), capId = new(_faces.Length + 1);
        BrepFace[] faces = [.._faces, new(form, [wallLoop], !boss, surfaceLabel: label),
            new(new PlanarSurface3d(capFrame.Origin, capFrame.XAxis, capFrame.YAxis), new(-radius, -radius, radius, radius), [capLoop])];
        faces[band.Index] = GetFace(band).WithLoops([..GetFace(band).Loops, holeId]);
        var outside = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToList();
        outside.Add(new(wallId, !boss));
        outside.Add(new(capId, false));
        var inside = outside.Select(use => use with { IsReversed = !use.IsReversed }).ToArray();
        var result = new Brep(vertices, edges, loops, faces, [new(new(0), outside.ToArray()), new(new(1), inside)],
            [new(true, [new(0)]), new(false, [new(1)])], Tolerance);
        return result.GetMaterialCensus() == (1, 0) && result.IsManifoldSolid &&
            result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            result.CheckOutwardSolid(cancellationToken: token).IsOutward ? result : null;

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId start, BrepVertexId end, double tolerance) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), start, end) { Tolerance = tolerance };
        static BSplineCurve Line(double x, double y, double u, double v, BSplineCurve guide) =>
            new(1, [new(x, y, 0), new(u, v, 0)], [guide.DomainStart, guide.DomainStart, guide.DomainEnd, guide.DomainEnd]);
        static BSplineCurve Remap(BSplineCurve curve, Func<Point3d, Point3d> map) =>
            new(curve.Degree, curve.ControlPoints.ToArray().Select(map).ToArray(), curve.Knots, curve.Weights);
    }
}
