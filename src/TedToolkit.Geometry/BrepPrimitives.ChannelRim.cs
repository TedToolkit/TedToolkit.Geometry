// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-blend/src/blend/blend_corner/section_mitre.rs and the retained
// supports in solidcore-ops/tests/blend.rs::a_round_runs_through_lines_and_arcs_just_off_tangent.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep? CreateRoundedChannel(Brep.ChannelRimStock stock, CancellationToken token,
        out BrepFaceId[] rounded)
    {
        rounded = [];
        var frame = stock.Frame;
        var z = frame.ZAxis;
        var height = stock.Height;
        var r = stock.Radius;
        var bands = Enumerable.Range(0, 5).Select(i => ChannelRoll(stock, i)).ToArray();
        var joins = new ChannelRib[bands.Length + 1];
        for (var i = 1; i < bands.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (ChannelMitre(stock, bands[i - 1], bands[i], token) is not { } rib)
                return null;
            joins[i] = rib;
        }
        joins[0] = Across(bands[0], bands[0].Foot.Min);
        joins[^1] = Across(bands[^1], bands[^1].Foot.Max);

        var boundary = new SolidBoundary(stock.Tolerance);
        var count = stock.Segments.Length;
        var lower = new BrepVertexId[count];
        var feet = new BrepVertexId[count];
        var upper = new BrepVertexId[count];
        for (var i = 0; i < count; i++)
        {
            var point = Place(stock.Segments[i].Start, 0);
            lower[i] = boundary.AddVertex(point);
            if (i < joins.Length)
            {
                feet[i] = boundary.AddVertex(joins[i].Space.ControlPoints[0]);
                upper[i] = boundary.AddVertex(joins[i].Space.ControlPoints[^1]);
            }
            else
                feet[i] = upper[i] = boundary.AddVertex(point.Along(z, height));
        }
        var ribs = new BrepEdgeId[joins.Length];
        for (var i = 0; i < joins.Length; i++)
            ribs[i] = boundary.AddSplineEdge(joins[i].Space, feet[i], upper[i]);

        var bottom = new BrepEdgeId[count];
        var top = new BrepEdgeId[count];
        var uprights = new BrepEdgeId[count];
        var rails = new BrepEdgeId[bands.Length];
        // Keep each cap's circular rails on the actual rational clock of the roll.
        // At either open end the upright stops at the foot, and the quarter circle
        // continues on the flat end plate to the shortened top edge.
        for (var i = 0; i < count; i++)
        {
            token.ThrowIfCancellationRequested();
            var next = (i + 1) % count;
            if (i == bands.Length || i == count - 1)
            {
                bottom[i] = Segment(lower[i], lower[next]);
                top[i] = Segment(upper[i], upper[next]);
                continue;
            }
            var guide = stock.Segments[i];
            BSplineCurve first;
            BSplineCurve last;
            BrepEdgeId rail;
            if (i < bands.Length)
            {
                var band = bands[i];
                var a = joins[i].After.ControlPoints[^1].X;
                var b = joins[i + 1].Before.ControlPoints[^1].X;
                if (!(a < b))
                    return null;
                top[i] = boundary.AddSplineEdge(band.Surface.CreateIsoCurveAtV(1, new(a, b)), upper[i], upper[next]);
                last = band.Surface.CreateIsoCurveAtV(0, band.Foot);
                first = MapProfile(last, p => p.Along(z, r - height));
                rails[i] = rail = boundary.AddSplineEdge(last, feet[i], feet[next]);
            }
            else
            {
                first = PlanarProfilePlacement.LiftForTopology(guide, frame, 0, stock.Tolerance) switch
                {
                    { Curve: LineSegment3d line } => line.ToBSplineCurve(),
                    { Curve: Circle3d circle, Interval: var interval } =>
                        new CircularArc3d(circle, interval.Min, interval.Max).ToBSplineCurve(),
                    { Curve: BSplineCurve spline } => spline,
                    _ => throw new NotSupportedException("A channel wall must have a circular or straight guide."),
                };
                last = MapProfile(first, p => p.Along(z, height));
                top[i] = rail = boundary.AddSplineEdge(last, feet[i], feet[next]);
            }
            bottom[i] = boundary.AddSplineEdge(first, lower[i], lower[next]);
            var wall = BSplineSurface.CreateRuledBand(first, last).SwapUV();
            var (left, right) = wall.DomainU;
            var peak = boundary.LineUse(lower[next], feet[next], new(right, 0, 0), new(right, 1, 0));
            var root = boundary.LineUse(feet[i], lower[i], new(left, 1, 0), new(left, 0, 0));
            uprights[i] = root.Edge;
            uprights[next] = peak.Edge;
            IBrepFaceLabel? label = guide is ProfileArc arc ?
                new CylinderFaceLabel(frame.Translate(Place(arc.Center, 0).OffsetFrom(frame.Origin)), arc.Radius) : null;
            boundary.AddLabeledFace(wall, label,
                [Along(bottom[i], false, 0), peak, Along(rail, true, 1), root]);
        }

        AddPlate(MakeFrame(frame.Origin, frame.XAxis, frame.YAxis.Scale(-1)), bottom);
        AddPlate(frame.Translate(z.Scale(height)), top);
        AddEnd(bands.Length, ribs[^1]);
        AddEnd(count - 1, ribs[0]);

        var made = new BrepFaceId[bands.Length];
        for (var i = 0; i < bands.Length; i++)
        {
            var band = bands[i];
            made[i] = new(boundary.FaceCount);
            boundary.AddLabeledFace(band.Surface, band.Label,
            [
                Along(rails[i], false, 0),
                new(ribs[i + 1], false, joins[i + 1].Before),
                Along(top[i], true, 1),
                new(ribs[i], true, joins[i].After),
            ]);
        }
        var result = BindExactTrimEndpoints(boundary.Build(), stock.Tolerance / 4, token);
        if (result is null || !result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        rounded = made;
        return result;

        Point3d Place(Point2d p, double level) => frame.ToWorld(new Point3d(p.X, p.Y, level));

        static ChannelRib Across(ChannelBand band, double u) =>
            new(band.Surface.CreateIsoCurveAtU(u), ChannelAcross(u), ChannelAcross(u));

        BrepEdgeId Segment(BrepVertexId from, BrepVertexId to) =>
            boundary.AddSplineEdge(new LineSegment3d(boundary.GetPoint(from), boundary.GetPoint(to)).ToBSplineCurve(), from, to);

        BrepEdgeUse Along(BrepEdgeId id, bool reverse, double v)
        {
            var u = boundary.GetEdge(id).Interval;
            var line = new LineSegment3d(new(u.Min, v, 0), new(u.Max, v, 0));
            return new(id, reverse, line.ToBSplineCurve().Reparameterize(u));
        }

        void AddEnd(int index, BrepEdgeId rib)
        {
            var next = (index + 1) % count;
            var origin = boundary.GetPoint(lower[index]);
            var end = MakeFrame(origin, boundary.GetPoint(lower[next]).OffsetFrom(origin), z);
            AddPlate(end, [bottom[index], uprights[next], top[index], rib, uprights[index]]);
        }

        void AddPlate(Frame3d chart, BrepEdgeId[] edges)
        {
            var box = Bounds2d.Empty;
            foreach (var id in edges)
            {
                if (boundary.GetEdge(id).Curve is BSplineCurve curve)
                {
                    foreach (var point in curve.ControlPoints)
                        Include(point);
                }
                else
                {
                    Include(boundary.GetPoint(boundary.Start(id)));
                    Include(boundary.GetPoint(boundary.End(id)));
                }
            }
            var slack = stock.Tolerance;
            AddPlanarRoundFace(boundary, edges, chart, new(box.U.Min - slack, box.V.Min - slack,
                box.U.Max + slack, box.V.Max + slack));

            void Include(Point3d p)
            {
                var uv = chart.DropToPlane(p);
                box = box.Include(new Point2d(uv.X, uv.Y));
            }
        }
    }
}
