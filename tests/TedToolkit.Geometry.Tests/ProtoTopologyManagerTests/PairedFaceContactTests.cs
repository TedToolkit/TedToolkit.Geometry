namespace TedToolkit.Geometry.Tests;

internal sealed class PairedFaceContactTests
{
    private static readonly BrepFaceId Face = new(0);
    private const double Zone = 1e-5;

    // solidcore-kernel/src/intersect/curve_class/p3.rs::cleanup_degenerate_interval_keeps_matched_partner_end
    // uses a supplied Edge/Vertex/Edge partition. A concave corner creates the same
    // partition through the public face pair query. The second chart stays in its interior.
    [Test]
    [Arguments(1.5e-5, 1)]
    [Arguments(2.5e-5, 2)]
    public async Task Should_extract_the_common_range_using_both_face_charts(double half, int expected)
    {
        var sheet = Polygon([new(0, -.001, 0), new(2 * half, -.001, 0), new(2 * half, .001, 0),
            new(1.5 * half, .001, 0), new(half, 0, 0), new(.5 * half, .001, 0), new(0, .001, 0)]);
        var scale = half / .4;
        var plane = new PlanarSurface3d(new(-.3 * scale, 0, .1 * scale), new(scale, 0, scale), new(scale, 0, -scale));
        var mate = BrepPrimitives.CreatePlanarRectangle(plane, new(-1, -1, 2, 2));
        foreach (var swap in new[] { false, true })
        {
            var result = swap ? mate.IntersectBoundary(Face, sheet, Face, Zone) : sheet.IntersectBoundary(Face, mate, Face, Zone);
            await Assert.That(result.Curves.Length).IsEqualTo(expected);
            await Assert.That(result.Points.IsEmpty).IsTrue();
            var spans = result.Curves.ToArray();
            await Assert.That(spans.Sum(s => s.Interval.Length)).IsEqualTo(1d).Within(1e-12);
            foreach (var section in spans)
            {
                await Assert.That(section.Interval.Length).IsEqualTo(1d / expected).Within(1e-12);
                var own = swap ? section.SecondParameters : section.FirstParameters;
                var peer = swap ? section.FirstParameters : section.SecondParameters;
                foreach (var t in new[] { section.Interval.Min, section.Interval.Max, section.Interval.Midpoint })
                {
                    var p = section.Curve.Evaluate(t);
                    var uv = peer.Evaluate(t);
                    var delta = .2 * (p.X / half);
                    await Assert.That(uv.X).IsEqualTo(.1 + delta).Within(1e-12);
                    await Assert.That(uv.Y).IsEqualTo(.2 + delta).Within(1e-12);
                    await Assert.That(plane.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length).IsLessThan(1e-12);
                    var a = own.Evaluate(t);
                    await Assert.That(sheet.GetFace(Face).Surface.Evaluate(a.X, a.Y).OffsetFrom(p).Length).IsLessThan(1e-12);
                }
            }
        }
    }

    // The native regression uses a 3.6 degree circle of radius 5e-4 and a 1e-5 source zone.
    // Inspect the proto definitions as well as the extracted geometry. Only the former
    // expose the paired class objects and the UV copied when the two half arcs connect.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_vertex_and_its_opposite_face_uv_on_the_same_arc_end(bool swap)
    {
        var arc = new CircularArc3d(new(Frame3d.Identity, 5e-4), 0, 3.6 * Math.PI / 180).ToBSplineCurve();
        var corner = arc.Evaluate(.5);
        var height = arc.Evaluate(1).Y;
        var sheet = Polygon([new(-.001, 0, 0), new(.001, 0, 0), new(.001, .25 * height, 0), corner,
            new(.001, .75 * height, 0), new(.001, height, 0), new(-.001, height, 0)]);
        var scale = corner.Y / .4;
        var plane = new PlanarSurface3d(new(corner.X - .1 * scale, -.3 * scale, 0), new(-scale, scale, 0), new(scale, scale, 0));
        var mate = BrepPrimitives.CreatePlanarRectangle(plane, new(-1, -1, 2, 2));
        var a = Trace(sheet);
        var b = Trace(mate);
        var split = sheet.ClassifyFaceCurve(Face, a.Trace, Zone);
        await Assert.That(split.Intervals.Length).IsEqualTo(2);
        var first = split.Intervals[0];
        await Assert.That(first.Start.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        await Assert.That(first.End.Classification.Location).IsEqualTo(BrepFacePointLocation.Vertex);
        await Assert.That(first.End.Parameter).IsEqualTo(.5).Within(1e-12);
        await Assert.That(mate.ClassifyFaceCurve(Face, b.Trace, Zone).Intervals.Length).IsEqualTo(1);

        var graph = new ProtoTopologyManager(.01, Zone);
        var pair = graph.RelateFaceIntersection(arc, swap ? b : a, swap ? a : b, Zone);
        await Assert.That(pair.Edges.Length).IsEqualTo(1);
        await Assert.That(pair.IsolatedVertices.IsEmpty).IsTrue();
        var edge = graph.GetEdge(pair.Edges.Span[0]);
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
        var start = graph.GetDefinitions(edge.Start!.Value)[edge.StartDefinition!.Value];
        var chosen = (swap ? start.Second : start.First)!.Value;
        var partner = (swap ? start.First : start.Second)!.Value;
        await Assert.That(ReferenceEquals(chosen.Body, sheet) && ReferenceEquals(partner.Body, mate)).IsTrue();
        await Assert.That(chosen.Witness.Vertex).IsEqualTo(first.End.Classification.Vertex);
        await Assert.That(chosen.Witness.Point).IsEqualTo(corner);
        await Assert.That(partner.IsOnFace).IsTrue();
        await Assert.That(partner.Witness.Face!.Value).IsEqualTo(Face);
        var held = partner.Witness.SurfaceParameters!.Value;
        await Assert.That(held.X).IsEqualTo(.3).Within(1e-12);
        await Assert.That(held.Y).IsEqualTo(.4).Within(1e-12);
        await Assert.That(partner.Witness.Point.OffsetFrom(corner).Length).IsLessThan(1e-12);

        var wider = new ProtoTopologyManager(.01, Zone / 2);
        var separate = wider.RelateFaceIntersection(arc, swap ? b : a, swap ? a : b, Zone / 2);
        await Assert.That(separate.Edges.Length).IsEqualTo(2);

        ProtoFaceTrace Trace(Brep body)
        {
            var face = body.GetFace(Face);
            var controls = arc.ControlPoints.ToArray().Select(p => face.Plane!.GetParameters(p))
                .Select(uv => new Point3d(uv.X, uv.Y, 0)).ToArray();
            return new(body, Face, new(face.Surface, BSplineCurve.FromControlNet(2, controls, arc.Knots, arc.Weights)));
        }
    }

    private static Brep Polygon(Point3d[] points) =>
        BrepPrimitives.CreatePlanarFaces(points.Select((p, i) =>
            (ICurve3d)new LineSegment3d(p, points[(i + 1) % points.Length])).ToArray(), 1e-9);
}
