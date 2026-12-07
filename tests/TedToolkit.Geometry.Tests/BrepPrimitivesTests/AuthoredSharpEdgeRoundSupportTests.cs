using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class AuthoredSharpEdgeRoundSupportTests
{
    /// <summary>Uses the two actual outward faces of the pinned line support and keeps its authored edge direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reopen_the_outward_fan_on_the_actual_edge(bool reverse)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-8.5, -10, 0)), 10, 10, 20);
        var id = FindEdge(box, new(1.5, 0, 10));
        var input = WithRetimedStraightEdge(box, id, reverse, new(3, 13));
        var body = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(input), validateTopology: true);
        var guide = body.GetEdge(id);
        var original = box.GetEdge(id);
        var start = guide.Curve.Evaluate(3);
        var end = guide.Curve.Evaluate(13);
        var radial = body.GetRadialEdgeUses(id).ToArray();
        await Assert.That(radial.Length).IsEqualTo(2);
        await Assert.That(guide.Interval).IsEqualTo(new ParameterInterval(3, 13));
        await Assert.That(guide.StartVertex).IsEqualTo(reverse ? original.EndVertex : original.StartVertex);
        await Assert.That(guide.EndVertex).IsEqualTo(reverse ? original.StartVertex : original.EndVertex);
        await Assert.That(start.OffsetFrom(box.GetVertex(guide.StartVertex!.Value).Point).Length).IsLessThan(1e-12);
        await Assert.That(end.OffsetFrom(box.GetVertex(guide.EndVertex!.Value).Point).Length).IsLessThan(1e-12);

        if (!body.TryCreateSharpEdgeRoundSupport(id, 3, out var support))
            throw new InvalidOperationException("The convex box edge must supply its rolling-ball support.");

        await Assert.That(support.FanParameter).IsEqualTo(SurfaceParameterAxis.U);
        await Assert.That(support.Domain).IsEqualTo(new Bounds2d(0, 0, Math.PI / 2, 20));
        await Assert.That(support.ReopeningOffset).IsEqualTo(3d);
        for (var i = 0; i <= 4; i++)
        for (var j = 0; j <= 4; j++)
        {
            var f = i / 4d;
            var angle = support.Domain.U.Evaluate(j / 4d);
            var axial = support.Domain.V.Evaluate(f);
            var sample = support.Evaluate(angle, axial);
            var expected = guide.Curve.Evaluate(guide.Interval.Evaluate(f));
            var reopened = support.Pipe.Evaluate(angle, axial);
            await Assert.That(sample.Point.OffsetFrom(expected).Length).IsLessThan(1e-12);
            await Assert.That(expected.OffsetFrom(reopened).Length).IsEqualTo(3d).Within(1e-12);
            await Assert.That(sample.Point.Along(sample.Normal, support.ReopeningOffset).OffsetFrom(reopened).Length).IsLessThan(1e-12);
            await Assert.That(reopened.X >= 1.5 - 1e-12 && reopened.Y >= -1e-12).IsTrue();
        }
    }

    /// <summary>Confirms a compact affine spline edge uses its active interval instead of the full carrier.</summary>
    [Test]
    public async Task Should_use_only_the_selected_part_of_an_affine_carrier()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-8.5, -10, 24)), 10, 10, 20);
        var id = FindEdge(box, new(1.5, 0, 34));
        var raw = WithRetimedStraightEdge(box, id, reverse: false);
        var carrier = (Line3d)raw.GetEdge(id).Curve;
        var cropped = WithRetimedStraightEdge(box, id, reverse: false, carrierDomain: new(1, 17));
        var withSpline = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(cropped), validateTopology: true);
        var edge = withSpline.GetEdge(id);
        await Assert.That((edge.Curve.DomainStart, edge.Curve.DomainEnd)).IsEqualTo((1d, 17d));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(3, 13));

        if (!withSpline.TryCreateSharpEdgeRoundSupport(id, 3, out var support))
            throw new InvalidOperationException("The affine spline's active edge must be admitted.");

        await Assert.That(support.Domain.V).IsEqualTo(new ParameterInterval(0, 20));
        await Assert.That(support.Evaluate(.4, 0).Point.OffsetFrom(carrier.Evaluate(3)).Length).IsLessThan(1e-12);
        await Assert.That(support.Evaluate(.4, 20).Point.OffsetFrom(carrier.Evaluate(13)).Length).IsLessThan(1e-12);
        await Assert.That(raw.TryCreateSharpEdgeRoundSupport(id, 3, out _)).IsTrue();
    }

    /// <summary>Refuses the inside corner of an L prism and a one-sided edge on a planar sheet.</summary>
    [Test]
    public async Task Should_refuse_concave_and_one_sided_edges()
    {
        Point3d[] corners = [default, new(40, 0, 0), new(40, 20, 0), new(20, 20, 0), new(20, 40, 0), new(0, 40, 0)];
        var profile = Enumerable.Range(0, corners.Length).Select(i =>
            new LineSegment3d(corners[i], corners[(i + 1) % corners.Length]).ToBSplineCurve()).ToArray();
        var prism = BrepPrimitives.CreateDraftSweep(profile, 10, 0);
        var inside = FindEdge(prism, new(20, 20, 5));
        await Assert.That(prism.TryGetStraightWedge(inside, out var wedge)).IsTrue();
        await Assert.That(wedge.IsConcave).IsTrue();
        await Assert.That(prism.TryCreateSharpEdgeRoundSupport(inside, 3, out var support)).IsFalse();
        await Assert.That(support).IsNull();

        var sheet = BrepPrimitives.CreateSurfaceSheet(BSplineSurface.CreatePlanePatch(Frame3d.Identity, new(0, 0, 4, 4)));
        await Assert.That(sheet.GetRadialEdgeUses(new(0)).Length).IsEqualTo(1);
        await Assert.That(sheet.TryCreateSharpEdgeRoundSupport(new(0), 3, out support)).IsFalse();
        await Assert.That(support).IsNull();
    }

    /// <summary>Rejects a curved trim with matching endpoints and an affine trim with displaced endpoints.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_trim_without_a_whole_edge_lift(bool affine)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var id = FindEdge(box, new(5, 0, 0));
        var use = box.GetRadialEdgeUses(id).ToArray()[0];
        var loopId = box.GetFace(use.Face).Loops[use.LoopIndex];
        var loops = box.Loops.ToArray();
        var loop = loops[loopId.Index];
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        var original = trims[use.TrimIndex].ParameterCurve;
        var start = original.Evaluate(0);
        var end = original.Evaluate(1);
        var offset = new Vector3d(.5, .5, 0);
        var wrong = affine
            ? new LineSegment3d(start.Along(offset, 1), end.Along(offset, 1)).ToBSplineCurve()
            : new BSplineCurve(2, [start, start.Midpoint(end).Along(offset, 1), end], [0, 0, 0, 1, 1, 1]);
        trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = wrong };
        loops[loopId.Index] = new(trims, loop.Vertex);
        var changed = new Brep(box.Vertices.ToArray(), box.Edges.ToArray(), loops, box.Faces.ToArray(),
            box.Shells.ToArray(), box.Regions.ToArray(), box.Tolerance);

        await Assert.That(box.TryCreateSharpEdgeRoundSupport(id, 3, out _)).IsTrue();
        await Assert.That(changed.TryCreateSharpEdgeRoundSupport(id, 3, out var support)).IsFalse();
        await Assert.That(support).IsNull();
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d at) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
    {
        var edge = body.GetEdge(new(i));
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(at).Length < 1e-9;
    }));

    private static Brep WithRetimedStraightEdge(Brep body, BrepEdgeId id, bool reverse, ParameterInterval? carrierDomain = null)
    {
        ParameterInterval range = new(3, 13);
        var edges = body.Edges.ToArray();
        var edge = edges[id.Index];
        var first = edge.Curve.Evaluate(reverse ? edge.Interval.Max : edge.Interval.Min);
        var last = edge.Curve.Evaluate(reverse ? edge.Interval.Min : edge.Interval.Max);
        var direction = last.OffsetFrom(first).Divide(range.Length);
        var line = new Line3d(first.Along(direction, -range.Min), direction);
        edges[id.Index] = edge with
        {
            Curve = carrierDomain is { } domain
                ? new LineSegment3d(line.Evaluate(domain.Min), line.Evaluate(domain.Max)).ToBSplineCurve().Reparameterize(domain)
                : line,
            Interval = range,
            StartVertex = reverse ? edge.EndVertex : edge.StartVertex,
            EndVertex = reverse ? edge.StartVertex : edge.EndVertex,
        };
        var loops = Array.ConvertAll(body.Loops.ToArray(), loop => new BrepLoop(
            Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Select(trim =>
            {
                if (trim.Edge != id)
                    return trim;
                var uv = trim.ParameterCurve;
                var a = uv.Evaluate(reverse ? uv.DomainEnd : uv.DomainStart);
                var b = uv.Evaluate(reverse ? uv.DomainStart : uv.DomainEnd);
                return trim with
                {
                    IsReversed = trim.IsReversed ^ reverse,
                    ParameterCurve = new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(range),
                };
            }).ToArray(), loop.Vertex));
        return new(body.Vertices.ToArray(), edges, loops, body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
