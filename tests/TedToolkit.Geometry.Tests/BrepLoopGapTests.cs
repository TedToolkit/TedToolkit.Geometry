namespace TedToolkit.Geometry.Tests;

internal sealed class BrepLoopGapTests
{
    [Test]
    [Arguments("closed", false)]
    [Arguments("closed", true)]
    [Arguments("authored", false)]
    [Arguments("authored", true)]
    [Arguments("projected", false)]
    [Arguments("projected", true)]
    [Arguments("spline-projected", false)]
    [Arguments("spline-projected", true)]
    public async Task Should_measure_the_spatial_and_uv_gaps_in_the_selected_traversal(string name, bool reverse)
    {
        var body = Rectangle(name);
        var side = new BrepFaceUse(new(0), reverse);
        var index = reverse ? 3 : 0;
        var row = (await CurvatureSampleReference.Read())[$"edge-loop-gap-{name}-{(reverse ? "back" : "front")}"];
        var projected = name.EndsWith("projected", StringComparison.Ordinal);

        var gap = body.GetLoopEndGap(side, new(0), index);
        await Assert.That(gap.Distance).IsEqualTo(row[0]).Within(1e-12);
        await Assert.That(gap.EndParameter!.Value).IsEqualTo(row[1]);
        await Assert.That(gap.NextStartParameter!.Value).IsEqualTo(row[2]);
        await Assert.That(gap.EndPoint.OffsetFrom(new(row[3], row[4], row[5])).Length).IsLessThan(1e-12);
        await Assert.That(gap.NextStartPoint.OffsetFrom(new(row[6], row[7], row[8])).Length).IsLessThan(1e-12);

        await Assert.That(body.TryGetLoopStartUvGap(side, new(0), index, out var uv)).IsTrue();
        await Assert.That(uv.IsProjected).IsEqualTo(projected);
        await Assert.That(uv.Distance).IsEqualTo(row[9]).Within(1e-8);
        await Assert.That(uv.PreviousEnd.DistanceTo(reverse ? new Point2d(4, 0) : default)).IsLessThan(1e-8);
        if (projected)
        {
            await Assert.That(uv.Start.DistanceTo(reverse ? new(3.8, .15) : new(.2, .1))).IsLessThan(1e-8);
            await Assert.That(body.GetLoopTrim(side, new(0), index).ParameterCurve).IsNull();
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_include_the_uv_only_pole_trims_in_the_loop(bool reverse)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var loop = new BrepLoopId(0);
        var side = new BrepFaceUse(new(0), reverse);
        var count = sphere.GetLoop(loop).TrimCount;
        var singular = Enumerable.Range(0, count).First(index => sphere.GetLoopTrim(side, loop, index).SingularVertex.HasValue);

        var gap = sphere.GetLoopEndGap(side, loop, singular);
        await Assert.That(gap.EndParameter).IsNull();
        await Assert.That(gap.NextStartParameter.HasValue).IsTrue();
        await Assert.That(gap.Distance).IsLessThan(1e-12);
        for (var i = 0; i < count; i++)
        {
            await Assert.That(sphere.TryGetLoopStartUvGap(side, loop, i, out var uv)).IsTrue();
            await Assert.That(uv.IsProjected).IsFalse();
            await Assert.That(uv.Distance).IsLessThan(1e-12);
        }
    }

    private static Brep Rectangle(string name)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 4, 3));
        var edges = body.Edges.ToArray();
        var faces = body.Faces.ToArray();
        var spline = name == "spline-projected";
        for (var i = 0; i < edges.Length; i++)
            edges[i] = edges[i] with { Curve = ((LineSegment3d)edges[i].Curve).ToBSplineCurve().Reparameterize(new(2, 8)), Interval = new(2, 8) };
        var trims = body.Loops[0].Edges.ToArray();
        if (name != "closed")
        {
            edges[0] = edges[0] with
            {
                Curve = new LineSegment3d(new(.2, .1, spline ? .002 : .12), new(3.8, .15, spline ? .057 : .05))
                    .ToBSplineCurve().Reparameterize(new(2, 8)),
            };
            trims[0] = trims[0] with
            {
                ParameterCurve = name.EndsWith("projected", StringComparison.Ordinal) ? null! :
                    new LineSegment3d(new(.35, .35, 0), new(3.65, .55, 0)).ToBSplineCurve().Reparameterize(new(-3, 5)),
            };
        }
        if (spline)
            faces[0] = new(new BSplineSurface(1, 1, [default, new(0, 3, 0), new(4, 0, 0), new(4, 3, 1.2)],
                [0, 0, 4, 4], [0, 0, 3, 3]), [new(0)]);
        return new(body.Vertices.ToArray(), edges, [new(trims)], faces, body.Shells.ToArray(), body.Regions.ToArray());
    }
}
