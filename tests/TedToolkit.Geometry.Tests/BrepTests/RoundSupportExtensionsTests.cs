namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RoundSupportExtensionsTests
{
    [Test]
    [Arguments("square", 0d, 0d, 6d, 500d)]
    [Arguments("parallel", .5, .5, 6d, 500d)]
    [Arguments("lean-positive", 0d, .25, 6d, 500d)]
    [Arguments("lean-negative", 0d, -.25, 6d, 500d)]
    [Arguments("lean-start", .25, 0d, 6d, 500d)]
    [Arguments("short", 0d, .25, 6d, 20d)]
    [Arguments("no-room", 0d, .25, 40d, 500d)]
    public async Task Should_apply_end_traces_to_the_slab(string name, double start, double end, double need, double reach)
    {
        var result = RoundSupportExtension.ReadOutline(10, start, end, need, reach);
        await HealingTopologyCases.CompareNumbers(result.SelectMany(point => new[] { point.X, point.Y }), await Read(name), name);
    }

    [Test]
    [Arguments("past-positive", 1, 8d)]
    [Arguments("past-negative", -1, 8d)]
    [Arguments("past-capped", -1, 30d)]
    public async Task Should_bound_the_strip_on_the_material_side(string name, int side, double width)
    {
        var support = new RoundSupportExtension(new(0), Frame3d.Identity, RoundSupportExtension.ReadOutline(10, 0, .25, 6, 500),
            new(-500, 0), 10, 0, .25, side);
        var outline = support.GetPastEdgeOutline(width);
        await HealingTopologyCases.CompareNumbers(outline.SelectMany(point => new[] { point.X, point.Y }), await Read(name), name);
        await Assert.That(() => support.GetPastEdgeOutline(double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("inner", 20d, 20d, 5d)]
    [Arguments("convex", 40d, 0d, 5d)]
    [Arguments("rim", 30d, 20d, 10d)]
    [Arguments("leaning-prism", 20d, 20d, 10d)]
    public async Task Should_select_the_flat_supports_of_an_l_section(string name, double x, double y, double z)
    {
        var prism = CreatePrism(0);
        if (name == "leaning-prism")
            prism = prism.Transform(new(default, new(1, 0, .25), new(0, 1, 0), new(0, 0, 1)));
        var target = new Point3d(x, y, z);
        var index = Enumerable.Range(0, prism.Edges.Length).Single(i =>
        {
            var edge = prism.GetEdge(new(i));
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(target).Length < 1e-8;
        });
        var supports = prism.GetRoundSupportExtensions(new(index), 6);
        var observed = new List<double> { supports.Length };
        foreach (var support in supports.OrderBy(support => support.Frame.ZAxis.X))
        {
            var normal = support.Frame.ZAxis;
            var materialDirection = support.Frame.YAxis.Scale(support.OtherMaterialSide);
            observed.AddRange([normal.X, normal.Y, normal.Z, materialDirection.X, materialDirection.Y, materialDirection.Z,
                support.EdgeLength, -support.Depth.Min, support.StartSlope, support.EndSlope, support.Depth.Min, support.Depth.Max]);
            await Assert.That(support.Frame.XAxis.Cross(support.Frame.YAxis).Subtract(normal).Length).IsLessThan(1e-12);
            for (var i = 0; i < support.Outline.Length; i++)
            {
                var point = support.Outline[i];
                var along = i is 1 or 2 ? support.EdgeLength + support.EndSlope * point.Y : support.StartSlope * point.Y;
                await Assert.That(point.X).IsEqualTo(along).Within(1e-12);
            }
        }
        await HealingTopologyCases.CompareNumbers(observed, await Read(name), name);
    }

    [Test]
    public async Task Should_refuse_a_tapered_body_without_compatible_end_planes()
    {
        var body = CreatePrism(.1);
        var count = Enumerable.Range(0, body.Edges.Length).Sum(i => body.GetRoundSupportExtensions(new(i), 6).Length);
        await HealingTopologyCases.CompareNumbers([count], await Read("tapered"), "tapered");
        await Assert.That(() => body.GetRoundSupportExtensions(new(0), 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetRoundSupportExtensions(new(0), 6, new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static Brep CreatePrism(double draft)
    {
        Point3d[] points = [new(0, 0, 0), new(40, 0, 0), new(40, 20, 0), new(20, 20, 0), new(20, 40, 0), new(0, 40, 0)];
        BSplineCurve[] edges = Enumerable.Range(0, points.Length)
            .Select(i => new LineSegment3d(points[i], points[(i + 1) % points.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateDraftSweep(edges, 10, draft);
    }

    private static async Task<double[]> Read(string name) =>
        (await SolidCoreReference.ReadObservations("support_spatial_queries", "TEDTOOLKIT_SUPPORT_SPATIAL_QUERIES_REFERENCE"))[name];
}
