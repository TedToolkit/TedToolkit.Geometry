namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class ThreeSurfaceIntersectionTests
{
    private static readonly Bounds2d Broad = new(-2, -2, 3, 3);
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    /// <summary>Matches the native point, chart witnesses, and bounded refusal for three supports.</summary>
    [Test]
    [Arguments("planes")]
    [Arguments("bowl")]
    [Arguments("rational")]
    [Arguments("reordered")]
    [Arguments("clipped")]
    [Arguments("collapsed")]
    public async Task Should_match_the_pinned_three_surface_solver(string scenario)
    {
        var (a, b, c) = Inputs(scenario);
        var native = (await Reference())[scenario];
        var found = SurfaceIntersections.TryIntersectThreeSurfaces(a, b, c, out var hit);
        await Assert.That(found).IsEqualTo(native[0] == 1);
        if (!found)
            return;

        var expected = new Point3d(native[1], native[2], native[3]);
        await Assert.That(hit.Point.OffsetFrom(expected).Length).IsLessThan(1e-10);
        await Assert.That(hit.Gap).IsLessThan(1e-10);
        await CompareWitness(hit.FirstParameters, a, 4);
        await CompareWitness(hit.SecondParameters, b, 6);
        await CompareWitness(hit.ThirdParameters, c, 8);

        async Task CompareWitness(Point2d uv, SurfaceIntersectionSeed seed, int index)
        {
            await Assert.That(seed.Domain.Contains(uv)).IsTrue();
            await Assert.That(uv.OffsetFrom(new(native[index], native[index + 1])).Length).IsLessThan(1e-10);
            await Assert.That(seed.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Places a classified crossing and fits the three splines through the common point.</summary>
    [Test]
    [Arguments("edge-face", false)]
    [Arguments("edge-freeform", true)]
    public async Task Should_place_the_classified_vertex_and_repair_its_section(string scenario, bool freeform)
    {
        const double tolerance = 1e-4;
        const double gap = 4e-5;
        var native = (await Reference())[scenario];
        await Assert.That(native[0]).IsEqualTo(1d);
        var exact = new Point3d(native[1], native[2], native[3]);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 4);
        BrepFaceId boxId = new(2);
        var cutter = freeform ? BrepPrimitives.CreateSurfaceSheet(EdgeGraph())
            : BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 0, 1), X, Y), Broad);
        BrepFaceId cutterId = new(0);
        var a = box.GetFace(boxId).Surface;
        var b = cutter.GetFace(cutterId).Surface;
        var y = new[] { 0d, 2d / 3, 4d / 3, 2d };
        var z = freeform ? new[] { 1d, 1, 1 + .04 / 3, 1.04 } : [1d, 1, 1, 1];
        var space = Cubic(i => new(0, y[i], z[i] + gap));
        var first = Cubic(i => Drop(a, new(0, y[i], z[i] + gap)));
        var second = Cubic(i => Drop(b, new(0, y[i], (freeform ? .01 * y[i] * y[i] : 0) + 1)));
        var topology = new ProtoTopologyManager(.001, tolerance);
        var related = topology.RelateFaceIntersection(space, new(box, boxId, new(a, first)),
            new(cutter, cutterId, new(b, second)), tolerance);

        await Assert.That(related.Edges.Length).IsEqualTo(1);
        var edge = topology.GetEdge(related.Edges.Span[0]);
        var vertex = topology.GetVertex(edge.Start!.Value);
        var placement = topology.GetDefinitions(edge.Start.Value)[edge.StartDefinition!.Value];
        await Assert.That(vertex.Position.OffsetFrom(exact).Length).IsLessThan(1e-10);
        await Assert.That(placement.Position.OffsetFrom(exact).Length).IsLessThan(1e-10);
        await Assert.That(placement.First!.Value.Witness.Edge.HasValue).IsTrue();
        await Assert.That(placement.Second!.Value.IsOnFace).IsTrue();
        await Assert.That(placement.Tolerance).IsGreaterThanOrEqualTo(gap / 2);

        var fitted = ProtoTopologyManager.FitKnownSectionEnds(edge, placement.Position, null, default);
        await Assert.That(fitted.Interval).IsEqualTo(edge.Interval);
        await Assert.That(fitted.Curve.Evaluate(fitted.Interval.Min).OffsetFrom(exact).Length).IsLessThan(1e-12);
        await Assert.That(fitted.Curve.Evaluate(fitted.Interval.Max)).IsEqualTo(space.Evaluate(1));
        await Assert.That(ReferenceEquals(space, fitted.Curve)).IsFalse();
        var trimA = fitted.Definition!.Value.FirstTrim!;
        var trimB = fitted.Definition.Value.SecondTrim!;
        for (var i = 0; i <= 16; i++)
        {
            var parameter = fitted.Interval.Evaluate(i / 16d);
            var point = fitted.Curve.Evaluate(parameter);
            var uvA = trimA.Evaluate(parameter);
            var uvB = trimB.Evaluate(parameter);
            await Assert.That(a.Evaluate(uvA.X, uvA.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
            await Assert.That(b.Evaluate(uvB.X, uvB.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
        }
    }

    /// <summary>Rejects an invalid bounded search and honors cancellation before evaluating the surfaces.</summary>
    [Test]
    public async Task Should_validate_the_chart_seeds_and_observe_cancellation()
    {
        var (a, b, c) = Inputs("planes");
        await Assert.That(() => SurfaceIntersections.TryIntersectThreeSurfaces(a, b, c with { Parameters = new(4, 4) },
            out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceIntersections.TryIntersectThreeSurfaces(a, b, c, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Keeps a parallel-support section when its proposed endpoint has no defined intersection tangent.</summary>
    [Test]
    public async Task Should_leave_the_section_on_parallel_supports()
    {
        var plane = new PlanarSurface3d(default, X, Y);
        var first = BrepPrimitives.CreatePlanarRectangle(plane, Broad);
        var second = BrepPrimitives.CreatePlanarRectangle(plane, Broad);
        var curve = Cubic(i => new(i / 3d, 4e-5, 0));
        var a = first.GetFace(new(0)).Surface;
        var b = second.GetFace(new(0)).Surface;
        var graph = new ProtoTopologyManager(.001, 1e-4);
        var related = graph.RelateFaceIntersection(curve, new(first, new(0), new(a, curve)),
            new(second, new(0), new(b, curve)), 1e-4);
        var edge = graph.GetEdge(related.Edges.Span[0]);
        var fitted = ProtoTopologyManager.FitKnownSectionEnds(edge, default(Point3d), null, default);
        await Assert.That(ReferenceEquals(fitted.Curve, curve)).IsTrue();
        await Assert.That(fitted.Interval).IsEqualTo(edge.Interval);
    }

    private static (SurfaceIntersectionSeed First, SurfaceIntersectionSeed Second, SurfaceIntersectionSeed Third) Inputs(string scenario)
    {
        if (scenario == "planes")
            return (Plane(new(0, 0, .5), X, Y, new(.7, -.2)), Plane(new(0, -.25, 0), X, Z, new(.8, .6)),
                Plane(new(.75, 0, 0), Y, Z, new(-.3, .55)));

        var rational = scenario is "rational" or "reordered";
        var collapsed = scenario == "collapsed";
        var clipped = scenario == "clipped";
        var (xyz, weights) = (new Point3d[9], new double[9]);
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            xyz[3 * i + j] = new(i / 2d, collapsed ? 0 : j / 2d, collapsed ? 0 : (i == 2 ? 1 : 0) + (j == 2 ? 1 : 0));
            weights[3 * i + j] = Math.Pow(2, i) * Math.Pow(3, j);
        }
        double[] knots = [0, 0, 0, 1, 1, 1];
        var bowl = new BSplineSurface(2, 2, xyz, knots, knots, rational ? weights : []);
        SurfaceIntersectionSeed a = new(bowl, Unit, new(.31, rational ? .4 : .7));
        var b = Plane(new(.4, 0, 0), Y, Z, new(.54, .5));
        var c = Plane(new(0, .6, 0), X, Z, new(.38, clipped ? 0 : .6));
        if (clipped)
            c = c with { Domain = new(-2, -2, 3, .1) };
        return scenario == "reordered" ? (c, a, b) : (a, b, c);
    }

    private static SurfaceIntersectionSeed Plane(Point3d origin, Vector3d u, Vector3d v, Point2d seed)
        => new(new PlanarSurface3d(origin, u, v), Broad, seed);

    private static BSplineSurface EdgeGraph()
    {
        var controls = new double[] { -2, 3 }.SelectMany(x => new Point3d[] { new(x, -2, 1.04), new(x, .5, .94), new(x, 3, 1.09) });
        return new(1, 2, controls.ToArray(), [-2, -2, 3, 3], [-2, -2, -2, 3, 3, 3]);
    }

    private static BSplineCurve Cubic(Func<int, Point3d> read) =>
        new(3, Enumerable.Range(0, 4).Select(read).ToArray(), [0, 0, 0, 0, 1, 1, 1, 1]);

    private static Point3d Drop(BSplineSurface surface, Point3d point) =>
        surface.TryDropPoint(point, out var foot) ? new(foot.Parameters.X, foot.Parameters.Y, 0)
            : throw new InvalidOperationException("The fixture control cannot be projected.");

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("three_surface_intersections", "TEDTOOLKIT_THREE_SURFACE_INTERSECTIONS_REFERENCE");
}
