namespace TedToolkit.Geometry.Tests;

internal sealed class EdgeChartClampTests
{
    private const double Smooth = .5 * Math.PI / 180;

    [Test]
    [Arguments("chart-before-knot", .5 - 1e-15)]
    [Arguments("chart-after-knot", .5 + 1e-15)]
    [Arguments("chart-clamp-small", 1 + 1e-12)]
    [Arguments("chart-clamp-large", 1.5)]
    public async Task Should_distinguish_two_spline_cells_from_the_clamped_chart_edge(string key, double u)
    {
        var expected = (await Native())[key][0];
        var (body, edge) = PrepareBody(u, flat: false);
        var result = body.GetEdgeTangency(edge, Smooth)!.Value;
        var tangency = expected == 1 ? BrepEdgeTangency.Tangent :
            expected == 2 ? BrepEdgeTangency.NotTangent : BrepEdgeTangency.Undecided;
        await Assert.That(result.Tangency).IsEqualTo(tangency);
    }

    [Test]
    [Arguments("chart-convex-small", 1 + 1e-12)]
    [Arguments("chart-convex-large", 1.5)]
    public async Task Should_require_a_spatial_bound_for_clamping_an_endpoint_normal(string key, double u)
    {
        var expected = (await Native())[key][0];
        var (body, edge) = PrepareBody(u, flat: true);
        var vertex = body.GetEdge(edge).StartVertex!.Value;
        bool? native = expected == 1 ? true : expected == 2 ? false : null;
        await Assert.That(body.GetEdgeConvexityAtVertex(edge, vertex, Smooth)).IsEqualTo(native);
    }

    [Test]
    public async Task Should_bound_rational_continuation_in_model_units()
    {
        var net = new BSplineSurface(1, 1,
            [new(1e6, 0, 0), new(1e6, 1, 0), new(1e6 + 10, 0, 0), new(1e6 + 10, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 2, 2]);
        // Its Cartesian displacement is 10 * .01 / 2.01 even after translating the control net.
        var high = SurfaceCertification.CertifyChartClamp(net, 1.01, .25, .05, out var u, out var v);
        var low = SurfaceCertification.CertifyChartClamp(net, 1.01, .25, .049, out _, out _);
        await Assert.That(high).IsEqualTo(SplineChartClamp.WithinTolerance);
        await Assert.That(low).IsEqualTo(SplineChartClamp.BeyondTolerance);
        await Assert.That(u).IsEqualTo((RoundedInterval)1);
        await Assert.That(v).IsEqualTo((RoundedInterval).25);
    }

    [Test]
    public async Task Should_include_both_parameter_directions_in_spatial_displacement()
    {
        var net = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 20, 0), new(10, 0, 0), new(10, 20, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var high = SurfaceCertification.CertifyChartClamp(net, 1.01, 1.02, .42, out var u, out var v);
        var low = SurfaceCertification.CertifyChartClamp(net, 1.01, 1.02, .41, out _, out _);
        await Assert.That(high).IsEqualTo(SplineChartClamp.WithinTolerance);
        await Assert.That(low).IsEqualTo(SplineChartClamp.BeyondTolerance);
        await Assert.That(u).IsEqualTo((RoundedInterval)1);
        await Assert.That(v).IsEqualTo((RoundedInterval)1);
    }

    /// <summary>Verifies that tangency refuses a trim translated one period beyond the wall chart.</summary>
    [Test]
    public async Task Should_refuse_a_cylindrical_trim_shifted_by_a_full_period()
    {
        var cylinder = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 7, 1, 3, 0, 360);
        var rim = Pick(cylinder, new(0, 3, 0));
        var occurrence = cylinder.GetRadialEdgeUses(rim).ToArray()
            .Single(use => cylinder.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel);
        var wall = cylinder.GetFace(occurrence.Face);
        var loops = cylinder.Loops.ToArray();
        var trim = loops[wall.Loops[occurrence.LoopIndex].Index].GetTrim(occurrence.TrimIndex).ParameterCurve;
        var period = new Vector3d(wall.Surface.ActiveSurfaceBounds.U.Length, 0, 0);
        var translation = Transform3d.CreateTranslation(period);
        var translated = trim switch
        {
            LineSegment3d line => (ICurve3d)new LineSegment3d(translation.Transform(line.Start), translation.Transform(line.End)),
            BSplineCurve spline when spline.TryTransformAffineCertified(translation, out var image, out _) => image,
            _ => throw new InvalidOperationException("The wall trim could not be translated."),
        };
        ReplaceTrim(loops, wall, occurrence, translated);
        var shifted = new Brep(cylinder.Vertices.ToArray(), cylinder.Edges.ToArray(), loops, cylinder.Faces.ToArray(),
            cylinder.Shells.ToArray(), cylinder.Regions.ToArray());

        await Assert.That((await Native())["chart-period-shift"][0]).IsEqualTo(4d);
        await Assert.That(shifted.GetEdgeTangency(rim, Smooth)!.Value.Tangency).IsEqualTo(BrepEdgeTangency.Undecided);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE");

    private static (Brep Body, BrepEdgeId Edge) PrepareBody(double u, bool flat)
    {
        var rise = 10 * Math.Tan(10 * Math.PI / 180);
        Point3d[] profile = [new(0, 0, 0), new(10, 0, 0), new(20, rise, 0), new(20, 12, 0), new(0, 12, 0)];
        var segments = profile.Select((p, i) => new LineSegment3d(p, profile[(i + 1) % profile.Length]).ToBSplineCurve()).ToArray();
        var body = BrepPrimitives.CreateLinearSweep(segments, new(0, 0, 1), 5);
        var edge = Pick(body, new(10, 0, 2.5));
        var bottom = Pick(body, new(5, 0, 0));
        var bottomFaces = body.GetRadialEdgeUses(bottom).ToArray().Select(use => use.Face).ToHashSet();
        var occurrence = body.GetRadialEdgeUses(edge).ToArray().Single(use => bottomFaces.Contains(use.Face));
        var face = body.GetFace(occurrence.Face);
        var oldDomain = face.Surface.ActiveSurfaceBounds;
        if (!face.Surface.TryEvaluateNormal(oldDomain.U.Midpoint, oldDomain.V.Midpoint, out var normal))
            throw new InvalidOperationException("The original wall has no normal.");

        var (z0, z1) = normal.Y < 0 ? (0d, 5d) : (5d, 0d);
        var y = flat ? 0 : rise;
        var surface = new BSplineSurface(1, 1, [new(0, 0, z0), new(0, 0, z1), new(10, 0, z0),
            new(10, 0, z1), new(20, y, z0), new(20, y, z1)], [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var edges = body.Edges.ToArray();
        var ridge = edges[edge.Index];
        edges[edge.Index] = ridge with { Tolerance = 1e-7 };
        var faces = body.Faces.ToArray();
        faces[occurrence.Face.Index] = new(surface, face.Loops.ToArray(), face.FirstSideIsReversed);
        var loops = body.Loops.ToArray();
        var v0 = body.GetVertex(ridge.StartVertex!.Value).Point.Z == z0 ? 0d : 1d;
        ReplaceTrim(loops, face, occurrence, new LineSegment3d(new(u, v0, 0), new(u, 1 - v0, 0)));
        return (new(body.Vertices.ToArray(), edges, loops, faces, body.Shells.ToArray(), body.Regions.ToArray()), edge);
    }

    private static void ReplaceTrim(BrepLoop[] loops, BrepFace face, BrepEdgeUseReference occurrence, ICurve3d parameterCurve)
    {
        var loop = face.Loops[occurrence.LoopIndex].Index;
        var previous = loops[loop];
        var trims = Enumerable.Range(0, previous.TrimCount).Select(previous.GetTrim).ToArray();
        trims[occurrence.TrimIndex] = trims[occurrence.TrimIndex] with { ParameterCurve = parameterCurve };
        loops[loop] = new(trims);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            .MinBy(id => body.ClosestPointOnEdge(id, point)?.Distance ?? double.PositiveInfinity);
}
