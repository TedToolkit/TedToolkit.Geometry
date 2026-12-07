namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticPlaneQueryTests
{
    private static readonly Bounds2d Domain = new(-1, .25, 2, 1.5);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_match_native_affine_chart_and_bilinear_form()
    {
        var expected = (await Native())["chart"];
        var plane = Chart();
        var uv = new Point2d(.65, .75);
        var (point, du, dv) = plane.EvaluateWithDerivatives(uv.X, uv.Y);
        await Assert.That(plane.GetParameters(point.Along(Z, 4)).DistanceTo(new(expected[0], expected[1]))).IsLessThan(1e-12);
        await Compare(point, expected, 2);
        await Compare(du.AsPoint(), expected, 5);
        await Compare(dv.AsPoint(), expected, 8);
        await Compare(plane.Normal.AsPoint(), expected, 11);
        var patch = plane.CreatePatch(Domain);
        await Assert.That(patch.DomainU).IsEqualTo((Domain.Min.X, Domain.Max.X));
        await Assert.That(patch.DomainV).IsEqualTo((Domain.Min.Y, Domain.Max.Y));
        await Compare(patch.Evaluate(uv.X, uv.Y), expected, 14);
    }

    [Test]
    [Arguments("closest-outside", SurfacePointDropMode.Closest, 2.5, .1, 1, 1e-8)]
    [Arguments("normal", SurfacePointDropMode.Normal, .4, .9, .7, 1e-8)]
    [Arguments("normal-miss", SurfacePointDropMode.Normal, 2.03, .9, .7, .02)]
    [Arguments("on-surface", SurfacePointDropMode.OnSurface, 2.01, .9, .01, .03)]
    [Arguments("distance-limit", SurfacePointDropMode.Closest, .4, .9, .7, 1e-8)]
    public async Task Should_match_native_bounded_plane_drops(string name, SurfacePointDropMode mode, double u, double v,
        double height, double tolerance)
    {
        var expected = (await Native())[$"drop-{name}"];
        var plane = Chart();
        var target = plane.Evaluate(u, v).Along(Z, height);
        var found = plane.TryDropPoint(target, out var drop, Domain, mode, tolerance, name == "distance-limit" ? .6 : null);
        await Assert.That(found).IsEqualTo(expected[0] == 1);
        if (!found)
            return;
        await Assert.That(drop.Parameters.DistanceTo(new(expected[1], expected[2]))).IsLessThan(1e-12);
        await Compare(drop.Point, expected, 3);
        await Assert.That(drop.Distance).IsEqualTo(expected[6]).Within(1e-12);
        await Assert.That(drop.HasMultipleSolutions).IsFalse();
    }

    [Test]
    [Arguments("transverse")]
    [Arguments("outside")]
    [Arguments("near-edge")]
    [Arguments("short")]
    [Arguments("overlap")]
    [Arguments("overlap-reverse")]
    [Arguments("overlap-clipped")]
    [Arguments("parallel-near")]
    [Arguments("parallel-separate")]
    public async Task Should_match_native_plane_line_contacts(string name)
    {
        var expected = (await Native())[$"line-{name}"];
        var plane = Chart();
        var (u, height, direction, range, tolerance) = name switch
        {
            "outside" => (2.05, 4d, Z.Scale(-2), (ParameterInterval?)null, 1e-8),
            "near-edge" => (2.01, 4d, Z.Scale(-2), null, .03),
            "short" => (.65, 4d, Z.Scale(-2), new(0, 1.9), 1e-8),
            "overlap" => (-2d, 0d, Y, null, 1e-8),
            "overlap-reverse" => (2.5, 0d, Y.Scale(-1), null, 1e-8),
            "overlap-clipped" => (-2d, 0d, Y, new(3, 7), 1e-8),
            "parallel-near" => (-2d, .004, Y, null, .01),
            "parallel-separate" => (-2d, .004, Y, null, 1e-8),
            _ => (.65, 4d, Z.Scale(-2), null, 1e-8),
        };
        var line = new Line3d(plane.Evaluate(u, .75).Along(Z, height), direction);
        var actual = plane.IntersectLine(line, Domain, range, tolerance);
        await Assert.That(actual.HasValue).IsEqualTo(expected[0] == 1);
        if (actual is not { } hit)
            return;
        await Assert.That(hit.IsOverlap).IsEqualTo(expected[1] == 1);
        await CompareEnd(hit.Start, 2);
        await CompareEnd(hit.End, 9);

        async Task CompareEnd(PlanarLineWitness witness, int first)
        {
            await Assert.That(witness.LineParameter).IsEqualTo(expected[first]).Within(1e-12);
            await Assert.That(witness.SurfaceParameters.DistanceTo(new(expected[first + 1], expected[first + 2]))).IsLessThan(1e-12);
            await Compare(witness.Point, expected, first + 3);
            await Assert.That(witness.Deviation).IsEqualTo(expected[first + 6]).Within(1e-12);
        }
    }

    [Test]
    [Arguments(true, "iso-const-u")]
    [Arguments(false, "iso-const-v")]
    public async Task Should_keep_native_isoline_parameterization(bool fixedU, string name)
    {
        var row = (await Native())[name];
        var plane = Chart();
        var curve = fixedU ? plane.CreateIsoCurveAtU(.65, Domain.V) : plane.CreateIsoCurveAtV(.75, Domain.U);
        await Assert.That(curve.DomainStart).IsEqualTo(row[0]);
        await Assert.That(curve.DomainEnd).IsEqualTo(row[1]);
        await Compare(curve.Evaluate(row[0]), row, 3);
        await Compare(curve.Evaluate((row[0] + row[1]) / 2), row, 6);
        await Compare(curve.Evaluate(row[1]), row, 9);
    }

    [Test]
    public async Task Should_keep_derivative_axes_when_applying_a_signed_offset()
    {
        var row = (await Native())["offset"];
        var chart = Chart();
        var offset = chart.OffsetBy(-.75);
        await Compare(offset.Evaluate(.65, .75), row, 0);
        await Compare(offset.Normal.AsPoint(), row, 3);
        await Assert.That(offset.AxisU).IsEqualTo(chart.AxisU);
        await Assert.That(offset.AxisV).IsEqualTo(chart.AxisV);
    }

    [Test]
    [Arguments("crossing")]
    [Arguments("touching")]
    [Arguments("clipped-miss")]
    [Arguments("coincident")]
    [Arguments("parallel")]
    [Arguments("coincident-disjoint")]
    [Arguments("unbounded")]
    public async Task Should_match_native_sections_of_plane_pairs(string name)
    {
        var expected = (await Native())[$"pair-{name}"];
        var a = new PlanarSurface3d(default, X, Y);
        var b = new PlanarSurface3d(new(1, 0, 0), Y, Z);
        Bounds2d? ad = new(-2, -1, 2, 2);
        Bounds2d? bd = name switch
        {
            "crossing" => new(.5, -1, 4, 2),
            "touching" => new(2, -1, 4, 2),
            "clipped-miss" => new(3, -1, 4, 2),
            _ => new(-.5, -.5, 1, 1),
        };
        if (name == "unbounded")
        {
            ad = null;
            bd = null;
        }
        if (name is "coincident" or "parallel" or "coincident-disjoint")
        {
            var origin = name switch
            {
                "coincident" => new Point3d(.4, .3, 0),
                "parallel" => new(0, 0, .5),
                _ => new(10, 0, 0),
            };
            b = new(origin, Y, X);
        }
        var section = a.IntersectPlane(b, ad, bd);
        await Assert.That((int)section.Kind).IsEqualTo((int)expected[0]);
        if (section.Line is not { } line)
            return;
        await Assert.That(section.LineParameters.HasValue).IsEqualTo(ad.HasValue);
        var interval = section.LineParameters ?? new(0, 1);
        await Compare(line.Evaluate(interval.Min), expected, 1);
        await Compare(line.Evaluate(interval.Max), expected, 4);
        await Assert.That(line.Direction).IsEqualTo(Y);
    }

    [Test]
    public async Task Should_minimize_model_distance_on_a_skew_boundary()
    {
        var plane = new PlanarSurface3d(default, new(2, 0, 0), new(1, 1, 0));
        var box = new Bounds2d(0, 0, 1, 1);
        var point = new Point3d(.25, .75, 2);
        await Assert.That(plane.GetParameters(point)).IsEqualTo(new(-.25, .75));
        await Assert.That(plane.TryDropPoint(point, out var drop, box)).IsTrue();
        await Assert.That(drop.Parameters).IsEqualTo(new(0, .5));
        await Assert.That(drop.Point).IsEqualTo(new(.5, .5, 0));
        await Assert.That(drop.Distance).IsEqualTo(Math.Sqrt(4.125)).Within(1e-12);

        var skew = new PlanarSurface3d(default, new(1, 1, 0), new(0, .1, 0));
        var shifted = new PlanarSurface3d(new(0, .4, 0), skew.AxisU, skew.AxisV);
        await Assert.That(skew.IntersectPlane(shifted, box, box).Kind).IsEqualTo(PlanarSurfaceSectionKind.Disjoint);
    }

    private static PlanarSurface3d Chart() => new(new(3, -2, 5), new(0, 2, 0), new(-3, 0, 0));

    private static async Task Compare(Point3d point, double[] row, int start) =>
        await Assert.That(point.OffsetFrom(new(row[start], row[start + 1], row[start + 2])).Length).IsLessThan(1e-11);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("analytic_plane_queries", "TEDTOOLKIT_ANALYTIC_PLANE_QUERIES_REFERENCE");
}
