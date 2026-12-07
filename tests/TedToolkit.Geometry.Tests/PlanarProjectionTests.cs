namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarProjectionTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("line-clipped")]
    [Arguments("line-inside")]
    [Arguments("line-miss")]
    [Arguments("line-degenerate")]
    [Arguments("rational")]
    [Arguments("rational-subinterval")]
    [Arguments("rational-far")]
    [Arguments("rational-clamped")]
    public async Task Should_match_native_curve_drops(string name)
    {
        var expected = (await Native())[$"drop-{name}"];
        var plane = new PlanarSurface3d(default, X, Y);
        var (curve, range, tolerance, keep) = MakeCurve(name);
        var traces = plane.DropCurve(curve, Unit, tolerance, range, keep);
        await Assert.That(traces.Length).IsEqualTo((int)expected[0]);
        if (traces.Length == 0)
            return;
        var drop = traces[0];
        await Assert.That(drop.Trace.DomainStart).IsEqualTo(expected[1]).Within(1e-12);
        await Assert.That(drop.Trace.DomainEnd).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(drop.MaximumSampledDistance).IsEqualTo(expected[3]).Within(1e-11);
        var correction = name == "rational-clamped" ? .003 : expected[4];
        await Assert.That(drop.MaximumSampledDeviation).IsEqualTo(correction).Within(1e-12);
        var output = new ParameterInterval(drop.Trace.DomainStart, drop.Trace.DomainEnd);
        var fractions = new[] { 0d, .3, .65, 1 };
        for (var i = 0; i < fractions.Length; i++)
        {
            var expectedUv = new Point2d(expected[5 + 2 * i], expected[6 + 2 * i]);
            var t = output.Evaluate(fractions[i]);
            await Assert.That(drop.Trace.EvaluateUv(t).DistanceTo(expectedUv)).IsLessThan(1e-11);
            var target = new Point3d(expectedUv.X, expectedUv.Y, 0);
            await Assert.That(drop.Trace.Evaluate(t).OffsetFrom(target).Length).IsLessThan(1e-11);
        }
        if (curve is BSplineCurve source)
            await Assert.That(drop.Trace.ParameterCurve.Weights.SequenceEqual(source.Extract(range).Weights)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_two_interior_parts_of_a_curve_with_outside_controls()
    {
        var plane = new PlanarSurface3d(default, X, Y);
        var curve = new BSplineCurve(2, [new(-.2, .2, .01), new(3.8, .5, .01), new(-.2, .8, .01)], [0, 0, 0, 1, 1, 1]);
        var result = plane.DropCurve(curve, Unit, 1e-6);
        var enter = (1 - Math.Sqrt(.9)) / 2;
        var leave = (1 - Math.Sqrt(.4)) / 2;
        await Assert.That(result.Length).IsEqualTo(2);
        await Assert.That(result[0].Trace.DomainStart).IsEqualTo(enter).Within(1e-10);
        await Assert.That(result[0].Trace.DomainEnd).IsEqualTo(leave).Within(1e-10);
        await Assert.That(result[1].Trace.DomainStart).IsEqualTo(1 - leave).Within(1e-10);
        await Assert.That(result[1].Trace.DomainEnd).IsEqualTo(1 - enter).Within(1e-10);
        foreach (var drop in result)
        {
            var mid = (drop.Trace.DomainStart + drop.Trace.DomainEnd) / 2;
            var source = curve.Evaluate(mid);
            await Assert.That(drop.Trace.Evaluate(mid).OffsetFrom(new(source.X, source.Y, 0)).Length).IsLessThan(1e-12);
            await Assert.That(drop.MaximumSampledDistance).IsEqualTo(.01).Within(1e-12);
        }
        await Assert.That(plane.DropCurve(curve, Unit, 1e-6, keepDistant: false).Length).IsEqualTo(0);
    }

    [Test]
    [Arguments("orthogonal-cubic", 4d, 0d, 0d, 3)]
    [Arguments("small-shear", 4d, 3.2e-8, 0d, 1)]
    [Arguments("negative-domain", -5d, 3.2e-8, 0d, 1)]
    [Arguments("large-shear", 0d, 1e-3, 0d, 1)]
    [Arguments("twisted", 0d, 0d, .4, 1)]
    public async Task Should_match_native_plane_recognition(string name, double v0, double shear, double twist, int degree)
    {
        var expected = (await Native())[$"recognition-{name}"];
        var surface = MakeSpline(v0, shear, twist, degree);
        var found = PlanarSurface3d.TryRecognize(surface, out var plane);
        await Assert.That(found).IsEqualTo(expected[0] == 1);
        if (plane is null)
            return;
        await Compare(plane.Origin, expected, 1);
        await Compare(plane.AxisU.AsPoint(), expected, 4);
        await Compare(plane.AxisV.AsPoint(), expected, 7);
        await Compare(plane.Evaluate(2, v0), expected, 10);
        await Compare(plane.Evaluate(3, v0 + 1), expected, 13);
        await Assert.That(plane.Evaluate(2, v0).OffsetFrom(surface.Evaluate(2, v0)).Length).IsLessThan(1e-11);
        await Assert.That(Math.Abs(plane.AxisU.Dot(plane.AxisV))).IsLessThan(1e-11);
    }

    [Test]
    [Arguments("inside", .5)]
    [Arguments("outside", -.25)]
    [Arguments("tilted", .07071067811865475)]
    [Arguments("far", 9d)]
    [Arguments("nearly-square", -1e-7)]
    [Arguments("touching", 0d)]
    public async Task Should_enclose_the_native_plane_coverage_margin(string name, double exact)
    {
        var expected = (await Native())[$"coverage-{name}"];
        var (plane, domain, box) = CoverageCase(name);
        var bracket = plane.GetBoxCoverageMargin(box, domain);
        await Assert.That(bracket.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(bracket.Upper).IsGreaterThanOrEqualTo(exact);
        await Assert.That(bracket.Lower).IsLessThanOrEqualTo(expected[1]);
        await Assert.That(bracket.Upper).IsGreaterThanOrEqualTo(expected[0]);
        await Assert.That(bracket.Upper - bracket.Lower).IsLessThan(2e-7);
    }

    [Test]
    public async Task Should_measure_coverage_in_perpendicular_model_units_on_a_skew_chart()
    {
        var plane = new PlanarSurface3d(default, new(2, 0, 0), new(1, 1, 0));
        var foot = new Point3d(.1, .5, 10);
        var result = plane.GetBoxCoverageMargin(new(foot), Unit);
        var expected = -.4 / Math.Sqrt(2);
        await Assert.That(result.Lower).IsLessThanOrEqualTo(expected);
        await Assert.That(result.Upper).IsGreaterThanOrEqualTo(expected);
        await Assert.That(result.Upper - result.Lower).IsLessThan(1e-12);
    }

    private static (ICurve3d Curve, ParameterInterval Range, double Tolerance, bool Keep) MakeCurve(string name)
    {
        if (name.StartsWith("line-", StringComparison.Ordinal))
        {
            var (a, b, tolerance, keep) = name switch
            {
                "line-clipped" => (new Point3d(-.5, .5, .02), new Point3d(1.5, .5, .02), 1e-5, true),
                "line-inside" => (new(.2, .3, .01), new(.8, .7, .02), .03, false),
                "line-miss" => (new(-.8, .7, .02), new(-.2, .7, .02), 1e-5, true),
                _ => (new(.25, .3, .02), new(.25, .3, .15), 1e-5, true),
            };
            var direction = b.OffsetFrom(a).Scale(.25);
            return (new Line3d(a.Along(direction, -2), direction), new(2, 6), tolerance, keep);
        }
        var x = name == "rational-clamped" ? -.003 : .35;
        var curve = new BSplineCurve(3, [new(.15, .2, .04), new(x, .8, -.015), new(.65, .3, .025), new(.85, .7, .01)],
            [0, 0, 0, 0, 1, 1, 1, 1], [.8, 1.35, 1.1, .9]);
        return (curve, name == "rational-subinterval" ? new(.2, .8) : new(0, 1),
            name == "rational-clamped" ? .01 : 1e-4, name != "rational-far");
    }

    private static BSplineSurface MakeSpline(double v0, double shear, double twist, int degree)
    {
        var count = degree + 1;
        var controls = new Point3d[count * count];
        for (var u = 0; u < count; u++)
        for (var v = 0; v < count; v++)
        {
            var a = (double)u / degree;
            var b = (double)v / degree;
            controls[u * count + v] = new(2 * a + 40 * shear * b, 40 * b, twist * a * b);
        }
        var knotsU = new double[2 * count];
        var knotsV = new double[2 * count];
        knotsU.AsSpan(0, count).Fill(2);
        knotsU.AsSpan(count).Fill(3);
        knotsV.AsSpan(0, count).Fill(v0);
        knotsV.AsSpan(count).Fill(v0 + 1);
        return new(degree, degree, controls, knotsU, knotsV);
    }

    private static (PlanarSurface3d Plane, Bounds2d Domain, Bounds3d Box) CoverageCase(string name)
    {
        var scaled = new PlanarSurface3d(new(0, 0, 1), new(2, 0, 0), new(0, .5, 0));
        var stretched = new Bounds2d(-1, -2, 1.5, 8);
        return name switch
        {
            "inside" => (scaled, stretched, new(-1, 0, -5, 2.5, 3, 7)),
            "outside" => (scaled, stretched, new(-1, -1.25, 0, 2, 3, 1)),
            "tilted" => (new(default, new Vector3d(1, 1, 0).Scale(1 / Math.Sqrt(2)), Z),
                Unit, new(.05, .05, .4, .3, .3, .6)),
            "far" => (new(new(1e6, 1e6, 0), X, Y), new(-10, -10, 10, 10),
                new(1e6 - 1, 1e6 - 1, 0, 1e6 + 1, 1e6 + 1, 0)),
            "nearly-square" => (new(default, X, new(1e-13, 1, 0)), new(0, -1e7, 10, 1e7),
                new(0, 1e6, 0, 0, 1e6, 0)),
            _ => (new(default, X, Y), Unit, new(.25, .5, -2, 1, .75, 1)),
        };
    }

    private static async Task Compare(Point3d point, double[] row, int start) =>
        await Assert.That(point.OffsetFrom(new(row[start], row[start + 1], row[start + 2])).Length).IsLessThan(1e-11);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("planar_projection", "TEDTOOLKIT_PLANAR_PROJECTION_REFERENCE");
}
