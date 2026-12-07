namespace TedToolkit.Geometry.Tests;

internal sealed class ExtrusionCertificationTests
{
    [Test]
    [Arguments("line", .537, -.8125)]
    [Arguments("line-end", 1, 4)]
    [Arguments("rational", .37, -.7)]
    [Arguments("left-knot", .5, .75)]
    [Arguments("after-knot", .75, .75)]
    public async Task Should_certify_the_extruded_point_and_normal_against_the_native_net(string name, double u, double v)
    {
        var native = await Native();
        var row = native[name];
        var extrusion = Create(name);
        var uv = new Point2d(u, v);
        await Assert.That(extrusion.TryGetPointBounds(uv, out var point)).IsTrue();
        await Assert.That(point.Contains(extrusion.Evaluate(u, v), 2e-14)).IsTrue();
        for (var axis = 0; axis < 3; axis++)
        {
            var interval = point.GetAxis(axis);
            await Assert.That(interval.Min <= row[2 * axis + 1] && interval.Max >= row[2 * axis]).IsTrue();
            await Assert.That(interval.Length).IsLessThan(1e-12);
        }
        await Assert.That(extrusion.TryGetCertifiedNormal(uv, out var normal)).IsTrue();
        var reference = new Vector3d(row[6], row[7], row[8]);
        await Assert.That(normal.Direction.Subtract(reference).Length).IsLessThanOrEqualTo(normal.ErrorBound + row[9] + 2e-15);
        await Assert.That(normal.ErrorBound).IsLessThan(1e-12);
        if (name == "left-knot")
            await Assert.That(normal.Direction).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(extrusion.TryGetCertifiedNormal(uv, out var reversed, reversed: true)).IsTrue();
        await Assert.That(reversed.Direction).IsEqualTo(normal.Direction.Scale(-1));
    }

    [Test]
    [Arguments("line-net")]
    [Arguments("rational-net")]
    public async Task Should_keep_the_native_extrusion_rows_and_weights(string name)
    {
        var row = (await Native())[name];
        var surface = Create(name).ToSplineForm(new(0, -2, 1, 4));
        var expected = new List<double>();
        for (var index = 0; index < surface.ControlPoints.Length; index++)
        {
            var point = surface.ControlPoints[index];
            expected.AddRange([point.X, point.Y, point.Z, surface.Weights.IsEmpty ? 1 : surface.Weights[index]]);
        }
        await Assert.That(expected.SequenceEqual(row)).IsTrue();
        await Assert.That(surface.DegreeV).IsEqualTo(1);
        await Assert.That(surface.DomainV).IsEqualTo((-2d, 4d));
    }

    [Test]
    public async Task Should_enclose_an_authored_parabola_and_preserve_polyline_sides()
    {
        var parabola = new LinearExtrusionSurface3d(new Parabola3d(Frame3d.Identity, 2, new(-1, 1)), new(0, 0, 3));
        var uv = new Point2d(.25, .5);
        await Assert.That(parabola.TryGetPointBounds(uv, out var bounds)).IsTrue();
        await Assert.That(bounds.Contains(new(.125, 1, 1.5))).IsTrue();
        await Assert.That(parabola.TryGetCertifiedNormal(uv, out var normal)).IsTrue();
        var expected = new Vector3d(4 / Math.Sqrt(17), -1 / Math.Sqrt(17), 0);
        await Assert.That(normal.Direction.Subtract(expected).Length).IsLessThanOrEqualTo(normal.ErrorBound);

        var polyline = new LinearExtrusionSurface3d(new Polyline3d([default, new(1, 0, 0), new(2, 0, 1)]), new(0, 1, 0));
        await Assert.That(polyline.TryGetCertifiedNormal(new(1, 2), out var incoming)).IsTrue();
        await Assert.That(incoming.Direction).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(polyline.TryGetCertifiedNormal(new(1.25, 2), out var outgoing)).IsTrue();
        await Assert.That(outgoing.Direction.Subtract(incoming.Direction).Length).IsGreaterThan(.7);
    }

    [Test]
    public async Task Should_separate_a_defined_point_from_a_collapsed_or_undefined_normal()
    {
        var line = new LinearExtrusionSurface3d(new Line3d(default, new(1, 0, 0)), new(2, 0, 0));
        await Assert.That(line.TryGetPointBounds(new(-1, 2), out var point)).IsTrue();
        await Assert.That(point.Contains(new(3, 0, 0))).IsTrue();
        await Assert.That(line.TryGetCertifiedNormal(new(-1, 2), out _)).IsFalse();

        var profile = new HomogeneousBSplineCurve(1, [new(default, 0), new(new(2, 0, 2), 2)], [0, 0, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 1, 0));
        await Assert.That(extrusion.TryGetPointBounds(new(0, 1), out _)).IsFalse();
        await Assert.That(extrusion.TryGetCertifiedNormal(new(0, 1), out _)).IsFalse();
        await Assert.That(extrusion.TryGetPointBounds(new(.5, 1), out var valid)).IsTrue();
        await Assert.That(valid.Contains(new(1, 1, 1))).IsTrue();
        await Assert.That(extrusion.TryGetPointBounds(new(-1, 1), out _)).IsFalse();
    }

    [Test]
    public async Task Should_certify_a_regular_positive_weight_homogeneous_profile()
    {
        var controls = new HomogeneousPoint3d[] { new(default, 1), new(new(2, 0, 2), 2), new(new(12, 0, 8), 4) };
        var spline = new HomogeneousBSplineCurve(2, controls, [0, 0, 0, 1, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(spline, new(0, 2, 0));
        var uv = new Point2d(.37, -.7);
        var row = (await Native())["rational"];
        await Assert.That(extrusion.TryGetCertifiedNormal(uv, out var normal)).IsTrue();
        var reference = new Vector3d(row[6], row[7], row[8]);
        await Assert.That(normal.Direction.Subtract(reference).Length).IsLessThanOrEqualTo(normal.ErrorBound + row[9]);
    }

    private static LinearExtrusionSurface3d Create(string name) => name switch
    {
        "rational" or "rational-net" => new(new BSplineCurve(2, [default, new(1, 0, 1), new(3, 0, 2)],
            [0, 0, 0, 1, 1, 1], [1, 2, 4]), new(0, 2, 0)),
        "left-knot" or "after-knot" => new(new BSplineCurve(1, [default, new(1, 0, 0), new(2, 0, 1)],
            [0, 0, .5, 1, 1]), new(0, 1, 0)),
        _ => new(new LineSegment3d(default, new(1, 0, 1)), new(0, 1, 0)),
    };

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("extrusion_certification", "TEDTOOLKIT_EXTRUSION_CERTIFICATION_REFERENCE");
}
