namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceLinkageJetTests
{
    [Test]
    [Arguments("sphere2")]
    [Arguments("sphere4")]
    [Arguments("sphere-flipped")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("torus")]
    [Arguments("plane")]
    [Arguments("rational-graph")]
    [Arguments("rational-cylinder")]
    public async Task Should_match_the_height_forms_from_the_pinned_surface(string key)
    {
        var native = await ReadNative();
        var observation = native[key];
        var uv = new Point2d(observation[0], observation[1]);
        var order = (int)observation[2];
        var normal = ReadVector(observation, 3);
        var leaving = ReadVector(observation, 6);
        var surface = CreateSurface(key);
        await Assert.That(SurfaceLinkageJet.TryCreate(surface, uv, normal, leaving, order, out var jet)).IsTrue();
        var offset = 9;
        var direction = new Vector2d(.6, -.8);
        for (var m = 2; m <= order; m++)
        {
            await SplineSpaceTests.Match(jet!.GetCoefficients(m).ToArray(), observation[offset..(offset + m + 1)], $"{key} height {m}");
            offset += m + 1;
            await Assert.That(jet.TryEvaluateForm(m, direction, out var measured)).IsTrue();
            await Assert.That(measured).IsEqualTo(native[$"{key}-direction"][m - 2]).Within(1e-10);
            if (surface is SphereSurface3d sphere)
            {
                var sign = key == "sphere-flipped" ? -1 : 1;
                var expected = m switch { 2 => -sign / sphere.Radius, 4 => -3 * sign / Math.Pow(sphere.Radius, 3), _ => 0 };
                await Assert.That(measured).IsEqualTo(expected).Within(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_recover_the_same_height_from_a_rational_cylinder_and_its_analytic_chart()
    {
        const double u = .46, v = 1.7;
        var spline = (HomogeneousBSplineSurface)CreateSurface("rational-cylinder");
        var cylinder = (CylinderSurface3d)CreateSurface("cylinder");
        var (point, tangent, axis) = spline.EvaluateWithDerivatives(u, v);
        var relative = point.OffsetFrom(cylinder.Frame.Origin);
        var angle = Math.Atan2(relative.Y, relative.X);
        var cross = tangent.Cross(axis);
        var normal = cross.Divide(cross.Length);
        await Assert.That(SurfaceLinkageJet.TryCreate(spline, new(u, v), normal, axis, 4, out var rational)).IsTrue();
        await Assert.That(SurfaceLinkageJet.TryCreate(cylinder, new(angle, v), normal, axis, 4, out var analytic)).IsTrue();
        for (var order = 2; order <= 4; order++)
        {
            await SplineSpaceTests.Match(rational!.GetCoefficients(order).ToArray(), analytic!.GetCoefficients(order).ToArray(), "parameterization invariance");
            await Assert.That(analytic.TryEvaluateForm(order, new(0, 1), out var alongAxis)).IsTrue();
            await Assert.That(alongAxis).IsEqualTo(0).Within(1e-13);
        }
    }

    [Test]
    public async Task Should_construct_from_packed_partials_and_use_the_requested_knot_side()
    {
        Point3d[] controls = new Point3d[10];
        double[] x = [0, .25, .5, .75, 1], height = [.25, 0, 0, 0, .5];
        for (var i = 0; i < x.Length; i++)
        for (var j = 0; j < 2; j++)
            controls[2 * i + j] = new(x[i], j, height[i]);
        var surface = new BSplineSurface(2, 1, controls, [0, 0, 0, .5, .5, 1, 1, 1], [0, 0, 1, 1]);
        var partials = new Vector3d[14];
        var parameter = new Point2d(.5, .42);
        var normal = new Vector3d(0, 0, 1);
        var leaving = new Vector3d(0, -1, 0);
        foreach (var side in new[] { SplineKnotSide.Left, SplineKnotSide.Right })
        {
            surface.EvaluateDerivatives(parameter.X, parameter.Y, 4, partials, side, SplineKnotSide.Right);
            await Assert.That(SurfaceLinkageJet.TryCreate(partials, normal, leaving, 4, out var supplied)).IsTrue();
            await Assert.That(SurfaceLinkageJet.TryCreate(surface, parameter, normal, leaving, 4, out var evaluated, side)).IsTrue();
            await Assert.That(supplied!.GetCoefficients(2).SequenceEqual(evaluated!.GetCoefficients(2))).IsTrue();
            await Assert.That(supplied.TryEvaluateForm(2, new(1, 0), out var heightDerivative)).IsTrue();
            await Assert.That(heightDerivative).IsEqualTo(side == SplineKnotSide.Left ? 2 : 4).Within(1e-12);
            await Assert.That(supplied.GetCoefficients(3).ToArray().All(v => Math.Abs(v) < 1e-12)).IsTrue();
        }
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_match_replayed_targets_and_their_exact_gradients(int order)
    {
        var native = await ReadNative();
        double[] coefficients = [2, .5, -1, .3, -.2, .1, .7, 1.2, -.4, .6, -1.3, .9];
        var jet = new SurfaceLinkageJet(order, coefficients.AsSpan(0, order == 2 ? 3 : order == 3 ? 7 : 12));
        coefficients[0] = double.NaN;
        Vector2d[] derivatives = [new(.8, .4), new(.1, -.5), new(-.3, .6)];
        var targets = new SurfaceLinkageTarget[order];
        targets[^1] = new(17, default, default, default);
        await Assert.That(jet.TryLinearize(derivatives, targets)).IsTrue();
        await SplineSpaceTests.Match(targets[..^1].SelectMany(Flatten).ToArray(), native[$"targets-{order}"], "pinned linkage gradient");
        await Assert.That(targets[^1].Value).IsEqualTo(17);

        var values = new double[order - 1];
        await Assert.That(jet.TryEvaluateTargets(derivatives, values)).IsTrue();
        await SplineSpaceTests.Match(values, native[$"values-{order}"], "pinned linkage targets");
        for (var i = 0; i < order - 1; i++)
            for (var component = 0; component < 2; component++)
            {
                const double h = 1e-5;
                var direction = component == 0 ? new Vector2d(h, 0) : new Vector2d(0, h);
                var copied = (Vector2d[])derivatives.Clone();
                var plus = new double[order - 1];
                var minus = new double[order - 1];
                copied[i] += direction;
                await Assert.That(jet.TryEvaluateTargets(copied, plus)).IsTrue();
                copied[i] = derivatives[i] - direction;
                await Assert.That(jet.TryEvaluateTargets(copied, minus)).IsTrue();
                for (var j = 0; j < order - 1; j++)
                {
                    var gradient = Flatten(targets[j])[1 + 2 * i + component];
                    await Assert.That((plus[j] - minus[j]) / (2 * h)).IsEqualTo(gradient).Within(3e-9);
                    if (i > j)
                        await Assert.That(gradient).IsEqualTo(0);
                }
            }
    }

    [Test]
    public async Task Should_refuse_degenerate_charts_high_orders_and_malformed_forms()
    {
        var native = await ReadNative();
        await Assert.That(native["refusals"].All(x => x == 1)).IsTrue();
        var sphere = CreateSurface("sphere2");
        var normal = new Vector3d(1, 0, 0);
        var leaving = new Vector3d(0, 1, 0);
        foreach (var order in new[] { 1, 5 })
            await Assert.That(SurfaceLinkageJet.TryCreate(sphere, new(0, 0), normal, leaving, order, out _)).IsFalse();
        await Assert.That(SurfaceLinkageJet.TryCreate(sphere, new(0, Math.PI / 2), new(0, 0, 1), new(1, 0, 0), 2, out _)).IsFalse();
        await Assert.That(SurfaceLinkageJet.TryCreate(sphere, new(double.NaN, 0), normal, leaving, 2, out _)).IsFalse();
        await Assert.That(SurfaceLinkageJet.TryCreate(new Vector3d[5], normal, leaving, 2, out _)).IsFalse();
        await Assert.That(() => new SurfaceLinkageJet(2, [0, double.NaN, 0])).Throws<ArgumentException>();
        var jet = new SurfaceLinkageJet(3, [2, .5, -1, .3, -.2, .1, .7]);
        await Assert.That(jet.TryEvaluateForm(4, new(0, 1), out _)).IsFalse();
        var values = new double[] { 17, 19 };
        await Assert.That(jet.TryEvaluateTargets([new(.5, .4)], values)).IsFalse();
        await Assert.That(jet.TryEvaluateTargets([new(double.NaN, 1), default], values)).IsFalse();
        await Assert.That(values.SequenceEqual([17d, 19d])).IsTrue();
    }

    private static ISurface3d CreateSurface(string key)
    {
        var frame = Frame3d.Identity.Translate(new(1, -2, .5));
        return key switch
        {
            "sphere2" or "sphere4" or "sphere-flipped" => new SphereSurface3d(frame, 7),
            "cylinder" => new CylinderSurface3d(frame, 4),
            "cone" => new ConeSurface3d(frame, 3, .31),
            "torus" => new TorusSurface3d(frame, 6, 2, -.18),
            "plane" => new PlanarSurface3d(new(3, -1, 7), new(2, 0, 0), new(.5, 3, 0)),
            "rational-cylinder" => RationalCylinder(),
            _ => RationalGraph(),
        };
    }

    private static HomogeneousBSplineSurface RationalCylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(new(5, -2, .5), 1), new(new(5, -2, 3.5), 1),
                new(new(5 * w, 2 * w, .5 * w), w), new(new(5 * w, 2 * w, 3.5 * w), w),
                new(new(1, 2, .5), 1), new(new(1, 2, 3.5), 1)], [0, 0, 0, 1, 1, 1], [0, 0, 3, 3]);
    }

    private static HomogeneousBSplineSurface RationalGraph()
    {
        var values = new HomogeneousPoint3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            values[3 * i + j] = HomogeneousPoint3d.FromCartesian(new(i, j, .3 * i * j + .08 * i * i + .23 * j * j),
                1 + .17 * ((i + 2 * j) % 3));
        return new(2, 2, values, [0, 0, 0, 1, 1, 1], [-1, -1, -1, 2, 2, 2]);
    }

    private static double[] Flatten(SurfaceLinkageTarget target) =>
        [target.Value, target.FirstGradient.X, target.FirstGradient.Y, target.SecondGradient.X, target.SecondGradient.Y,
            target.ThirdGradient.X, target.ThirdGradient.Y];

    private static Vector3d ReadVector(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_linkage", "TEDTOOLKIT_SURFACE_LINKAGE_REFERENCE");
}
