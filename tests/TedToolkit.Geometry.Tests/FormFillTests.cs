namespace TedToolkit.Geometry.Tests;

internal sealed class FormFillTests
{
    [Test]
    public async Task Should_scale_fairing_by_the_extent_of_both_controls_and_guides()
    {
        var native = (await ReadNative())["guide"];
        double[] measured =
        [
            FormFill.GetGuideRegularization([default], [], .001),
            FormFill.GetGuideRegularization([default], [new(3000, 4000, 0)], .001),
            FormFill.GetGuideRegularization([new(200, -100, 0), new(300, 0, 200)], [new(0, 500, 50), new(100, 100, -50)], .0005),
            FormFill.GetGuideRegularization([new(1, 2, 3)], [new(1, 2, 3)], 1e-5),
            FormFill.GetGuideRegularization([default], [new(1e200, 0, 0)], .001),
        ];
        for (var i = 0; i < measured.Length; i++)
            await Assert.That(measured[i]).IsEqualTo(native[i]).Within(1e-21);
        await Assert.That(measured[1]).IsEqualTo(2e-9).Within(1e-22);
        await Assert.That(measured[^1]).IsEqualTo(native[^1]);
    }

    [Test]
    public async Task Should_match_a_polynomial_coons_net_and_reproduce_the_bilinear_patch()
    {
        var native = (await ReadNative())["coons-poly"];
        var space = SplineSpace.Polynomial(3, 0, 1);
        double[] sites = [0, 1d / 3, 2d / 3, 1];
        var patch = FormFill.CreateCoonsPatch(space, space, sites.Select(x => Raw(x, 0, 0)).ToArray(),
            sites.Select(x => Raw(x, 1, x)).ToArray(), sites.Select(y => Raw(0, y, 0)).ToArray(),
            sites.Select(y => Raw(1, y, y)).ToArray());
        await SplineSpaceTests.Match(Coordinates(patch, space.ControlCount, space.ControlCount), native, "polynomial Coons controls");
        await Assert.That(patch.Weights.IsEmpty).IsTrue();
        var (point, du, dv) = patch.EvaluateWithDerivatives(.37, .61);
        await Match(point.OffsetFrom(default), new(.37, .61, .37 * .61), "bilinear Coons point");
        await Match(du, new(1, 0, .61), "bilinear Coons U");
        await Match(dv, new(0, 1, .37), "bilinear Coons V");
    }

    [Test]
    public async Task Should_preserve_the_rational_rows_and_the_directed_corner_owner()
    {
        var native = await ReadNative();
        var u = SplineSpace.WithBreaks(2, [0, .4, 1]);
        var v = SplineSpace.Polynomial(2, 0, 1);
        var (bottom, top, left, right) = RationalBoundaries();
        var patch = FormFill.CreateCoonsPatch(u, v, bottom, top, left, right);
        await SplineSpaceTests.Match(Coordinates(patch, u.ControlCount, v.ControlCount), native["coons-rational"], "directed rational Coons controls");
        await Assert.That(patch.ControlPoints[0]).IsEqualTo(default(Point3d));
        await Assert.That(patch.Weights[0]).IsEqualTo(1);
        await Assert.That(patch.KnotsU.SequenceEqual(u.Knots) && patch.KnotsV.SequenceEqual(v.Knots)).IsTrue();
        var edge = new HomogeneousBSplineCurve(u.Degree, bottom, u.Knots);
        foreach (var t in new[] { 0d, .2, .4, .95, 1d })
            await Match(patch.Evaluate(t, 0).OffsetFrom(edge.Evaluate(t)), default, "directed weighted boundary");

        await Assert.That(native["coons-refusals"].All(x => x == 1)).IsTrue();
        await Assert.That(() => FormFill.CreateCoonsPatch(u, v, bottom[..3], top, left, right)).Throws<ArgumentException>();
        var bad = (HomogeneousPoint3d[])left.Clone();
        bad[0] = Raw(1e-7, 0, 0);
        await Assert.That(() => FormFill.CreateCoonsPatch(u, v, bottom, top, bad, right)).Throws<ArgumentException>();
        bad[0] = default;
        await Assert.That(() => FormFill.CreateCoonsPatch(u, v, bottom, top, bad, right)).Throws<ArgumentException>();
        await Assert.That(() => FormFill.CreateCoonsPatch(SplineSpace.WithBreaks(2, [2, 2.4, 3]), v, bottom, top, left, right))
            .Throws<ArgumentException>();
        HomogeneousPoint3d[] thin = [Raw(0, 0, 0), Raw(0, 0, 0, .1), Raw(0, 0, 0)];
        await Assert.That(() => FormFill.CreateCoonsPatch(v, v, thin, thin, thin, thin)).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments("base", SurfaceCorners.MinimumUMinimumV, SurfaceCorners.MaximumUMinimumV, SurfaceCorners.MaximumUMaximumV)]
    [Arguments("rotated", SurfaceCorners.MaximumUMaximumV, SurfaceCorners.MinimumUMaximumV, SurfaceCorners.MinimumUMinimumV)]
    [Arguments("upper", SurfaceCorners.MinimumUMaximumV, SurfaceCorners.MinimumUMinimumV, SurfaceCorners.MaximumUMaximumV)]
    public async Task Should_compose_an_exact_oriented_duffy_triangle_and_retain_its_pole(string key, SurfaceCorners pole,
        SurfaceCorners endAtMinV, SurfaceCorners endAtMaxV)
    {
        var native = await ReadNative();
        var source = QuarterCylinder();
        var (a, b, c) = FormFill.GetTriangleParameters(new(-2, 4, 3, 6), pole, endAtMinV, endAtMaxV);
        await SplineSpaceTests.Match([a.X, a.Y, b.X, b.Y, c.X, c.Y], native[$"triangle-parameters-{key}"], "source parameters");
        var patch = FormFill.CreateDuffyTriangle(source, pole, endAtMinV, endAtMaxV);
        await Assert.That(patch.DegreeU).IsEqualTo(3);
        await Assert.That(patch.DegreeV).IsEqualTo(3);
        var poleControl = source.ControlPoints[(a.X == -2 ? 0 : 2) * 2 + (a.Y == 4 ? 0 : 1)];
        for (var j = 0; j < 4; j++)
            await Assert.That(patch.ControlPoints[j]).IsEqualTo(poleControl);
        var coefficients = new List<double>();
        for (var j = 0; j < 4; j++)
        for (var i = 0; i < 4; i++)
        {
            var value = patch.ControlPoints[i * 4 + j];
            coefficients.AddRange([value.Numerator.X, value.Numerator.Y, value.Numerator.Z, value.Weight]);
        }
        await SplineSpaceTests.Match(coefficients.ToArray(), native[$"triangle-controls-{key}"], "duffy controls");

        var observations = new List<double>();
        foreach (var (r, t) in new[] { (0d, .3), (.27, .17), (.71, .62), (1d, .44), (1d, 1d) })
        {
            var direction = b.OffsetFrom(a) * (1 - t) + c.OffsetFrom(a) * t;
            var target = a.Along(direction, r);
            var (position, dr, dt) = patch.EvaluateWithDerivatives(r, t);
            observations.AddRange([position.X, position.Y, position.Z]);
            var (expected, du, dv) = source.EvaluateWithDerivatives(target.X, target.Y);
            await Match(position.OffsetFrom(expected), default, "composed point");
            await Match(dr, du.Scale(direction.X).Add(dv.Scale(direction.Y)), "chain rule in radial direction");
            await Match(dt, du.Scale(r * (c.X - b.X)).Add(dv.Scale(r * (c.Y - b.Y))), "chain rule in transverse direction");
        }
        await SplineSpaceTests.Match(observations.ToArray(), native[$"triangle-points-{key}"], "native Duffy points");
    }

    [Test]
    public async Task Should_refuse_wrong_orientation_and_incompatible_triangle_inputs()
    {
        var native = await ReadNative();
        await Assert.That(native["triangle-refusals"].All(x => x == 1)).IsTrue();
        var source = QuarterCylinder();
        const SurfaceCorners a = SurfaceCorners.MinimumUMinimumV, b = SurfaceCorners.MaximumUMinimumV,
            c = SurfaceCorners.MaximumUMaximumV;
        await Assert.That(() => FormFill.CreateDuffyTriangle(source, a, c, b)).Throws<ArgumentException>();
        await Assert.That(() => FormFill.CreateDuffyTriangle(source, a, a, b)).Throws<ArgumentException>();
        var controls = source.ControlPoints.ToArray();
        controls[0] = controls[0] with { Weight = 0 };
        var signed = new HomogeneousBSplineSurface(2, 1, controls, source.KnotsU, source.KnotsV);
        await Assert.That(() => FormFill.CreateDuffyTriangle(signed, a, b, c)).Throws<ArgumentException>();
        var refined = source.InsertKnots(SurfaceParameterAxis.U, [0]);
        await Assert.That(() => FormFill.CreateDuffyTriangle(refined, a, b, c)).Throws<ArgumentException>();
        await Assert.That(() => FormFill.GetTriangleParameters(new(3, 4, -2, 6), a, b, c)).Throws<ArgumentException>();
        await Assert.That(() => FormFill.GetTriangleParameters(new(-2, 4, 3, 6), a, b, a | b)).Throws<ArgumentOutOfRangeException>();
    }

    private static HomogeneousBSplineSurface QuarterCylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [Raw(1, 0, 0), Raw(1, 0, 2), Raw(w, w, 0, w), Raw(w, w, 2 * w, w), Raw(0, 1, 0), Raw(0, 1, 2)],
            [-2, -2, -2, 3, 3, 3], [4, 4, 6, 6]);
    }

    private static (HomogeneousPoint3d[] Bottom, HomogeneousPoint3d[] Top, HomogeneousPoint3d[] Left, HomogeneousPoint3d[] Right)
        RationalBoundaries()
    {
        HomogeneousPoint3d[] bottom = [Raw(0, 0, 0), Raw(.4, .1, .2, .8), Raw(1.4, -.1, .4, 1.2), Raw(2, 0, 0)];
        HomogeneousPoint3d[] top = [Raw(0, 1.5, .1), Raw(.4, 1.4, .7, .9), Raw(1.2, 1.3, .55, 1.15), Raw(2, 1.5, .7)];
        return (bottom, top, [Raw(2e-10, 0, 0, 1 + 4e-15), Raw(-.3, .74, .42, 1.15), top[0]],
            [bottom[^1], Raw(2.1, .65, -.2, .9), top[^1]]);
    }

    private static HomogeneousPoint3d Raw(double x, double y, double z, double weight = 1) => new(new(x, y, z), weight);

    private static double[] Coordinates(BSplineSurface patch, int nu, int nv)
    {
        var output = new List<double> { patch.Weights.IsEmpty ? 0 : 1 };
        for (var j = 0; j < nv; j++)
        for (var i = 0; i < nu; i++)
        {
            var index = i * nv + j;
            var point = patch.ControlPoints[index];
            output.AddRange([point.X, point.Y, point.Z, patch.Weights.IsEmpty ? 1 : patch.Weights[index]]);
        }
        return output.ToArray();
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_fill", "TEDTOOLKIT_FORM_FILL_REFERENCE");

    private static Task Match(Vector3d actual, Vector3d expected, string key) =>
        SplineSpaceTests.Match([actual.X, actual.Y, actual.Z], [expected.X, expected.Y, expected.Z], key);
}
