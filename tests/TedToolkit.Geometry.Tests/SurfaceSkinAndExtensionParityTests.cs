namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSkinAndExtensionParityTests
{
    private static readonly double[] UnitKnots = [0, 0, 1, 1];
    private static readonly Point2d[] Path = [new(0, 0), new(2, 0), new(3.2, 1), new(.5, 2.3), new(0, 0)];

    [Test]
    [Arguments("u", SurfaceParameterAxis.U, false)]
    [Arguments("v", SurfaceParameterAxis.V, true)]
    public async Task Should_match_a_nonuniform_closed_skin_and_its_shared_seam_tangent(string key, SurfaceParameterAxis axis, bool rational)
    {
        var sections = Path.Select((point, i) => new BSplineCurve(1, [new(point.X, point.Y, 0), new(point.X + .2, point.Y, 1)],
            UnitKnots, rational ? [1, .9 + .04 * (i % 4)] : [])).ToArray();
        var (surface, stations) = BSplineSurface.CreateLoft(sections, new(axis, Degree: 3, SmoothClosedSeam: true));
        var loftU = axis == SurfaceParameterAxis.U;
        var native = await LoftCircleMatchingTests.ReadNative();
        var knots = loftU ? surface.KnotsU.ToArray() : surface.KnotsV.ToArray();
        var nativeKnots = native[$"closed-skin-{key}-knots"];
        await Assert.That(knots.Length).IsEqualTo(nativeKnots.Length);
        for (var i = 0; i < knots.Length; i++)
            await Assert.That(knots[i]).IsEqualTo(nativeKnots[i]).Within(1e-13);

        var expected = native[$"closed-skin-{key}"];
        var sites = new (double T, double Across)[] { (0, .42), (.19, .25), (.49, .7), (.82, 1), (1, .42) };
        for (var i = 0; i < sites.Length; i++)
        {
            var (point, tangent) = SampleSkin(surface, loftU, sites[i].T, sites[i].Across);
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 6 * i)).Length).IsLessThan(1e-10);
            await Assert.That(tangent.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 6 * i + 3)).Length).IsLessThan(1e-9);
        }

        var start = SampleSkin(surface, loftU, 0, .42);
        var end = SampleSkin(surface, loftU, 1, .42);
        await Assert.That(start.Point.OffsetFrom(end.Point).Length).IsLessThan(1e-12);
        await Assert.That(start.Tangent.Subtract(end.Tangent).Length).IsLessThan(1e-10);
        await Assert.That(start.Tangent.Length).IsGreaterThan(1);
        for (var i = 0; i < stations.Length; i++)
        {
            var expectedPoint = sections[i].Evaluate(.42);
            await Assert.That(SampleSkin(surface, loftU, stations[i], .42).Point.OffsetFrom(expectedPoint).Length).IsLessThan(1e-10);
        }
    }

    [Test]
    [Arguments("tangent-u", SurfaceParameterAxis.U, -1.8, SurfaceExtensionMode.Tangent, false)]
    [Arguments("reflection-v", SurfaceParameterAxis.V, 2.6, SurfaceExtensionMode.Reflection, false)]
    [Arguments("rational-u", SurfaceParameterAxis.U, 2.35, SurfaceExtensionMode.Reflection, true)]
    public async Task Should_match_the_original_and_exterior_charts_after_staged_extension(string key,
        SurfaceParameterAxis axis, double parameter, SurfaceExtensionMode mode, bool rational)
    {
        var source = CreatePatch(rational);
        var extended = source.ExtendToParameter(parameter, axis, mode);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"staged-{key}"];
        await Assert.That(extended.DomainU.Start).IsEqualTo(expected[0]).Within(1e-12);
        await Assert.That(extended.DomainU.End).IsEqualTo(expected[1]).Within(1e-12);
        await Assert.That(extended.DomainV.Start).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(extended.DomainV.End).IsEqualTo(expected[3]).Within(1e-12);

        var oldSites = new (double U, double V)[] { (.14, .2), (.7, .8) };
        for (var i = 0; i < oldSites.Length; i++)
        {
            var (u, v) = oldSites[i];
            var point = extended.Evaluate(u, v);
            await Assert.That(point.OffsetFrom(source.Evaluate(u, v)).Length).IsLessThan(1e-6);
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 4 + 3 * i)).Length).IsLessThan(1e-6);
        }
        var oldBoundary = parameter < 0 ? 0 : 1;
        var fractions = new[] { .21, .63, 1d };
        for (var i = 0; i < fractions.Length; i++)
        {
            var outside = double.Lerp(oldBoundary, parameter, fractions[i]);
            var point = axis == SurfaceParameterAxis.U ? extended.Evaluate(outside, .4) : extended.Evaluate(.4, outside);
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 10 + 3 * i)).Length).IsLessThan(1e-6);
        }
    }

    [Test]
    public async Task Should_bound_surface_reflection_staging_before_building_the_extension()
    {
        var source = CreatePatch(false);
        await Assert.That(() => source.ExtendToParameter(-1e9, SurfaceParameterAxis.U, SurfaceExtensionMode.Tangent))
            .Throws<ArithmeticException>();
        await Assert.That(() => source.ExtendToParameter(1e9, SurfaceParameterAxis.V, SurfaceExtensionMode.Reflection))
            .Throws<ArithmeticException>();
    }

    internal static BSplineSurface CreatePatch(bool rational)
    {
        var points = new Point3d[12];
        var weights = rational ? new double[12] : [];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 3; j++)
            {
                points[i * 3 + j] = new(i, j, .15 * i * i + .12 * i * j + .07 * j * j);
                if (rational)
                    weights[i * 3 + j] = 1 + .02 * (i + j);
            }
        return new(2, 2, points, [0, 0, 0, .5, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
    }

    internal static (Point3d Point, Vector3d Tangent) SampleSkin(BSplineSurface skin, bool alongU, double t, double across)
    {
        var (point, du, dv) = alongU ? skin.EvaluateWithDerivatives(t, across) : skin.EvaluateWithDerivatives(across, t);
        return (point, alongU ? du : dv);
    }
}
