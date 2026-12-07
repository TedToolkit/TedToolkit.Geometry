using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class MappedExtrusionTests
{
    private static readonly Circle3d Circle = new(Frame3d.Identity, 2);
    private static readonly Ellipse3d Ellipse = new(Frame3d.Identity, 4, 1);
    private static readonly Vector3d Translation = new(.25, -.75, 2);

    /// <summary>Compares the exact points and chart round trips with the pinned Rust extrusion.</summary>
    [Test]
    [Arguments(0, false)]
    [Arguments(1, true)]
    [Arguments(2, false)]
    [Arguments(3, true)]
    [Arguments(4, false)]
    [Arguments(5, true)]
    public async Task Should_match_the_native_mapped_extrusion_and_keep_the_authored_axis(int scenario, bool swapAxes)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-mapped-spline-{scenario}"];
        var (curve, interval) = Fixture(scenario);
        var domain = new Bounds2d(interval.Min, -.75, interval.Max, 2.5);
        var extrusion = new LinearExtrusionSurface3d(curve, Translation);
        var form = extrusion.ToMappedSplineForm(domain, swapAxes);
        var restored = (BSplineSurface)SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(form.Spline));
        await Assert.That(form.AnalyticDomain).IsEqualTo(domain);
        await Assert.That(form.SwapsAxes).IsEqualTo(swapAxes);
        await Assert.That(form.Spline.Weights.IsEmpty).IsEqualTo(scenario == 3);
        await Assert.That(swapAxes ? form.SplineDomain.U : form.SplineDomain.V).IsEqualTo(domain.V);

        for (var index = 0; index < native.Length; index += 9)
        {
            var nativeAngle = native[index];
            var v = native[index + 1];
            var u = scenario switch
            {
                3 => nativeAngle,
                5 => (120 - nativeAngle) / 60,
                _ => Math.Clamp(Radians(nativeAngle), interval.Min, interval.Max),
            };
            var parameters = new Point2d(u, v);
            var mapped = form.ToSplineParameters(parameters);
            var original = form.ToAnalyticParameters(mapped);
            var exact = extrusion.EvaluateWithDerivatives(u, v);
            var sample = form.Spline.EvaluateWithDerivatives(mapped.X, mapped.Y);
            var saved = restored.Evaluate(mapped.X, mapped.Y);
            var reference = new Point3d(native[index + 5], native[index + 6], native[index + 7]);

            var nativeDelta = native[index + 2] - nativeAngle;
            await Assert.That(Math.Abs(scenario == 3 ? nativeDelta : Math.IEEERemainder(nativeDelta, 360))).IsLessThan(1e-7);
            await Assert.That(native[index + 3]).IsEqualTo(v).Within(1e-12);
            await Assert.That(native[index + 4]).IsEqualTo(v).Within(1e-12);
            await Assert.That(native[index + 8]).IsLessThan(1e-7);
            await Assert.That(original.X).IsEqualTo(parameters.X).Within(2e-12);
            await Assert.That(original.Y).IsEqualTo(parameters.Y);
            await Assert.That(swapAxes ? mapped.X : mapped.Y).IsEqualTo(v);
            await Assert.That(sample.Point.OffsetFrom(reference).Length).IsLessThan(3e-12);
            await Assert.That(exact.Point.OffsetFrom(sample.Point).Length).IsLessThan(3e-12);
            await Assert.That(saved.OffsetFrom(sample.Point).Length).IsLessThan(1e-12);
            var axial = swapAxes ? sample.DerivativeU : sample.DerivativeV;
            var profile = swapAxes ? sample.DerivativeV : sample.DerivativeU;
            await Assert.That(axial.Subtract(Translation).Length).IsLessThan(2e-12);
            await Assert.That(profile.TryNormalizeDirection(out var splineTangent)).IsTrue();
            await Assert.That(exact.DerivativeU.TryNormalizeDirection(out var analyticTangent)).IsTrue();
            await Assert.That(splineTangent.Subtract(analyticTangent).Length).IsLessThan(3e-12);
        }
    }

    /// <summary>Checks a full turn with a shifted seam and a distinct parameter at each end.</summary>
    [Test]
    public async Task Should_keep_both_full_turn_endpoints_and_map_monotonically_through_the_arcs()
    {
        var extrusion = new LinearExtrusionSurface3d(Ellipse, Translation);
        var domain = new Bounds2d(.23, -1, .23 + Math.Tau, 1);
        var form = extrusion.ToMappedSplineForm(domain);
        var previous = double.NegativeInfinity;
        for (var i = 0; i <= 80; i++)
        {
            var authored = new Point2d(domain.U.Evaluate(i / 80d), 0);
            var mapped = form.ToSplineParameters(authored);
            await Assert.That(mapped.X).IsGreaterThan(previous);
            previous = mapped.X;
            await Assert.That(form.ToAnalyticParameters(mapped).X).IsEqualTo(authored.X).Within(3e-14);
            await Assert.That(form.Spline.Evaluate(mapped.X, 0).OffsetFrom(extrusion.Evaluate(authored.X, 0)).Length).IsLessThan(1e-13);
        }
        await Assert.That(form.ToSplineParameters(domain.Min)).IsEqualTo(form.SplineDomain.Min);
        await Assert.That(form.ToSplineParameters(domain.Max)).IsEqualTo(form.SplineDomain.Max);
        await Assert.That(form.ToAnalyticParameters(form.SplineDomain.Min)).IsEqualTo(domain.Min);
        await Assert.That(form.ToAnalyticParameters(form.SplineDomain.Max)).IsEqualTo(domain.Max);
        await Assert.That(() => form.ToSplineParameters(new(.22, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => form.ToAnalyticParameters(new(1, 2))).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Checks round trips on a narrow angular interval and the existing identity-chart contract.</summary>
    [Test]
    public async Task Should_preserve_short_angular_charts_and_keep_same_parameter_forms_explicit()
    {
        var extrusion = new LinearExtrusionSurface3d(Circle, Translation);
        var domain = new Bounds2d(-1e-9, 0, 1e-9, 2);
        var form = extrusion.ToMappedSplineForm(domain);
        var query = new Point2d(-.33e-9, .1);
        var mapped = form.ToSplineParameters(query);
        await Assert.That(form.ToAnalyticParameters(mapped).X).IsEqualTo(query.X).Within(1e-22);
        await Assert.That(form.Spline.Evaluate(mapped.X, mapped.Y).OffsetFrom(extrusion.Evaluate(query.X, query.Y)).Length).IsLessThan(1e-14);
        await Assert.That(() => extrusion.ToSplineForm(new(0, 0, 1, 2))).Throws<NotSupportedException>();
        await Assert.That(() => extrusion.ToMappedSplineForm(new(0, 0, 2 * Math.Tau, 2))).Throws<ArgumentOutOfRangeException>();
    }

    private static (ICurve3d Profile, ParameterInterval Interval) Fixture(int scenario)
    {
        Frame3d.TryCreate(new(10, -3, 8), new(0, 1, 0), new(0, 0, 1), out var placedFrame);
        return scenario switch
        {
            0 => (Circle, new(0, Math.Tau)),
            1 => (Ellipse, new(Radians(20), Radians(150))),
            2 => (new CircularArc3d(Circle, Radians(330), Radians(390)), new(Radians(330), Radians(390))),
            3 => (new LineSegment3d(default, new(2, 1, 0)), new(0, 1)),
            4 => (new Ellipse3d(placedFrame, 4, 1), new(Radians(10), Radians(305))),
            _ => (new EllipticalArc3d(Ellipse, Radians(120), -Radians(60)), new(0, 1)),
        };
    }

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
