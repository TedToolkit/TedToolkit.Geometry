using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.SurfaceConverterTests;

internal sealed class SurfaceRecordFormTests
{
    private static readonly FrameRecord Frame = new(new(1, 2, 3), new(.6, .8, 0), new(0, 0, 1));
    private static readonly CylinderSurfaceRecord Cylinder = new(Frame, 2);
    private static readonly ConeSurfaceRecord Cone = new(Frame, 2, Math.PI / 4);
    private static readonly SphereSurfaceRecord Sphere = new(Frame, 2);
    private static readonly TorusSurfaceRecord Torus = new(Frame, 4, 1.5, .75);
    private static readonly Bounds2d Partial = new(.3, -1.25, 1.7, 2.5);
    private static readonly Bounds2d FullTurn = new(-.3, 1, Math.Tau - .3, 3);
    private static readonly Bounds2d SplineBox = new(.2, 2.25, .9, 3.5);
    private static readonly SplineSurfaceRecord Spline = new(1, 1,
        [new(0, 0, 0), new(0, 2, .5), new(1, 0, 1), new(1, 2, 2)], [0, 0, 1, 1], [2, 2, 4, 4], []);

    [Test]
    public async Task Should_rebuild_bounded_forms_with_the_same_points_as_pinned_solidcore()
    {
        var native = await SolidCoreReference.ReadObservations("surface_from_parameters",
            "TEDTOOLKIT_SURFACE_FROM_PARAMETERS_SOLIDCORE_REFERENCE");
        (string Name, SurfaceRecord Record, Bounds2d Domain)[] cases =
        [
            ("plane", new PlaneSurfaceRecord(new(1, -2, 3), new(2, 0, 0), new(0, 0, -3)), Partial),
            ("plane-through", new PlaneThroughPointsRecord(new(1, -2, 3), new(3, -2, 3), new(1, -2, 0)), Partial),
            ("cylinder", Cylinder, Partial),
            ("cylinder-turn", Cylinder, FullTurn),
            ("cone-apex", Cone, new(.3, -2, 1.7, 2)),
            ("cone-negative-origin", Cone with { RadiusAtOrigin = -2 }, new(.3, 2.5, 1.7, 4)),
            ("sphere", Sphere, new(-.2, -Math.PI / 2, 1.5, Math.PI / 2)),
            ("torus", Torus, new(.3, -2.4, 1.7, 2.8)),
            ("torus-shifted-phase", Torus with { TubeStartRadians = Math.Tau + .75 }, new(.3, -2.4, 1.7, 2.8)),
            ("torus-spindle", Torus with { MajorRadius = 1, MinorRadius = 2 }, new(.3, -2.4, 1.7, 2.8)),
            ("spline", Spline, SplineBox),
            ("rational", Rational(1), SplineBox),
        ];
        foreach (var (name, record, domain) in cases)
        {
            var expected = native[name];
            await Assert.That(expected[0]).IsEqualTo(1).Because(name);
            var form = SurfaceConverter.ToKernelForm(record, domain);
            await Assert.That(form.RecordDomain).IsEqualTo(domain);
            await Assert.That(form.ToSplineParameters(domain.Min)).IsEqualTo(form.SplineDomain.Min);
            await Assert.That(form.ToSplineParameters(domain.Max)).IsEqualTo(form.SplineDomain.Max);
            for (var i = 1; i < expected.Length; i += 5)
            {
                var uv = form.ToSplineParameters(new(expected[i], expected[i + 1]));
                var got = form.Spline.Evaluate(uv.X, uv.Y);
                var want = new Point3d(expected[i + 2], expected[i + 3], expected[i + 4]);
                await Assert.That(got.OffsetFrom(want).Length).IsLessThan(2e-12).Because(name);
            }
        }
    }

    [Test]
    public async Task Should_refuse_the_same_incompatible_windows_and_definitions_as_pinned_solidcore()
    {
        var native = await SolidCoreReference.ReadObservations("surface_from_parameters",
            "TEDTOOLKIT_SURFACE_FROM_PARAMETERS_SOLIDCORE_REFERENCE");
        (string Name, SurfaceRecord Record, Bounds2d Domain)[] cases =
        [
            ("plane-skew", new PlaneSurfaceRecord(new(1, -2, 3), new(2, 0, 0), new(1, 0, -3)), Partial),
            ("cylinder-too-wide", Cylinder, new(-.3, 1, Math.Tau - .29, 3)),
            ("cone-past-apex", Cone, new(.3, -2.001, 1.7, 2)),
            ("cone-shrinking", Cone with { HalfAngleRadians = -Math.PI / 4 }, Partial),
            ("sphere-past-pole", Sphere, new(-.2, -Math.PI / 2, 1.5, Math.PI / 2 + .001)),
            ("torus-wide-tube", Torus, new(.3, -2.4, 1.7, 4)),
            ("spline-outside", Spline, new(-.01, 2.25, .9, 3.5)),
            ("rational-signed", Rational(-1), SplineBox),
            ("frame-skew", Cylinder with { Frame = Frame with { YAxis = new(.1, 0, 1) } }, Partial),
            ("reversed", Cylinder, new(1.7, -1.25, .3, 2.5)),
        ];
        foreach (var (name, record, domain) in cases)
        {
            await Assert.That(native[name][0]).IsEqualTo(0).Because(name);
            await Assert.That(() => SurfaceConverter.ToKernelForm(record, domain)).Throws<ArgumentException>();
        }
        await Assert.That(native["ball-patch"][0]).IsEqualTo(0);
        await Assert.That(() => SurfaceConverter.ToKernelForm(new BallPatchSurfaceRecord(default, 2), Partial))
            .Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_keep_the_requested_seam_and_retain_the_rest_of_a_spline_support()
    {
        var cylinder = SurfaceConverter.ToKernelForm(Cylinder, FullTurn);
        var first = cylinder.ToSplineParameters(new(FullTurn.Min.X, 2));
        var last = cylinder.ToSplineParameters(new(FullTurn.Max.X, 2));
        await Assert.That(first.X).IsEqualTo(cylinder.Spline.DomainU.Start);
        await Assert.That(last.X).IsEqualTo(cylinder.Spline.DomainU.End);
        await Assert.That(cylinder.Spline.Evaluate(first.X, first.Y).OffsetFrom(cylinder.Spline.Evaluate(last.X, last.Y)).Length)
            .IsLessThan(2e-14);

        var spline = SurfaceConverter.ToKernelForm(Spline, SplineBox);
        await Assert.That(spline.Spline.DomainU.Start).IsEqualTo(0);
        await Assert.That(spline.Spline.DomainU.End).IsEqualTo(1);
        await Assert.That(spline.SplineDomain).IsEqualTo(SplineBox);
        await Assert.That(() => spline.ToSplineParameters(new(.19, 3))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => spline.ToSplineParameters(new(double.NaN, 3))).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Preserves the signed radial coefficient, tube phase, and authored sweep seam in a bounded toroidal chart.</summary>
    [Test]
    [Arguments(-4d, 1.5d)]
    [Arguments(-1d, 2d)]
    [Arguments(0d, 2d)]
    public async Task Should_build_a_bounded_toroidal_chart_with_a_signed_major_radius(double majorRadius, double minorRadius)
    {
        var record = Torus with { MajorRadius = majorRadius, MinorRadius = minorRadius, TubeStartRadians = Math.Tau + .75 };
        var domain = new Bounds2d(FullTurn.Min.X, -1.1, FullTurn.Max.X, 1.27);
        var form = SurfaceConverter.ToKernelForm(record, domain);
        await Assert.That(form.RecordDomain).IsEqualTo(domain);

        List<double> tubeSamples = [domain.Min.Y, domain.V.Evaluate(.17), domain.V.Evaluate(.73), domain.Max.Y];
        if (Math.Abs(majorRadius) < minorRadius)
            tubeSamples.Add(Math.Acos(-majorRadius / minorRadius) - .75);
        foreach (var v in tubeSamples)
        {
            var first = form.ToSplineParameters(new(domain.Min.X, v));
            var last = form.ToSplineParameters(new(domain.Max.X, v));
            await Assert.That(first.X).IsEqualTo(form.Spline.DomainU.Start);
            await Assert.That(last.X).IsEqualTo(form.Spline.DomainU.End);
            var firstPoint = form.Spline.Evaluate(first.X, first.Y);
            var lastPoint = form.Spline.Evaluate(last.X, last.Y);
            await Assert.That(firstPoint.OffsetFrom(lastPoint).Length).IsLessThan(2e-12);

            var (sinV, cosV) = Math.SinCos(v + record.TubeStartRadians);
            var radial = majorRadius + minorRadius * cosV;
            foreach (var fraction in new[] { 0d, .137, .619, 1d })
            {
                var u = domain.U.Evaluate(fraction);
                var (sinU, cosU) = Math.SinCos(u);
                // The fixture frame has X = (.6, .8, 0), Y = (0, 0, 1), and Z = (.8, -.6, 0).
                var expected = new Point3d(1 + .6 * radial * cosU + .8 * minorRadius * sinV,
                    2 + .8 * radial * cosU - .6 * minorRadius * sinV, 3 + radial * sinU);
                var uv = form.ToSplineParameters(new(u, v));
                await Assert.That(form.Spline.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length).IsLessThan(2e-12);
            }
        }
    }

    /// <summary>Keeps the positive major-radius requirement for a standalone ring and public analytic face forms.</summary>
    [Test]
    [Arguments(-4d)]
    [Arguments(0d)]
    public async Task Should_retain_the_positive_major_radius_requirement_for_ring_forms(double majorRadius)
    {
        var label = new TorusFaceLabel(Frame3d.Identity, majorRadius, 1.5, 0);
        await Assert.That(() => SurfaceSplineForm.Create(label, Partial)).Throws<ArgumentException>();
        await Assert.That(() => SurfaceSplineForm.CreateOnOwnArcs(label, Partial)).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ToKernel(Torus with { MajorRadius = majorRadius }))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Continues the original endpoint polynomials to window bounds inside the stored exterior knots.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_build_a_window_through_the_exterior_knots(bool rational)
    {
        double[] knotsU = [-2, -1, 0, 1, 2, 3];
        double[] knotsV = [-1, 0, 1, 2];
        Coordinate3[] controls = [new(0, 0, 0), new(0, 2, .5), new(1, 0, 0), new(1, 2, .5), new(2, 0, 2), new(2, 2, 2.5)];
        SurfaceRecord record = rational
            ? new HomogeneousSplineSurfaceRecord(2, 1, [.. controls.Select((point, i) =>
            {
                var weight = i is 2 or 3 ? 2 : 1;
                return new HomogeneousCoordinate3(new(point.X * weight, point.Y * weight, point.Z * weight), weight);
            })], [.. knotsU], [.. knotsV])
            : new SplineSurfaceRecord(2, 1, [.. controls], [.. knotsU], [.. knotsV], []);

        var domain = new Bounds2d(-.25, -.4, 1.25, 1.4);
        var form = SurfaceConverter.ToKernelForm(record, domain);
        await Assert.That(form.RecordDomain).IsEqualTo(domain);
        await Assert.That(form.SplineDomain).IsEqualTo(domain);
        foreach (var u in new[] { -.25, 0, .37, 1, 1.25 })
            foreach (var v in new[] { -.4, .3, 1.4 })
            {
                var middle = (.5 + u - u * u) * (rational ? 2 : 1);
                var last = u * u / 2;
                var weight = (1 - u) * (1 - u) / 2 + middle + last;
                var expected = new Point3d((middle + 2 * last) / weight, 2 * v, 2 * last / weight + .5 * v);
                var uv = form.ToSplineParameters(new(u, v));
                await Assert.That(uv).IsEqualTo(new Point2d(u, v));
                await Assert.That(form.Spline.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length).IsLessThan(2e-12);
            }

        await Assert.That(() => SurfaceConverter.ToKernelForm(record, new(Math.BitDecrement(-2), -.4, 1.25, 1.4)))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Preserves an exterior window endpoint near the reflection of an interior knot.</summary>
    [Test]
    public async Task Should_preserve_the_exact_exterior_window_endpoint_near_a_reflected_knot()
    {
        const double start = -.5000001;
        var spline = new SplineSurfaceRecord(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(3, 0, 0), new(3, 1, 0)],
            [-1, 0, .5, 1, 2], [0, 0, 1, 1], []);
        var form = SurfaceConverter.ToKernelForm(spline, new(start, 0, 1, 1));
        var uv = form.ToSplineParameters(new(start, .4));

        await Assert.That(form.Spline.DomainU.Start).IsEqualTo(start);
        await Assert.That(form.Spline.Evaluate(uv.X, uv.Y).X).IsEqualTo(2 * start).Within(1e-12);
    }

    private static HomogeneousSplineSurfaceRecord Rational(double firstWeight) => new(1, 1,
        [new(default, firstWeight), new(new(0, 1, .25), .5), new(new(2, 0, 2), 2), new(new(1, 2, 2), 1)],
        [0, 0, 1, 1], [2, 2, 4, 4]);
}
