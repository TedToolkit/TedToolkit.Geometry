namespace TedToolkit.Geometry.Tests;

internal sealed class SeededPlaneSectionTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly PlanarSurface3d Horizontal = new(default, X, Y);

    [Test]
    public async Task Should_correct_native_contacts_by_spatial_distance_in_an_uneven_chart()
    {
        var native = await ReadNative();
        var floor = new PlanarSurface3d(default, X.Scale(100), Y);
        var axis = new Vector3d(1, -.01, 0).Divide(double.Hypot(1, .01));
        var normal = new Vector3d(.01, 1, 1);
        var across = axis.Cross(normal.Divide(normal.Length));
        var cutter = new PlanarSurface3d(default, axis, across);
        Bounds2d window = new(-1, -50, 1, 50);
        const double tolerance = 4e-5;
        var start = new Point3d(10, -.100002, 2e-6);
        var end = new Point3d(20, -.2, 0);
        if (!SurfaceIntersections.TryTraceSurfacePlaneSection(floor, window, cutter, start, end, out var section,
                tolerance: tolerance))
            throw new InvalidOperationException("The spatially corrected contact must lie on the section.");
        await CompareNative(section, native["uneven"], 1e-9);
        await Assert.That(section.Curve.Evaluate(section.Curve.DomainStart).OffsetFrom(start).Length).IsLessThan(3e-6);
        await Assert.That(SurfaceIntersections.TryTraceSurfacePlaneSection(floor, window, cutter, new(10, -.15, 0),
            end, out _, tolerance: tolerance)).IsEqualTo(native["off-plane"][0] == 1);
        await Assert.That(SurfaceIntersections.TryTraceSurfacePlaneSection(floor, window, cutter, new(10, -.1, 0),
            end, out _, axis.Scale(-1), tolerance)).IsEqualTo(native["wrong-direction"][0] == 1);
        await Assert.That(SurfaceIntersections.TryTraceSurfacePlaneSection(floor, window, Horizontal, new(.13, .0169, 0),
            new(.87, .7569, 0), out _)).IsEqualTo(native["coincident"][0] == 1);
    }

    [Test]
    public async Task Should_continue_the_cutting_plane_beyond_its_authored_rectangle()
    {
        var expected = (await ReadNative())["ends-on-both"];
        var wall = new PlanarSurface3d(default, Y, Z);
        Bounds2d window = new(-50, -50, 50, 50);
        var start = new Point3d(0, .5, 0);
        var end = new Point3d(0, 3, 0);
        var traced = SurfaceIntersections.TryTraceSurfacePlaneSection(wall, window, Horizontal, start, end, out var section,
            tolerance: 4e-5);
        await Assert.That(traced).IsEqualTo(expected[0] == 1);
        await Assert.That(section!.PlaneParameters.Evaluate(section.Curve.DomainEnd).Y).IsEqualTo(3d).Within(1e-10);
        await Assert.That(SurfaceIntersections.TryTraceSurfacePlaneSection(wall, window, Horizontal, start, new(0, 3, .001),
            out _, tolerance: 4e-5)).IsEqualTo(expected[1] == 1);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_native_parabolic_trace_and_both_lifts(bool reverse)
    {
        var spline = new BSplineSurface(2, 1,
            [new(0, 0, -1), new(0, 0, 1), new(.5, 0, -1), new(.5, 0, 1), new(1, 1, -1), new(1, 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var start = new Point3d(.13, .13 * .13, 0);
        var end = new Point3d(.87, .87 * .87, 0);
        if (reverse)
            (start, end) = (end, start);
        if (!SurfaceIntersections.TryTraceSurfacePlaneSection(spline, new(0, 0, 1, 1), Horizontal, start, end, out var section))
            throw new InvalidOperationException("The parabolic section should be transverse.");
        var native = await ReadNative();
        await CompareNative(section, native[reverse ? "reversed-parabola" : "parabola"], 8e-7);
        for (var i = 0; i <= 64; i++)
        {
            var t = section.Curve.DomainEnd * i / 64;
            var p = section.Curve.Evaluate(t);
            var uv = section.SurfaceParameters.Evaluate(t);
            var st = section.PlaneParameters.Evaluate(t);
            await Assert.That(spline.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length).IsLessThan(5e-7);
            await Assert.That(Horizontal.Evaluate(st.X, st.Y).OffsetFrom(p).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_follow_the_requested_direction_around_a_closed_surface(bool longWay)
    {
        var native = await ReadNative();
        var cylinder = new CylinderSurface3d(default, 2);
        const double startAngle = 6.1;
        const double endAngle = .3;
        var start = cylinder.Evaluate(startAngle, 0);
        var end = cylinder.Evaluate(endAngle, 0);
        var direction = new Vector3d(-Math.Sin(startAngle), Math.Cos(startAngle), 0).Scale(longWay ? -1 : 1);
        var expected = native[longWay ? "cylinder-long" : "cylinder-seam"];
        var success = SurfaceIntersections.TryTraceSurfacePlaneSection(cylinder, new(0, -1, Math.Tau, 1), Horizontal,
            start, end, out var section, direction);
        await Assert.That(success).IsEqualTo(expected[0] == 1);
        if (!success)
        {
            await Assert.That(section).IsNull();
            return;
        }
        var traced = section ?? throw new InvalidOperationException("A successful trace must contain its fitted curves.");
        await CompareNative(traced, expected, 8e-7, compareSurfaceChart: false);

        var curve = traced.Curve;
        var expectedLength = 2 * (startAngle - endAngle);
        await Assert.That(curve.GetArcLength()).IsEqualTo(expectedLength).Within(1e-5);
        var lastU = traced.SurfaceParameters.Evaluate(curve.DomainEnd).X;
        await Assert.That(lastU).IsEqualTo(endAngle).Within(1e-9);
        for (var i = 0; i <= 64; i++)
        {
            var t = curve.DomainEnd * i / 64;
            var uv = traced.SurfaceParameters.Evaluate(t);
            var p = curve.Evaluate(t);
            await Assert.That(cylinder.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length).IsLessThan(5e-7);
        }
    }

    private static async Task CompareNative(SurfacePlaneSectionTrace section, double[] native, double tolerance,
        bool compareSurfaceChart = true)
    {
        await Assert.That(native[0]).IsEqualTo(1d);
        var curve = section.Curve;
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        for (var i = 1; i < native.Length; i += 7)
        {
            var point = new Point3d(native[i], native[i + 1], native[i + 2]);
            var hit = curve.DropPoint(point, new(InitialParameter: interval.Evaluate((i - 1) / 28d)), interval).Solution;
            await Assert.That(hit.HasValue).IsTrue();
            var parameter = hit!.Value.Parameters.Min;
            await Assert.That(hit.Value.Distance).IsLessThan(tolerance);
            if (compareSurfaceChart)
                await Assert.That(section.SurfaceParameters.Evaluate(parameter).OffsetFrom(new(native[i + 3], native[i + 4], 0)).Length)
                    .IsLessThan(tolerance);
            await Assert.That(section.PlaneParameters.Evaluate(parameter).OffsetFrom(new(native[i + 5], native[i + 6], 0)).Length)
                .IsLessThan(tolerance);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("seeded_plane_section", "TEDTOOLKIT_SEEDED_PLANE_SECTION_REFERENCE");
}
