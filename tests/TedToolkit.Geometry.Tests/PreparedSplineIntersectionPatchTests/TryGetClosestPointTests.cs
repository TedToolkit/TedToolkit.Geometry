namespace TedToolkit.Geometry.Tests;

internal sealed class TryGetClosestPointTests
{
    /// <summary>Replays the pinned bicubic closest-point regression and bounds it against a dense surface sample.</summary>
    [Test]
    public async Task Should_find_the_global_bicubic_witness_across_knot_spans()
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())["ssi-closest-bicubic"];
        var patch = Bicubic();
        var samples = new List<Point3d>();
        for (var i = 0; i <= 25; i++)
        for (var j = 0; j <= 25; j++)
            samples.Add(patch.Surface.Evaluate(i / 25d, j / 25d));
        for (var at = 0; at < expected.Length; at += 13)
        {
            var query = Point(expected, at);
            await Assert.That(expected[at + 3]).IsEqualTo(1);
            await Assert.That(patch.TryGetClosestPoint(query, out var closest)).IsTrue();
            await CheckWitness(patch, query, closest);
            var hit = closest.SurfacePoint;
            await Assert.That(hit.Distance).IsLessThanOrEqualTo(samples.Min(point => point.OffsetFrom(query).Length) + 2e-11);
            await Assert.That(hit.Distance).IsEqualTo(expected[at + 7]).Within(1e-7);
            await Assert.That(hit.Point.OffsetFrom(Point(expected, at + 4)).Length).IsLessThanOrEqualTo(9e-5);
            var nativeNormal = Vector(expected, at + 10);
            await Assert.That(closest.Normal.GetValueOrDefault().Subtract(nativeNormal).Length).IsLessThanOrEqualTo(9e-5);
        }
        await Assert.That(expected.Length / 13).IsEqualTo(40);
    }

    /// <summary>Verifies a strict cutoff in model units, including the next representable value above the closest distance.</summary>
    [Test]
    [Arguments("ssi-closest-no-limit", double.PositiveInfinity, true)]
    [Arguments("ssi-closest-zero-limit", 0d, false)]
    [Arguments("ssi-closest-short-limit", .9, false)]
    [Arguments("ssi-closest-equal-limit", 1d, false)]
    [Arguments("ssi-closest-next-limit", 1.0000000000000002, true)]
    [Arguments("ssi-closest-long-limit", 1.000001, true)]
    public async Task Should_apply_the_distance_cutoff_in_the_original_model_units(string name, double limit, bool accept)
    {
        var native = (await SplineImplicitFieldTests.ReadObservations())[name];
        var patch = Plane(new(0, 0, 1, 1));
        var wanted = Point(native, 0);
        await Assert.That(patch.TryGetClosestPoint(wanted, out var closest, limit)).IsEqualTo(accept);
        if (name == "ssi-closest-next-limit")
            await Assert.That(native[3]).IsEqualTo(0);
        else
            await Assert.That(accept).IsEqualTo(native[3] != 0);
        if (!accept)
        {
            await Assert.That(closest).IsEqualTo(default(SplinePatchClosestPoint));
            return;
        }
        await CheckWitness(patch, wanted, closest);
        await Assert.That(closest.SurfacePoint.Distance).IsEqualTo(1);
        await Assert.That(closest.SurfacePoint.Point).IsEqualTo(new Point3d(1, .25, 0));
        await Assert.That(closest.Normal.GetValueOrDefault()).IsEqualTo(new Vector3d(0, 0, 1));
    }

    /// <summary>Verifies bounded rational and degenerate minima and the optional regular normal against SSI.</summary>
    [Test]
    [Arguments("ssi-closest-corner")]
    [Arguments("ssi-closest-radial-interior")]
    [Arguments("ssi-closest-radial-edge")]
    [Arguments("ssi-closest-period-axis")]
    [Arguments("ssi-closest-pole")]
    [Arguments("ssi-closest-point-chart")]
    public async Task Should_match_the_native_boundary_rational_and_degenerate_minima(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var patch = name switch
        {
            "ssi-closest-corner" => Plane(new(0, 0, 1, 1)),
            "ssi-closest-pole" => Radial(new ConeFaceLabel(Frame3d.Identity, 0, Math.PI / 6), new(0, 0, Math.Tau, 2)),
            "ssi-closest-point-chart" => PointChart(),
            _ => Cylinder(),
        };
        var target = Point(expected, 0);
        await Assert.That(expected[3]).IsEqualTo(1);
        await Assert.That(patch.TryGetClosestPoint(target, out var closest)).IsTrue();
        await CheckWitness(patch, target, closest);
        var hit = closest.SurfacePoint;
        await Assert.That(hit.Distance).IsEqualTo(expected[7]).Within(2e-9);
        if (name == "ssi-closest-period-axis")
        {
            await Assert.That(hit.HasMultipleSolutions).IsTrue();
            await Assert.That(double.Hypot(hit.Point.X, hit.Point.Y)).IsEqualTo(1.4).Within(2e-13);
            await Assert.That(hit.Point.Z).IsEqualTo(.88).Within(2e-13);
            return;
        }
        await Assert.That(hit.Point.OffsetFrom(Point(expected, 4)).Length).IsLessThanOrEqualTo(1e-7);
        var nativeNormal = Vector(expected, 10);
        if (nativeNormal == default)
        {
            await Assert.That(closest.Normal).IsNull();
            await Assert.That(hit.HasMultipleSolutions).IsTrue();
        }
        else
        {
            await Assert.That(closest.Normal.HasValue).IsTrue();
            await Assert.That(closest.Normal!.Value.Subtract(nativeNormal).Length).IsLessThanOrEqualTo(1e-7);
            var domain = patch.Surface.ActiveSurfaceBounds;
            var uv = new Point2d((hit.Parameters.X - domain.Min.X) / domain.Width, (hit.Parameters.Y - domain.Min.Y) / domain.Height);
            await Assert.That(uv.OffsetFrom(new(expected[8], expected[9])).Length).IsLessThanOrEqualTo(1e-7);
        }
    }

    /// <summary>Verifies an extracted rectangle and the UV preference on a collapsed family of exact closest points.</summary>
    [Test]
    public async Task Should_stay_in_the_working_rectangle_and_preserve_a_valid_pole_preference()
    {
        var large = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(-2, -2, 2, 2));
        var bounded = SurfaceIntersections.PrepareSplineIntersectionPatch(large, new Bounds2d(.2, -.4, .8, .6));
        await Assert.That(bounded.TryGetClosestPoint(default, out var closest)).IsTrue();
        await Assert.That(closest.SurfacePoint.Parameters.OffsetFrom(new(.2, 0)).Length).IsLessThanOrEqualTo(2e-14);
        await Assert.That(closest.SurfacePoint.Distance).IsEqualTo(.2).Within(2e-14);

        var cap = Radial(new ConeFaceLabel(Frame3d.Identity, 0, Math.PI / 6), new(0, 0, Math.Tau, 2));
        var prefer = new Point2d(.43, 0);
        await Assert.That(cap.TryGetClosestPoint(new(0, 0, -.4), out var pole, .401, prefer)).IsTrue();
        await Assert.That(pole.SurfacePoint.Parameters.OffsetFrom(prefer).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(pole.Normal).IsNull();
    }

    /// <summary>Verifies the finite-input contract independently of whether the cutoff admits a witness.</summary>
    [Test]
    public async Task Should_reject_invalid_coordinates_and_cutoffs()
    {
        var patch = Plane(new(0, 0, 1, 1));
        await Assert.That(() => patch.TryGetClosestPoint(default, out _, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.TryGetClosestPoint(default, out _, -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.TryGetClosestPoint(new(double.PositiveInfinity, 0, 0), out _)).Throws<ArgumentException>();
        await Assert.That(() => patch.TryGetClosestPoint(default, out _, 0, new(double.NaN, 0))).Throws<ArgumentException>();
    }

    private static async Task CheckWitness(PreparedSplineIntersectionPatch patch, Point3d target, SplinePatchClosestPoint closest)
    {
        var hit = closest.SurfacePoint;
        await Assert.That(patch.Surface.ActiveSurfaceBounds.Contains(hit.Parameters)).IsTrue();
        var lift = patch.Surface.Evaluate(hit.Parameters.X, hit.Parameters.Y);
        await Assert.That(hit.Point).IsEqualTo(lift);
        await Assert.That(hit.Distance).IsEqualTo(hit.Point.OffsetFrom(target).Length);
        if (closest.Normal is { } normal)
            await Assert.That(normal.Length).IsEqualTo(1).Within(2e-13);
    }

    private static Point3d Point(double[] array, int at) => new(array[at], array[at + 1], array[at + 2]);
    private static Vector3d Vector(double[] array, int at) => new(array[at], array[at + 1], array[at + 2]);

    internal static PreparedSplineIntersectionPatch Cylinder() =>
        Radial(new CylinderFaceLabel(Frame3d.Identity, 1.4), new(0, .2, Math.PI, 1.7));

    internal static PreparedSplineIntersectionPatch PointChart() =>
        SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(1, -2, .5), new(1, -2, .5), new(1, -2, .5), new(1, -2, .5)], [0, 0, 1, 1], [0, 0, 1, 1]));

    private static PreparedSplineIntersectionPatch Plane(Bounds2d domain) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(new(default, new(1, 0, 0), new(0, 1, 0)), domain);

    private static PreparedSplineIntersectionPatch Radial(IBrepFaceLabel label, Bounds2d domain) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(SurfaceSplineForm.CreateOnOwnArcs(label, domain));

    private static PreparedSplineIntersectionPatch Bicubic()
    {
        var points = new Point3d[20];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 4; j++)
        {
            var x = 2d * i;
            var y = 2d * j;
            points[4 * i + j] = new(x, y, 2 * Math.Sin(.7 * x) + Math.Cos(.9 * y));
        }
        return SurfaceIntersections.PrepareSplineIntersectionPatch(
            new BSplineSurface(3, 3, points, [0, 0, 0, 0, .4, 1, 1, 1, 1], [0, 0, 0, 0, 1, 1, 1, 1]));
    }
}
