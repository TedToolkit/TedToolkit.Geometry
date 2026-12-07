using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SurfaceGeodesicOffsetTests
{
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d PlaneBox = new(0, 0, 20, 10);
    private static readonly Bounds2d CylinderBox = new(0, 0, Math.Tau, 10);
    private static readonly Bounds2d SphereBox = new(0, -Math.PI / 2, Math.Tau, Math.PI / 2);
    private static readonly ParameterInterval Unit = new(0, 1);

    [Test]
    [Arguments("plane-left", CurveOffsetSide.Left)]
    [Arguments("plane-right", CurveOffsetSide.Right)]
    [Arguments("cylinder-left", CurveOffsetSide.Left)]
    [Arguments("cylinder-right", CurveOffsetSide.Right)]
    [Arguments("sphere-left", CurveOffsetSide.Left)]
    [Arguments("sphere-right", CurveOffsetSide.Right)]
    [Arguments("cylinder-seam-left", CurveOffsetSide.Left)]
    [Arguments("cylinder-seam-right", CurveOffsetSide.Right)]
    [Arguments("plane-exit-right", CurveOffsetSide.Right)]
    public async Task Should_match_pinned_geodesic_offsets_and_closed_form_shapes(string name, CurveOffsetSide side)
    {
        var native = await ReadNative(name);
        var direction = side == CurveOffsetSide.Left ? 1 : -1;
        var (surface, box, guide, distance, tolerance, expected) = CreateCase(name, direction);
        var result = SurfaceGeodesicOffset.Create(surface, box, guide, Unit, distance, side, tolerance);

        await Assert.That(result.Curve.Degree).IsEqualTo(3);
        await Assert.That(result.Curve.DomainStart).IsEqualTo(0);
        await Assert.That(result.Curve.DomainEnd).IsEqualTo(1);
        await Assert.That(result.MaximumMidpointError).IsLessThanOrEqualTo(tolerance);
        if (name == "cylinder-seam-left")
        {
            // The pinned rational cylinder exceeds its step limit at the seam. The angular chart has an exact endpoint.
            await Assert.That(native.Single()).IsEqualTo(-2);
        }
        else
        {
            await Assert.That(native[1]).IsLessThanOrEqualTo(tolerance);
            await Assert.That(result.StationCount).IsEqualTo((int)native[0]);
            await CompareSamples(result.Curve, native, 2, 2 * tolerance);
        }
        for (var i = 0; i <= 200; i++)
        {
            var t = i / 200d;
            var difference = result.Curve.Evaluate(t).OffsetFrom(expected(t)).Length;
            await Assert.That(difference).IsLessThan(2 * tolerance);
        }
    }

    [Test]
    public async Task Should_refuse_a_geodesic_leaving_an_open_edge()
    {
        await Assert.That((await ReadNative("plane-exit-left")).Single()).IsEqualTo(-1);
        var guide = new LineSegment3d(new(2, 9, 0), new(18, 9, 0));
        await Assert.That(() => SurfaceGeodesicOffset.Create(Plane, PlaneBox, guide, Unit, 3,
            CurveOffsetSide.Left, 1e-6)).Throws<GeodesicOffsetException>();
    }

    [Test]
    [Arguments("zero-distance", 0d, 1e-6)]
    [Arguments("negative-distance", -1d, 1e-6)]
    [Arguments("nan-distance", double.NaN, 1e-6)]
    [Arguments("zero-tolerance", 1d, 0d)]
    [Arguments("infinite-tolerance", 1d, double.PositiveInfinity)]
    public async Task Should_reject_nonpositive_or_nonfinite_arguments_like_the_pinned_kernel(string name,
        double distance, double tolerance)
    {
        await Assert.That((await ReadNative(name)).Single()).IsEqualTo(-1);
        var guide = new LineSegment3d(new(2, 5, 0), new(18, 5, 0));
        await Assert.That(() => SurfaceGeodesicOffset.Create(Plane, PlaneBox, guide, Unit, distance,
            CurveOffsetSide.Left, tolerance)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_write_a_portable_cubic_from_the_same_one_face_operation_as_rust()
    {
        var native = await ReadNative("ops-plane");
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Plane, PlaneBox));
        var guide = new SegmentRecord(new(2, 5, 0), new(18, 5, 0));
        var result = CurveOperations.OffsetOnSurface(guide, sheet, 3, CurveOffsetSide.Left, 1e-6);
        await Assert.That(result.MaximumMidpointError).IsEqualTo(native[0]).Within(1e-9);
        await Assert.That(result.Curve.Degree).IsEqualTo(3);
        await CompareSamples(CurveConverter.ToKernel(result.Curve), native, 1, 1e-9);

        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 4));
        await Assert.That(() => CurveOperations.OffsetOnSurface(guide, box, 3, CurveOffsetSide.Left, 1e-6))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_follow_great_circles_from_a_tilted_guide_on_a_sphere()
    {
        const double distance = 2.3;
        const double radius = 10;
        const double inclination = .35;
        var axis = new Vector3d(0, -Math.Sin(inclination), Math.Cos(inclination));
        var frame = Frame3d.FromEulerAngles(inclination, 0, 0);
        var guide = new Circle3d(frame, radius);
        var interval = new ParameterInterval(.2, 1.8);
        var sphere = new SphereSurface3d(Frame3d.Identity, radius);
        var result = SurfaceGeodesicOffset.Create(sphere, SphereBox, guide, interval, distance, CurveOffsetSide.Left, 1e-8);
        await Assert.That(result.Curve.DomainStart).IsEqualTo(interval.Min);
        await Assert.That(result.Curve.DomainEnd).IsEqualTo(interval.Max);
        await Assert.That(result.StationCount).IsGreaterThan(17);
        await Assert.That(result.MaximumMidpointError).IsLessThanOrEqualTo(1e-8);
        for (var i = 0; i <= 40; i++)
        {
            var t = interval.Evaluate(i / 40d);
            var p = guide.Evaluate(t);
            var expected = default(Point3d).Along(p.OffsetFrom(default), Math.Cos(distance / radius))
                .Along(axis, radius * Math.Sin(distance / radius));
            await Assert.That(result.Curve.Evaluate(t).OffsetFrom(expected).Length).IsLessThan(2e-8);
        }
    }

    [Test]
    public async Task Should_refuse_wrapping_across_the_cut_of_a_partial_period()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var guide = new LineSegment3d(new(5, 0, 2), new(5, 0, 8));
        var partialBox = new Bounds2d(0, 0, Math.PI, 10);
        await Assert.That(() => SurfaceGeodesicOffset.Create(cylinder, partialBox, guide, Unit, 1,
            CurveOffsetSide.Left, 1e-6)).Throws<GeodesicOffsetException>();
        var offset = SurfaceGeodesicOffset.Create(cylinder, partialBox, guide, Unit, 1, CurveOffsetSide.Right, 1e-6);
        await Assert.That(offset.Curve.Evaluate(.5).OffsetFrom(CirclePoint(5, .2, 5)).Length).IsLessThan(1e-11);
    }

    [Test]
    public async Task Should_project_and_offset_a_tensor_product_spline_in_its_modeled_chart()
    {
        var plane = new PlanarSurface3d(default, new(2, 0, 0), new(1, 3, 0));
        var patch = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 4, 4)).Faces[0].Surface;
        var guide = new LineSegment3d(new(4, 6, 0), new(8, 6, 0));
        var curve = SurfaceGeodesicOffset.Create(patch, new(0, 0, 4, 4), guide, Unit, 2, CurveOffsetSide.Left, 1e-8).Curve;
        await Assert.That(curve.Evaluate(.3).OffsetFrom(new(5.2, 8, 0)).Length).IsLessThan(1e-9);
    }

    private static (ISurface3d Surface, Bounds2d Box, ICurve3d Guide, double Distance, double Tolerance,
        Func<double, Point3d> Expected) CreateCase(string name, int sign)
    {
        if (name.StartsWith("cylinder-seam", StringComparison.Ordinal))
            return (new CylinderSurface3d(Frame3d.Identity, 5), CylinderBox, Through(5, t => new(5, 0, 2 + 6 * t)), 1, 1e-6,
                t => CirclePoint(5, -.2 * sign, 2 + 6 * t));
        if (name.StartsWith("cylinder", StringComparison.Ordinal))
            return (new CylinderSurface3d(Frame3d.Identity, 5), CylinderBox, Through(65, t => CirclePoint(5, Math.Tau * t, 5)), 2, 1e-5,
                t => CirclePoint(5, Math.Tau * t, 5 + 2 * sign));
        if (name.StartsWith("sphere", StringComparison.Ordinal))
            return (new SphereSurface3d(Frame3d.Identity, 10), SphereBox, Through(65, t => CirclePoint(10, Math.Tau * t, 0)), 3, 1e-5,
                t => CirclePoint(10 * Math.Cos(.3), Math.Tau * t, 10 * Math.Sin(.3) * sign));
        var y = name.StartsWith("plane-exit", StringComparison.Ordinal) ? 9 : 5;
        return (Plane, PlaneBox, Through(5, t => new(2 + 16 * t, y, 0)), 3, 1e-6, t => new(2 + 16 * t, y + 3 * sign, 0));
    }

    private static Point3d CirclePoint(double radius, double angle, double z) =>
        new(radius * Math.Cos(angle), radius * Math.Sin(angle), z);

    private static BSplineCurve Through(int count, Func<double, Point3d> position)
    {
        var parameters = Enumerable.Range(0, count).Select(i => (double)i / (count - 1)).ToArray();
        return BSplineCurve.Interpolate(Array.ConvertAll(parameters, t => position(t)), parameters);
    }

    private static async Task<double[]> ReadNative(string name) =>
        (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))[$"geodesic-offset-{name}"];

    private static async Task CompareSamples(ICurve3d curve, double[] native, int start, double tolerance)
    {
        for (var i = 0; i <= 20; i++)
        {
            var index = start + 3 * i;
            var expected = new Point3d(native[index], native[index + 1], native[index + 2]);
            await Assert.That(curve.Evaluate(i / 20d).OffsetFrom(expected).Length).IsLessThan(tolerance);
        }
    }
}
