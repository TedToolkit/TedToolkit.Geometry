using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadPortableSolidTests
{
    [Test]
    public async Task Should_build_a_curved_solid_from_portable_supports_and_round_trip_its_record()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        var first = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(cylinder));
        var second = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(plane));
        var constructed = WeldBeadOperations.TryBuildSquareEndedSolid(circle, new(-.3, .6), first, second, 2, 2,
            0, 1e-4, out var solid, out var failure);
        await Assert.That(constructed).IsTrue().Because(failure.ToString());
        var json = JsonSerializer.Serialize(solid);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(5);
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(7.8).Within(2e-3);
    }

    [Test]
    public async Task Should_identify_an_unsupported_portable_face()
    {
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var first = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(sphere));
        var second = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(plane));
        var constructed = WeldBeadOperations.TryBuildSquareEndedSolid(circle, new(-.3, .6), first, second, 2, 2,
            0, 1e-4, out var solid, out var failure);
        await Assert.That(constructed).IsFalse();
        await Assert.That(solid).IsNull();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.FirstSupport);
    }

    [Test]
    public async Task Should_close_a_taper_and_a_round_in_their_curved_end_zones()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        var first = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(cylinder));
        var second = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(plane));
        var constructed = WeldBeadOperations.TryBuildCurvedSolid(circle, new(-.3, .6), first, second, 1, 1, 0,
            WeldBeadEnd.Taper, WeldBeadEnd.Round, 1e-4, out var solid, out var failure);
        await Assert.That(constructed).IsTrue().Because(failure.ToString());
        var body = BrepConverter.ToKernel(solid!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(9);
        var taperHeight = 1 / Math.Sqrt(2);
        var areaIntegral = 4.5 - 2 * taperHeight / 3 - 1d / 3;
        var centroidIntegral = 4.5 - 3 * taperHeight / 4 - (1 - 3 * Math.PI / 16);
        var volume = .5 * (areaIntegral - centroidIntegral / 15);
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(volume).Within(2e-3);
    }

    [Test]
    [Arguments(-1, 0)]
    [Arguments(0, 3)]
    public async Task Should_reject_an_unknown_shape_on_a_portable_full_circle_after_reading_the_supports(int start, int end)
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        var first = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(cylinder));
        var second = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(plane));
        var span = new ParameterInterval(-.3, Math.Tau - .3);
        var invalid = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(new SphereSurface3d(Frame3d.Identity, 5)));
        var built = WeldBeadOperations.TryBuildCurvedSolid(circle, span, invalid, second, 2, 2, 0,
            (WeldBeadEnd)start, (WeldBeadEnd)end, 1e-4, out var solid, out var failure);
        await Assert.That(built).IsFalse();
        await Assert.That(solid).IsNull();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.FirstSupport);

        built = WeldBeadOperations.TryBuildCurvedSolid(circle, span, first, second, 2, 2, 0,
            (WeldBeadEnd)start, (WeldBeadEnd)end, 1e-4, out solid, out failure);
        await Assert.That(built).IsFalse();
        await Assert.That(solid).IsNull();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.EndZones);
    }

    [Test]
    public async Task Should_join_four_segments_around_a_closed_weld_without_end_caps()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        var first = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(cylinder));
        var second = new WeldBeadSupportRecord(SurfaceConverter.ToRecord(plane));
        var constructed = WeldBeadOperations.TryBuildCurvedSolid(circle, new(-.3, Math.Tau - .3), first, second, 2, 2, 0,
            WeldBeadEnd.Taper, WeldBeadEnd.Round, 1e-4, out var solid, out var failure);
        await Assert.That(constructed).IsTrue().Because(failure.ToString());
        var body = BrepConverter.ToKernel(solid!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(12);
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(2 * (5 - 2d / 3) * Math.Tau).Within(.01);
    }
}
