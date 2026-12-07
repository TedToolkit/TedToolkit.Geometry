using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class NamedSketchPlaneTests
{
    [Test]
    [Arguments("xy", "XY")]
    [Arguments("xz", "xZ")]
    [Arguments("yz", "yZ")]
    [Arguments("top", "top")]
    [Arguments("front", "FrOnT")]
    [Arguments("right", "rIgHt")]
    [Arguments("unknown", "ZX")]
    [Arguments("spaced", " XZ")]
    [Arguments("empty", "")]
    [Arguments("unicode", "ＸＹ")]
    public async Task Should_resolve_standard_plane_names_with_the_native_oriented_axes(string key, string name)
    {
        var native = await SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");
        var row = native["sketch-plane-" + key];
        await Assert.That(SketchPlaneRecord.TryGetNamed(name, out var plane)).IsEqualTo(row[0] == 1);
        if (row[0] == 0)
        {
            await Assert.That(plane).IsEqualTo(default(SketchPlaneRecord));
            return;
        }

        await Assert.That(plane).IsEqualTo(new SketchPlaneRecord(new(row[1], row[2], row[3]),
            new(row[4], row[5], row[6]), new(row[7], row[8], row[9])));
        var frame = FrameConverter.ToKernel(plane);
        var point = frame.EvaluatePlane(new(2, 3));
        await Assert.That(point).IsEqualTo(new Point3d(row[1] + 2 * row[4] + 3 * row[7],
            row[2] + 2 * row[5] + 3 * row[8], row[3] + 2 * row[6] + 3 * row[9]));
        await Assert.That(frame.DropToPlane(point)).IsEqualTo(new Point2d(2, 3));
        await Assert.That(FrameConverter.ToSketchPlaneRecord(frame)).IsEqualTo(plane);
    }
}
