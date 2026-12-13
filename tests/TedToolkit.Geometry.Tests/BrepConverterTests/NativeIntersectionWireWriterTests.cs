using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeIntersectionWireWriterTests
{
    /// <summary>Writes the pinned ordered plane supports, polyline leader, trace tolerance, and wire topology.</summary>
    [Test]
    public async Task Should_write_the_native_plane_intersection_wire_with_its_authored_leader()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord("native_intersection_wire_write",
            "TEDTOOLKIT_NATIVE_INTERSECTION_WIRE_WRITE_REFERENCE", "intersection-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var bytes = BrepConverter.ToSolidCoreNative(record).Encode();
        var output = SolidCoreNativeBrepFile.Decode(bytes);

        await Assert.That(JsonElement.DeepEquals(solid, output.Solid)).IsTrue();
        var restored = BrepConverter.FromSolidCoreNative(output);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(body.GetRadialEdgeUses(new(0)).IsEmpty).IsTrue();
        var edge = body.GetEdge(new(0));
        var middle = native["intersection"];
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Midpoint)).IsEqualTo(new Point3d(middle[0], middle[1], middle[2]));
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored).Encode())).IsTrue();
    }
}
