// Adapts solidcore-convert/tests/brep.rs::a_void_goes_round_as_its_own_region_and_shell.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedPlanarVoidWriterTests
{
    /// <summary>Writes both shell orientations and their shared edge directions in the native canonical order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_native_box_cavity_and_its_radial_order(bool flipCompactSides)
    {
        var native = await ReadNative("stock-body");
        var source = BrepConverter.FromSolidCoreRecord(native);
        if (flipCompactSides)
            source = ReverseCompactSides(source);
        source.ValidateTopology(requireMatchingTrimParameters: true);

        var file = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true);
        var bytes = file.Encode();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        var result = BrepConverter.FromSolidCoreNative(decoded);

        await Assert.That(HasNativeObjectOrder(decoded.Payload)).IsTrue();
        await Assert.That(decoded.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(decoded.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        foreach (var name in new[] { "regions", "shells", "faces", "edges", "vertices" })
            await Assert.That(JsonElement.DeepEquals(native.GetProperty(name), decoded.Solid.GetProperty(name))).IsTrue().Because(name);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(result, preserveBoundaries: true).Encode())).IsTrue();
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((12, 24, 16));
        await Assert.That((body.Shells.Length, body.Regions.Length)).IsEqualTo((4, 3));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(448d).Within(1e-8);
        await Assert.That(body.ClassifyPoint(new(1, 1, 1), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(4, 4, 4), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(2));
        await Assert.That(body.ClassifyPoint(new(9, 9, 9), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
    }

    /// <summary>Refuses to write a cavity that touches or crosses the authored outer shell.</summary>
    [Test]
    [Arguments(-2d)]
    [Arguments(-2.25)]
    public async Task Should_refuse_a_cavity_without_positive_wall_clearance(double shift)
    {
        var original = BrepConverter.FromSolidCoreRecord(await ReadNative("stock-body"));
        var faces = original.Shells[original.Regions[2].Shells[0].Shell].Faces.Select(side => side.Face).ToHashSet();
        var edgeIds = faces.SelectMany(face => original.Faces[face].Loops)
            .SelectMany(loop => original.Loops[loop].Trims)
            .Select(trim => trim.Edge!.Value).ToHashSet();
        var vertices = edgeIds.SelectMany(edge => new[] { original.Edges[edge].StartVertex!.Value, original.Edges[edge].EndVertex!.Value })
            .ToHashSet();
        var record = original with
        {
            Faces = [.. original.Faces.Select((face, i) => faces.Contains(i)
                ? face with { Plane = ShiftPlane((PlaneSurfaceRecord)face.Plane!) } : face)],
            Edges = [.. original.Edges.Select((edge, i) => edgeIds.Contains(i)
                ? edge with { Curve = ShiftLine((SegmentRecord)edge.Curve) } : edge)],
            Vertices = [.. original.Vertices.Select((vertex, i) => vertices.Contains(i)
                ? vertex with { Point = Move(vertex.Point) } : vertex)],
        };
        record.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<NotSupportedException>();

        Coordinate3 Move(Coordinate3 point) => point with { X = point.X + shift };
        PlaneSurfaceRecord ShiftPlane(PlaneSurfaceRecord plane) => plane with { Origin = Move(plane.Origin) };
        SegmentRecord ShiftLine(SegmentRecord line) => line with { Start = Move(line.Start), End = Move(line.End) };
    }

    /// <summary>Keeps refusing mixed and nested-island arrangements outside the single-void writer.</summary>
    [Test]
    [Arguments("nested-body")]
    [Arguments("owned-body")]
    public async Task Should_refuse_additional_or_lower_dimensional_shells(string name)
    {
        var source = BrepConverter.FromSolidCoreRecord(await ReadNative(name));

        await Assert.That(() => BrepConverter.ToSolidCoreNative(source)).Throws<NotSupportedException>();
    }

    private static bool HasNativeObjectOrder(JsonElement value)
    {
        if (value.ValueKind == JsonValueKind.Array)
            return value.EnumerateArray().All(HasNativeObjectOrder);
        if (value.ValueKind != JsonValueKind.Object)
            return true;
        var properties = value.EnumerateObject().ToArray();
        var names = properties.Select(property => property.Name);
        return names.SequenceEqual(names.Order(StringComparer.Ordinal)) && properties.All(property => HasNativeObjectOrder(property.Value));
    }

    private static async Task<JsonElement> ReadNative(string name)
    {
        var (native, _) = await SolidCoreReference.ReadRecord("material_parts", "TEDTOOLKIT_MATERIAL_PARTS_REFERENCE", name);
        return native;
    }

    private static BrepRecord ReverseCompactSides(BrepRecord source) => source with
    {
        Shells = [.. source.Shells.Select(shell => shell with
        {
            Faces = [.. shell.Faces.Select(face => face with { IsReversed = !face.IsReversed })],
        })],
        Regions = [.. source.Regions.Select(region => region with
        {
            Shells = [.. region.Shells.Select(use => use with { IsReversed = !use.IsReversed })],
        })],
    };
}
