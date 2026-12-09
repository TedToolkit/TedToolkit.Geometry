// Adapts solidcore-convert/tests/brep.rs::lumps_and_solids_touching_along_an_edge_go_round.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeSeparatedPlanarSolidsWriterTests
{
    /// <summary>Writes the pinned two-solid Boolean union as separate native material regions.</summary>
    [Test]
    public async Task Should_round_trip_the_pinned_separated_boolean_boxes()
    {
        var left = Box(default, 1, 1, 1);
        var right = Box(new(3, 0, 0), 1, 1, 1);
        var record = BrepOperations.Boolean(left, right, BrepBooleanOperation.Union);

        var file = await CheckRoundTrip(record, 2, 12, new(.5, .5, .5), new(3.5, .5, .5), new(2, .5, .5));

        await Assert.That(file.Solid.GetProperty("regions").EnumerateArray()
            .Select(region => region.GetProperty("shells").GetArrayLength()).SequenceEqual(new[] { 2, 1, 1 })).IsTrue();
    }

    /// <summary>Preserves the saved native shell and radial directions under either compact side representation.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_historical_native_material_shells(bool reverseCompactSides)
    {
        var archive = await ReadNative("disjoint-body");
        var record = BrepConverter.FromSolidCoreRecord(archive);
        if (reverseCompactSides)
            record = ReverseCompactSides(record);

        var file = await CheckRoundTrip(record, 16, 48, new(1, 1, 1), new(5, 4, 5), new(3, 2, 3));

        foreach (var key in new[] { "regions", "shells" })
            await Assert.That(JsonElement.DeepEquals(archive.GetProperty(key), file.Solid.GetProperty(key))).IsTrue().Because(key);
        var archivedEdges = archive.GetProperty("edges").EnumerateArray();
        var writtenEdges = file.Solid.GetProperty("edges").EnumerateArray();
        foreach (var (archived, written) in archivedEdges.Zip(writtenEdges))
            await Assert.That(JsonElement.DeepEquals(archived.GetProperty("uses"), written.GetProperty("uses"))).IsTrue();
    }

    /// <summary>Refuses separate topology at edge contact and at clearance below the boundary allowance.</summary>
    [Test]
    [Arguments("copied-edge-body")]
    [Arguments("near-body")]
    public async Task Should_refuse_historical_pairs_without_certified_clearance(string name)
    {
        var record = BrepConverter.FromSolidCoreRecord(await ReadNative(name));
        record.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(record))
            .Throws<NotSupportedException>().WithMessageMatching("*strictly separated bounds*");
    }

    /// <summary>Refuses two authored material regions whose rectangular volumes overlap.</summary>
    [Test]
    public async Task Should_refuse_overlapping_rectangular_materials()
    {
        var left = Box(default, 2, 2, 2);
        var right = Box(new(1, 1, 1), 2, 2, 2);
        var record = BrepRecord.CreateMaterialCompound([left, right]).Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(record))
            .Throws<NotSupportedException>().WithMessageMatching("*strictly separated bounds*");
    }

    /// <summary>Accounts for held edge and vertex bands even when the two affine chart hulls clear each other.</summary>
    [Test]
    public async Task Should_include_held_carriers_in_the_clearance_certificate()
    {
        const double zone = 1d / 16384;
        const double chartGap = 2.5 * zone;
        const double carrierShift = .375 * zone;
        var initialLeft = Box(default, 1, 1, 1);
        var initialRight = Box(new(1 + chartGap, 0, 0), 1, 1, 1);
        var left = ShiftHeldX(initialLeft, carrierShift);
        var right = ShiftHeldX(initialRight, -carrierShift);
        await Assert.That(initialRight.Vertices.Min(vertex => vertex.Point.X) - initialLeft.Vertices.Max(vertex => vertex.Point.X))
            .IsEqualTo(chartGap);
        await Assert.That(right.Vertices.Min(vertex => vertex.Point.X) - left.Vertices.Max(vertex => vertex.Point.X))
            .IsEqualTo(1.75 * zone);
        foreach (var part in new[] { left, right })
            await Assert.That(BrepConverter.ToKernel(part, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var record = BrepRecord.CreateMaterialCompound([left, right]).Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(record))
            .Throws<NotSupportedException>().WithMessageMatching("*strictly separated bounds*");

        static BrepRecord ShiftHeldX(BrepRecord source, double shift) => source with
        {
            Tolerance = zone,
            Vertices = [.. source.Vertices.Select(vertex => vertex with
            {
                Point = vertex.Point with { X = vertex.Point.X + shift }, Tolerance = zone,
            })],
            Edges = [.. source.Edges.Select(edge => edge with
            {
                Curve = ShiftLine((SegmentRecord)edge.Curve, shift), Tolerance = zone,
            })],
        };

        static SegmentRecord ShiftLine(SegmentRecord line, double shift) => line with
        {
            Start = line.Start with { X = line.Start.X + shift }, End = line.End with { X = line.End.X + shift },
        };
    }

    /// <summary>Refuses separated rotated solids when no world axis separates their complete bounds.</summary>
    [Test]
    public async Task Should_refuse_diagonal_separation_with_overlapping_world_bounds()
    {
        // (x, y, z) -> (x-y, x+y, z) keeps the sides orthogonal and all authored coordinates exact.
        // The original Y intervals [0,1] and [2,3] are disjoint, while every projected world interval overlaps.
        var left = RotateAndScaleBox(Box(default, 6, 1, 1));
        var right = RotateAndScaleBox(Box(new(0, 2, 0), 6, 1, 1));
        var a = left.Vertices.Select(vertex => vertex.Point).ToArray();
        var b = right.Vertices.Select(vertex => vertex.Point).ToArray();
        await Assert.That(a.Max(point => point.Y - point.X)).IsLessThan(b.Min(point => point.Y - point.X));
        await Assert.That(Overlaps(point => point.X) && Overlaps(point => point.Y) && Overlaps(point => point.Z)).IsTrue();
        await Assert.That(BrepConverter.ToSolidCoreNative(left).Solid.GetProperty("faces").GetArrayLength()).IsEqualTo(6);
        await Assert.That(BrepConverter.ToSolidCoreNative(right).Solid.GetProperty("faces").GetArrayLength()).IsEqualTo(6);

        var record = BrepRecord.CreateMaterialCompound([left, right]).Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(record))
            .Throws<NotSupportedException>().WithMessageMatching("*strictly separated bounds*");

        bool Overlaps(Func<Coordinate3, double> axis) => a.Max(axis) > b.Min(axis) && b.Max(axis) > a.Min(axis);
    }

    private static async Task<SolidCoreNativeBrepFile> CheckRoundTrip(BrepRecord record, double volume, double area,
        Point3d left, Point3d right, Point3d outside)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(record, preserveBoundaries: true).Encode();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        var reopened = BrepConverter.FromSolidCoreNative(decoded);
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);

        await Assert.That(HasNativeObjectOrder(decoded.Payload)).IsTrue();
        await Assert.That(decoded.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(decoded.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That(decoded.Solid.GetProperty("shells").GetArrayLength()).IsEqualTo(2);
        await Assert.That((body.Shells.Length, body.Regions.Length)).IsEqualTo((4, 3));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((12, 24, 16));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(volume).Within(1e-8);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(1e-8);
        await Assert.That(body.ClassifyPoint(left, includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(right, includeBoundary: false).Region).IsEqualTo(new BrepRegionId(2));
        await Assert.That(body.ClassifyPoint(outside, includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(Enumerable.Range(0, body.Edges.Length).All(edge => body.GetRadialEdgeUses(new(edge)).Length == 2)).IsTrue();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(reopened, preserveBoundaries: true).Encode())).IsTrue();
        return decoded;
    }

    private static BrepRecord Box(Vector3d offset, double x, double y, double z) =>
        BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(offset), x, y, z));

    private static BrepRecord RotateAndScaleBox(BrepRecord source) => source with
    {
        Faces = [.. source.Faces.Select(face => face with { Plane = MovePlane(face.Plane!) })],
        Vertices = [.. source.Vertices.Select(vertex => vertex with { Point = Move(vertex.Point) })],
        Edges = [.. source.Edges.Select(edge => edge with { Curve = MoveEdge((SegmentRecord)edge.Curve) })],
    };

    private static PlanarSurfaceRecord MovePlane(PlanarSurfaceRecord plane) => plane switch
    {
        PlaneSurfaceRecord vectors => new PlaneSurfaceRecord(Move(vectors.Origin), Move(vectors.AxisU), Move(vectors.AxisV)),
        PlaneThroughPointsRecord points => new PlaneThroughPointsRecord(Move(points.Origin), Move(points.PointU), Move(points.PointV)),
        _ => throw new InvalidOperationException("The box face has no affine plane."),
    };

    private static SegmentRecord MoveEdge(SegmentRecord line) => line with { Start = Move(line.Start), End = Move(line.End) };

    private static Coordinate3 Move(Coordinate3 point) => new(point.X - point.Y, point.X + point.Y, point.Z);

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
        var (native, _) = await SolidCoreReference.ReadRecord("record_queries", "TEDTOOLKIT_RECORD_QUERIES_REFERENCE", name);
        return native;
    }
}
