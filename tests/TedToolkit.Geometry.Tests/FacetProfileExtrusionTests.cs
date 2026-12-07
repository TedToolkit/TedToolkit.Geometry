using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetProfileExtrusionTests
{
    [Test]
    [Arguments("oblique-rotated")]
    [Arguments("positive-axis")]
    [Arguments("negative-axis")]
    [Arguments("in-plane")]
    [Arguments("zero-direction")]
    [Arguments("tiny-direction")]
    [Arguments("empty-profile")]
    [Arguments("short-hole-ignored")]
    [Arguments("reversed-rings")]
    [Arguments("concave-sweep")]
    public async Task Should_match_source_swept_bounds_volume_and_mesh(string key)
    {
        var source = await Read(key);
        var holes = source.GetProperty("holes").EnumerateArray()
            .Select(h => h.EnumerateArray().Select(Planar).ToImmutableArray()).ToImmutableArray();
        var record = new FacetProfileExtrusionRecord([.. source.GetProperty("outer").EnumerateArray().Select(Planar)],
            holes, source.GetProperty("depth").GetDouble(), Spatial(source.GetProperty("direction")), Placement(source.GetProperty("placement")));
        var input = JsonSerializer.Deserialize<FacetProfileExtrusionRecord>(JsonSerializer.Serialize(record))!;
        var measured = FacetExchangeOperations.Measure(input);
        await CheckPoint(measured.SweepVector, Spatial(source.GetProperty("vector")));
        await Assert.That(measured.Volume).IsEqualTo(source.GetProperty("volume").GetDouble()).Within(1e-8);
        var bounds = source.GetProperty("bounds");
        if (bounds.ValueKind == JsonValueKind.Null)
            await Assert.That(measured.Bounds).IsNull();
        else
        {
            var actual = measured.Bounds!.Value;
            await CheckPoint(actual.Min, Spatial(bounds[0]));
            await CheckPoint(actual.Max, Spatial(bounds[1]));
        }
        var expectedDirection = source.GetProperty("straightDown").ValueKind switch
        {
            JsonValueKind.True => FacetSweepDirection.NegativeNormal,
            JsonValueKind.False => FacetSweepDirection.PositiveNormal,
            _ => FacetSweepDirection.ObliqueOrDegenerate,
        };
        await Assert.That(measured.Direction).IsEqualTo(expectedDirection);
        var mesh = FacetExchangeOperations.CreateMesh(input);
        var points = source.GetProperty("points");
        await Assert.That(mesh.Positions.Length).IsEqualTo(points.GetArrayLength());
        for (var i = 0; i < mesh.Positions.Length; i++)
            await CheckPoint(mesh.Positions[i], Spatial(points[i]));
        var triangles = source.GetProperty("triangles").EnumerateArray()
            .Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        await Assert.That(mesh.Triangles.SequenceEqual(triangles)).IsTrue();
        var meshMeasures = FacetExchangeOperations.Measure(mesh);
        await Assert.That(meshMeasures.IsClosed).IsEqualTo(source.GetProperty("closed").GetBoolean());
        await Assert.That(meshMeasures.SignedVolume).IsEqualTo(source.GetProperty("meshVolume").GetDouble()).Within(1e-8);
    }

    [Test]
    [Arguments("identity-placement")]
    [Arguments("rotated-placement")]
    [Arguments("scaled-placement")]
    public async Task Should_match_source_placement_composition_and_vector_mapping(string key)
    {
        var reference = await Read(key);
        var parent = Placement(reference.GetProperty("parent"));
        var child = Placement(reference.GetProperty("child"));
        var placement = FacetExchangeOperations.ComposePlacements(parent, child);
        await Assert.That(placement).IsEqualTo(Placement(reference.GetProperty("combined")));
        var probe = Spatial(reference.GetProperty("probe"));
        await CheckPoint(FacetExchangeOperations.TransformPoint(placement, probe), Spatial(reference.GetProperty("placedPoint")));
        await CheckPoint(FacetExchangeOperations.TransformDirection(placement, probe), Spatial(reference.GetProperty("placedDirection")));
    }

    [Test]
    public async Task Should_match_source_heading_and_strict_overlap_threshold()
    {
        var reference = await Read("overlap-and-heading");
        var first = Bounds(reference.GetProperty("first"));
        var tolerance = reference.GetProperty("tolerance").GetDouble();
        var boxes = reference.GetProperty("second");
        var results = reference.GetProperty("overlaps");
        for (var i = 0; i < boxes.GetArrayLength(); i++)
            await Assert.That(FacetExchangeOperations.HavePositiveOverlap(first, Bounds(boxes[i]), tolerance)).IsEqualTo(results[i].GetBoolean());
        var heading = FacetExchangeOperations.GetHeadingDirection(reference.GetProperty("heading").GetDouble());
        var expected = Planar(reference.GetProperty("direction"));
        await Assert.That(heading.X).IsEqualTo(expected.X).Within(1e-12);
        await Assert.That(heading.Y).IsEqualTo(expected.Y).Within(1e-12);
    }

    private static FacetMeshBoundsRecord Bounds(JsonElement b) => new(Spatial(b[0]), Spatial(b[1]));

    private static FacetPlacementRecord Placement(JsonElement p) =>
        new(Spatial(p.GetProperty("origin")), Spatial(p.GetProperty("x")), Spatial(p.GetProperty("z")));

    private static Coordinate2 Planar(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble());
    private static Coordinate3 Spatial(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());

    private static async Task CheckPoint(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-9);
    }

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_profile_extrusion", "TEDTOOLKIT_FACET_PROFILE_EXTRUSION_REFERENCE", key)).Record;
}
