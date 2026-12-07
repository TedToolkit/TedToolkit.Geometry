using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetTubeTests
{
    [Test]
    [Arguments("vertical")]
    [Arguments("horizontal")]
    [Arguments("oblique")]
    [Arguments("negative-axis")]
    [Arguments("right-angle")]
    [Arguments("hollow")]
    [Arguments("hollow-mitres")]
    [Arguments("near-hairpin")]
    [Arguments("repeated-path-points")]
    [Arguments("minimum-section")]
    [Arguments("collapsed-path")]
    [Arguments("empty-path")]
    [Arguments("too-few-sides")]
    [Arguments("nonpositive-radius")]
    [Arguments("zero-bore")]
    [Arguments("bore-equals-radius")]
    public async Task Should_match_the_pinned_transport_caps_and_mesh_bounds(string key)
    {
        var expected = (await SolidCoreReference.ReadRecord("facet_tubes", "TEDTOOLKIT_FACET_TUBES_REFERENCE", key)).Record;
        var path = expected.GetProperty("path").EnumerateArray().Select(Point).ToArray();
        var radius = expected.GetProperty("radius").GetDouble();
        var bore = expected.GetProperty("bore");
        var sides = expected.GetProperty("sides").GetInt32();
        var success = FacetExchangeOperations.TryCreateTube(path, radius, sides, out var actual,
            bore.ValueKind == JsonValueKind.Null ? null : bore.GetDouble());
        var mesh = expected.GetProperty("mesh");
        await Assert.That(success).IsEqualTo(mesh.ValueKind != JsonValueKind.Null).Because(key);
        if (actual is null)
            return;

        var points = mesh.GetProperty("points");
        await Assert.That(actual.Positions.Length).IsEqualTo(points.GetArrayLength());
        for (var i = 0; i < actual.Positions.Length; i++)
            await MatchPoint(actual.Positions[i], Point(points[i]));
        var triangles = mesh.GetProperty("triangles").EnumerateArray().Select(t =>
            new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        await Assert.That(actual.Triangles.SequenceEqual(triangles)).IsTrue();
        var measures = FacetExchangeOperations.Measure(actual);
        await Assert.That(measures.IsClosed).IsEqualTo(mesh.GetProperty("closed").GetBoolean());
        await Assert.That(measures.SignedVolume).IsEqualTo(mesh.GetProperty("volume").GetDouble()).Within(1e-8);
        var bounds = measures.Bounds!.Value;
        var expectedBounds = mesh.GetProperty("bounds");
        await MatchPoint(bounds.Min, Point(expectedBounds[0]));
        await MatchPoint(bounds.Max, Point(expectedBounds[1]));
    }

    [Test]
    [Arguments(0d)]
    [Arguments(3d)]
    public async Task Should_enclose_the_sampled_cross_section_over_the_straight_path(double bore)
    {
        const int sides = 9;
        const double radius = 4;
        const double length = 50;
        var success = FacetExchangeOperations.TryCreateTube([new(0, 0, 0), new(0, 0, length)],
            radius, sides, out var tube, bore > 0 ? bore : null);
        await Assert.That(success).IsTrue();
        var measures = FacetExchangeOperations.Measure(tube!);
        var area = .5 * sides * (radius * radius - bore * bore) * Math.Sin(Math.Tau / sides);
        await Assert.That(measures.IsClosed).IsTrue();
        await Assert.That(measures.SignedVolume).IsEqualTo(area * length).Within(1e-9);
    }

    [Test]
    public async Task Should_refuse_nonfinite_and_unrepresentable_tube_inputs()
    {
        await Assert.That(FacetExchangeOperations.TryCreateTube([new(0, 0, 0), new(0, 0, 1)], 1,
            int.MaxValue, out var overflowing)).IsFalse();
        await Assert.That(overflowing).IsNull();
        await Assert.That(FacetExchangeOperations.TryCreateTube([new(0, 0, 0), new(double.NaN, 0, 1)], 1,
            8, out var nonfinite)).IsFalse();
        await Assert.That(nonfinite).IsNull();
    }

    private static Coordinate3 Point(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());

    private static async Task MatchPoint(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-10);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-10);
    }
}
