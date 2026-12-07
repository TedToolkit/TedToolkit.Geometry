using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.ThreadCatalogueRecordTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class VertexChamferPlanTests
{
    private const string Fixture = "vertex_chamfer_plan";
    private const string Override = "TEDTOOLKIT_VERTEX_CHAMFER_PLAN_REFERENCE";

    [Test]
    [Arguments("orthogonal")]
    [Arguments("axis-tie")]
    [Arguments("axis-tie-reversed")]
    [Arguments("skew-translated")]
    [Arguments("separate-cuts-on-shared-edge")]
    [Arguments("touching-cuts-on-shared-edge")]
    [Arguments("overlapping-cuts-on-shared-edge")]
    [Arguments("pick-within")]
    [Arguments("pick-outside")]
    [Arguments("negative-reach")]
    [Arguments("twice")]
    [Arguments("two-edges")]
    [Arguments("curved-edge")]
    [Arguments("coplanar")]
    [Arguments("zero-length-edge")]
    [Arguments("zero-distance")]
    [Arguments("negative-distance")]
    [Arguments("distance-at-end")]
    [Arguments("distance-near-end")]
    [Arguments("nonfinite-distance")]
    [Arguments("nonfinite-pick")]
    [Arguments("nonfinite-reach")]
    [Arguments("empty")]
    public async Task Should_match_the_prepared_corner_plan_and_report_the_first_refusal(string key)
    {
        var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Override, key);
        var input = native.GetProperty("corners").EnumerateArray().Select(Corner).ToArray();
        var restored = key.StartsWith("nonfinite-", StringComparison.Ordinal) ? input :
            JsonSerializer.Deserialize<VertexChamferCornerRecord[]>(JsonSerializer.Serialize(input))!;
        var expected = native.GetProperty("refused").GetString();
        var success = VertexChamferOperations.TryPlan(restored, Number(native.GetProperty("reach")), out var cuts, out var refusal);
        await Assert.That(success).IsEqualTo(expected is null);
        if (!success)
        {
            await Assert.That(cuts.Length).IsEqualTo(0);
            await Assert.That(refusal.Kind.ToString()).IsEqualTo(expected);
            if (refusal.Kind == VertexChamferRefusalKindRecord.Overlap)
            {
                await Assert.That(refusal.Distance.GetValueOrDefault() + refusal.OtherDistance.GetValueOrDefault()).IsGreaterThanOrEqualTo(refusal.EdgeLength!.Value);
                await Assert.That(refusal.Vertex.HasValue && refusal.OtherVertex.HasValue).IsTrue();
            }
            return;
        }

        var roundTrip = JsonSerializer.Deserialize<VertexChamferCutRecord[]>(JsonSerializer.Serialize(cuts))!;
        var discrepancies = new List<string>();
        Compare(JsonSerializer.SerializeToElement(roundTrip.Select(Cut)), native.GetProperty("cuts"), key, discrepancies);
        await Assert.That(string.Join(Environment.NewLine, discrepancies)).IsEqualTo(string.Empty);
        foreach (var cut in roundTrip)
            await CheckTool(cut);
    }

    private static async Task CheckTool(VertexChamferCutRecord cut)
    {
        await Assert.That(cut.Volume).IsGreaterThan(0);
        await Assert.That(cut.Area).IsGreaterThan(0);
        await Assert.That(cut.Tool.Length).IsEqualTo(4);
        foreach (var point in cut.Points)
        {
            await Assert.That(Signed(cut.Plane, point)).IsEqualTo(0).Within(1e-10);
            foreach (var halfSpace in cut.Tool)
                await Assert.That(Signed(halfSpace, point)).IsLessThanOrEqualTo(1e-10);
        }
    }

    private static double Signed(VertexChamferPlaneRecord plane, Coordinate3 point) =>
        plane.Normal.X * point.X + plane.Normal.Y * point.Y + plane.Normal.Z * point.Z - plane.Offset;

    private static VertexChamferCornerRecord Corner(JsonElement row)
    {
        var distances = row.GetProperty("distances");
        return new(row.GetProperty("vertex").GetInt32(), Point(row.GetProperty("pick")), Point(row.GetProperty("at")),
            [.. row.GetProperty("edges").EnumerateArray().Select(e => new VertexChamferEdgeRecord(e[0].GetInt32(), e[1].ValueKind == JsonValueKind.Null ? null : Point(e[1])))],
            new(Number(distances[0]), Number(distances[1]), Number(distances[2])));
    }

    private static object Cut(VertexChamferCutRecord cut) => new
    {
        vertex = cut.Vertex, edges = cut.Edges, points = cut.Points.Select(Coordinates), plane = Plane(cut.Plane), tool = cut.Tool.Select(Plane),
        volume = cut.Volume, area = cut.Area,
    };

    private static Coordinate3 Point(JsonElement row) => new(Number(row[0]), Number(row[1]), Number(row[2]));
    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? double.NaN : value.GetDouble();
    private static object[] Plane(VertexChamferPlaneRecord plane) => [Coordinates(plane.Normal), plane.Offset];
    private static double[] Coordinates(Coordinate3 point) => [point.X, point.Y, point.Z];
}
