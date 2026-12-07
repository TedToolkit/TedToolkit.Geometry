using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetSweepPlanTests
{
    [Test]
    [Arguments("orthogonalized-downward")]
    [Arguments("outside-design")]
    [Arguments("on-design-limit")]
    [Arguments("oblique")]
    [Arguments("zero-depth")]
    [Arguments("invalid-frame")]
    [Arguments("zero-area")]
    [Arguments("analytic-circle")]
    [Arguments("same-points-without-provenance")]
    [Arguments("wrong-circle-count")]
    [Arguments("invalid-circle-sampling")]
    [Arguments("analytic-hole")]
    public async Task Should_match_source_prism_plan_and_refusal(string key)
    {
        var reference = await Read(key);
        var extrusion = Extrusion(reference.GetProperty("input"));
        var accepted = FacetExchangeOperations.TryPlanPrism(extrusion, reference.GetProperty("limit").GetDouble(),
            reference.GetProperty("samples").GetInt32(), out var plan, out var refusal);
        var expectedRefusal = reference.GetProperty("refusal").GetString();
        await Assert.That(accepted).IsEqualTo(expectedRefusal == "None");
        await Assert.That(refusal.ToString()).IsEqualTo(expectedRefusal);
        if (plan is not null)
        {
            var restored = JsonSerializer.Deserialize<FacetSweepPlanRecord>(JsonSerializer.Serialize(plan))!;
            await CheckPlan(restored, reference.GetProperty("plans")[0]);
        }
    }

    [Test]
    [Arguments("opposed-in-one-slab")]
    [Arguments("flush-extension")]
    [Arguments("distinct-slabs")]
    [Arguments("shallow-opening-omitted")]
    [Arguments("empty-slab-retained")]
    [Arguments("oblique-opening-refusal")]
    [Arguments("invalid-opening-frame")]
    public async Task Should_match_source_slab_grouping_projection_and_opening_refusals(string key)
    {
        var reference = await Read(key);
        var extrusion = Extrusion(reference.GetProperty("input"));
        var openings = reference.GetProperty("openings").EnumerateArray().Select(Extrusion).ToArray();
        var accepted = FacetExchangeOperations.TryPlanOpeningSlabs(extrusion, openings, reference.GetProperty("samples").GetInt32(),
            out var plans, out var refusal);
        var expectedRefusal = reference.GetProperty("refusal").GetString();
        await Assert.That(accepted).IsEqualTo(expectedRefusal == "None");
        await Assert.That(refusal.ToString()).IsEqualTo(expectedRefusal);
        var expected = reference.GetProperty("plans");
        await Assert.That(plans.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < plans.Length; i++)
            await CheckPlan(plans[i], expected[i]);
    }

    private static async Task CheckPlan(FacetSweepPlanRecord plan, JsonElement expected)
    {
        await CheckCoordinate(plan.Frame.Origin, Spatial(expected.GetProperty("origin")));
        await CheckCoordinate(plan.Frame.XAxis, Spatial(expected.GetProperty("x")));
        await CheckCoordinate(plan.Frame.YAxis, Spatial(expected.GetProperty("y")));
        await Assert.That(plan.Start).IsEqualTo(expected.GetProperty("start").GetDouble()).Within(1e-10);
        await Assert.That(plan.End).IsEqualTo(expected.GetProperty("end").GetDouble()).Within(1e-10);
        var regions = expected.GetProperty("regions");
        await Assert.That(plan.Regions.Length).IsEqualTo(regions.GetArrayLength());
        for (var i = 0; i < plan.Regions.Length; i++)
        {
            var region = plan.Regions[i];
            await CheckRing(region.Outer, regions[i].GetProperty("outer"));
            var holes = regions[i].GetProperty("holes");
            await Assert.That(region.Holes.Length).IsEqualTo(holes.GetArrayLength());
            for (var j = 0; j < region.Holes.Length; j++)
                await CheckRing(region.Holes[j], holes[j]);
        }
    }

    private static async Task CheckRing(FacetSweepRingRecord ring, JsonElement expected)
    {
        if (ring is FacetSweepRingRecord.Circle circle)
        {
            await Assert.That(expected.GetProperty("kind").GetString()).IsEqualTo("circle");
            var center = Planar(expected.GetProperty("center"));
            await Assert.That(circle.Center.X).IsEqualTo(center.X).Within(1e-10);
            await Assert.That(circle.Center.Y).IsEqualTo(center.Y).Within(1e-10);
            await Assert.That(circle.Radius).IsEqualTo(expected.GetProperty("radius").GetDouble()).Within(1e-10);
            await Assert.That(circle.CounterClockwise).IsEqualTo(expected.GetProperty("ccw").GetBoolean());
        }
        else
        {
            await Assert.That(expected.GetProperty("kind").GetString()).IsEqualTo("polygon");
            var polygon = (FacetSweepRingRecord.Polygon)ring;
            var corners = expected.GetProperty("corners");
            await Assert.That(polygon.Corners.Length).IsEqualTo(corners.GetArrayLength());
            for (var i = 0; i < polygon.Corners.Length; i++)
            {
                var point = Planar(corners[i]);
                await Assert.That(polygon.Corners[i].X).IsEqualTo(point.X).Within(1e-10);
                await Assert.That(polygon.Corners[i].Y).IsEqualTo(point.Y).Within(1e-10);
            }
        }
    }

    private static FacetProfileExtrusionRecord Extrusion(JsonElement source)
    {
        var rawPlacement = source.GetProperty("placement");
        var placement = new FacetPlacementRecord(Spatial(rawPlacement.GetProperty("origin")),
            Spatial(rawPlacement.GetProperty("x")), Spatial(rawPlacement.GetProperty("z")));
        var holes = source.GetProperty("holes").EnumerateArray()
            .Select(hole => hole.EnumerateArray().Select(Planar).ToImmutableArray()).ToImmutableArray();
        var analytic = source.GetProperty("analytic").EnumerateArray().Select(b => b.GetBoolean()).ToImmutableArray();
        return new([.. source.GetProperty("outer").EnumerateArray().Select(Planar)], holes, source.GetProperty("depth").GetDouble(),
            Spatial(source.GetProperty("direction")), placement, analytic);
    }

    private static async Task CheckCoordinate(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-10);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-10);
    }

    private static Coordinate2 Planar(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble());
    private static Coordinate3 Spatial(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_sweep_plans", "TEDTOOLKIT_FACET_SWEEP_PLANS_REFERENCE", key)).Record;
}
