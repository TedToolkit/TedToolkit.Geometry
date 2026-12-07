using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class StraightWeldBeadTests
{
    [Test]
    [Arguments("flat-asymmetric-weld")]
    [Arguments("convex-weld")]
    [Arguments("concave-weld")]
    [Arguments("overhanging-weld-face")]
    [Arguments("two-disjoint-spans")]
    [Arguments("touching-spans-merged")]
    [Arguments("overlapping-spans")]
    [Arguments("sagitta-past-limit")]
    public async Task Should_match_the_native_exact_weld_sweep_measures_and_caps(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("weld_bead_straight_solids", "TEDTOOLKIT_WELD_BEAD_STRAIGHT_SOLIDS_REFERENCE", key)).Record;
        var legs = input.GetProperty("legs");
        var spans = input.GetProperty("spans").EnumerateArray().Select(span => new WeldBeadSpan(span[0].GetDouble(), span[1].GetDouble())).ToArray();
        var accepted = WeldBeadOperations.TryCreateStraightSolids(Point(input.GetProperty("start")), Point(input.GetProperty("end")),
            Point(input.GetProperty("support1")), Point(input.GetProperty("support2")),
            new SetbackChamferRecord(legs[0].GetDouble(), legs[1].GetDouble(), Math.PI / 2),
            input.GetProperty("sagitta").GetDouble(), spans, out var records, out var failure);
        var expected = input.GetProperty("result");
        await Assert.That(accepted).IsEqualTo(expected.TryGetProperty("beads", out var native)).Because(key);
        if (!accepted)
        {
            await Assert.That(records.IsEmpty).IsTrue();
            await Assert.That(failure.Reason).IsEqualTo(key == "overlapping-spans"
                ? StraightWeldBeadRefusal.Spans : StraightWeldBeadRefusal.Section).Because(key);
            if (expected.TryGetProperty("fit", out var fit) && fit.ValueKind != JsonValueKind.Null)
            {
                await Assert.That(failure.SectionFailure.SuggestedMagnitude.HasValue).IsTrue();
                await Check(failure.SectionFailure.SuggestedMagnitude.GetValueOrDefault(), fit);
            }
            return;
        }
        await Assert.That(records.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < records.Length; i++)
        {
            var body = BrepConverter.ToKernel(records[i], validateTopology: true);
            await Assert.That(body.IsManifoldSolid).IsEqualTo(native[i].GetProperty("closed").GetBoolean());
            await Assert.That(body.Faces.Length).IsEqualTo(native[i].GetProperty("faces").GetInt32());
            await Check(body.GetVolume(1e-8), native[i].GetProperty("volume"));
            await Check(body.GetSurfaceArea(1e-8), native[i].GetProperty("area"));
        }
    }

    private static Coordinate3 Point(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());

    private static async Task Check(double actual, JsonElement expected)
    {
        var value = expected.GetDouble();
        await Assert.That(actual).IsEqualTo(value).Within(1e-7 * Math.Max(1, Math.Abs(value)));
    }
}
