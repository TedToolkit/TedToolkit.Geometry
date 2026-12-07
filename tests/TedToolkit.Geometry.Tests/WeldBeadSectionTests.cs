using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadSectionTests
{
    [Test]
    [Arguments("flat-equal-legs")]
    [Arguments("convex-equal-legs")]
    [Arguments("concave-equal-legs")]
    [Arguments("convex-overhang")]
    [Arguments("convex-limit-refusal")]
    [Arguments("concave-limit-refusal")]
    [Arguments("obtuse-toe")]
    [Arguments("obtuse-toe-refusal")]
    [Arguments("shallow-signed-sagitta")]
    [Arguments("chord-size")]
    [Arguments("angular-rail-size")]
    [Arguments("invalid-wedge")]
    [Arguments("nonfinite-sagitta")]
    public async Task Should_match_the_pinned_weld_section_geometry_and_sagitta_fit(string key)
    {
        var input = await ReadCase(key);
        var wedge = Number(input.GetProperty("wedge"));
        var sagitta = Number(input.GetProperty("sagitta"));
        var parameters = input.GetProperty("inputs");
        ExactChamferRecord rails = input.GetProperty("kind").GetString() switch
        {
            "setbacks" => new SetbackChamferRecord(Number(parameters[0]), Number(parameters[1]), wedge),
            "angle" => new AngledChamferRecord(Number(parameters[0]), Number(parameters[1]), wedge),
            "chord" => new ChordChamferRecord(Number(parameters[0]), wedge),
            _ => throw new InvalidOperationException("Unknown weld rail fixture."),
        };
        var expected = input.GetProperty("result");
        var success = WeldBeadOperations.TryMeasureSection(rails, sagitta, out var section, out var failure);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (success)
        {
            await Check(section.Chord, expected.GetProperty("chord"));
            var toes = expected.GetProperty("toes");
            await Check(section.FirstToeAngleRadians, toes[0]);
            await Check(section.SecondToeAngleRadians, toes[1]);
            await Check(section.ConcaveLimit, expected.GetProperty("concaveLimit"));
            await Check(section.ConvexLimit, expected.GetProperty("convexLimit"));
            await Check(section.ConvexOverhangLimit, expected.GetProperty("overhang"));
            await Check(section.Throat, expected.GetProperty("throat"));
            await Check(section.Area, expected.GetProperty("area"));
            await Check(WeldBeadSection.GetEqualLegForThroat(section.Throat, wedge, sagitta), expected.GetProperty("equalLeg"));
        }
        else
        {
            await Assert.That(failure.Reason.ToString()).IsEqualTo(reason.GetString());
            await Assert.That(failure.OpenLimit.HasValue).IsEqualTo(expected.TryGetProperty("limit", out _));
            await Assert.That(failure.SuggestedMagnitude.HasValue).IsEqualTo(expected.TryGetProperty("suggested", out _));
            if (failure.OpenLimit is { } limit && failure.SuggestedMagnitude is { } magnitude)
            {
                await Check(limit, expected.GetProperty("limit"));
                await Check(magnitude, expected.GetProperty("suggested"));
                await Assert.That(magnitude).IsEqualTo(double.BitDecrement(limit));
                var rejectedAtBoundary = WeldBeadOperations.TryMeasureSection(rails, Math.CopySign(limit, sagitta), out _, out _);
                await Assert.That(rejectedAtBoundary).IsFalse();
                var retried = WeldBeadOperations.TryMeasureSection(rails, Math.CopySign(magnitude, sagitta), out _, out _);
                await Assert.That(retried).IsEqualTo(expected.GetProperty("retry").GetBoolean());
            }
        }
    }

    [Test]
    [Arguments("arc-convex")]
    [Arguments("arc-concave")]
    [Arguments("arc-convex-major")]
    [Arguments("arc-oblique")]
    [Arguments("arc-zero-sagitta")]
    [Arguments("arc-zero-chord")]
    [Arguments("arc-outward-along-chord")]
    [Arguments("arc-invalid-normal")]
    public async Task Should_match_the_native_arc_frame_and_rational_control_row(string key)
    {
        var input = await ReadCase(key);
        var expected = input.GetProperty("result");
        var success = WeldBeadOperations.TryCreateArc(Point(input.GetProperty("first")), Point(input.GetProperty("second")),
            Point(input.GetProperty("along")), Point(input.GetProperty("outward")), Number(input.GetProperty("sagitta")), out var result);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (!success)
        {
            await Assert.That(result).IsNull();
            return;
        }
        var arc = result!;
        await CheckPoint(arc.Frame.Origin, expected.GetProperty("center"));
        await CheckPoint(arc.Frame.XAxis, expected.GetProperty("x"));
        await CheckPoint(arc.Frame.YAxis, expected.GetProperty("y"));
        await Check(arc.Radius, expected.GetProperty("radius"));
        await Check(arc.SweepRadians, expected.GetProperty("turn"));
        var (sin, cos) = Math.SinCos(arc.SweepRadians / 2);
        var x = arc.Frame.XAxis;
        var y = arc.Frame.YAxis;
        await CheckPoint(new(y.X * cos - x.X * sin, y.Y * cos - x.Y * sin, y.Z * cos - x.Z * sin),
            expected.GetProperty("middleTangent"));
        await Assert.That(arc.Controls.Length).IsEqualTo(5);
        await Assert.That(arc.Weights.Length).IsEqualTo(5);
        for (var i = 0; i < arc.Controls.Length; i++)
        {
            await CheckPoint(arc.Controls[i], expected.GetProperty("controls")[i]);
            await Check(arc.Weights[i], expected.GetProperty("weights")[i]);
        }
    }

    [Test]
    [Arguments("whole-span")]
    [Arguments("merge-touching-spans")]
    [Arguments("keep-near-but-separated-spans")]
    [Arguments("refuse-overlap")]
    [Arguments("refuse-reversal")]
    [Arguments("refuse-nonfinite")]
    [Arguments("refuse-empty")]
    public async Task Should_match_pinned_intermittent_span_merging(string key)
    {
        var input = await ReadCase(key);
        var spans = input.GetProperty("spans").EnumerateArray().Select(span => new WeldBeadSpan(Number(span[0]), Number(span[1]))).ToArray();
        var expected = input.GetProperty("result");
        var success = WeldBeadSpan.TryNormalize(spans, out var normalized);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (!success)
        {
            await Assert.That(normalized.IsEmpty).IsTrue();
            return;
        }
        await Assert.That(normalized.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < normalized.Length; i++)
        {
            await Assert.That(normalized[i].StartFraction).IsEqualTo(expected[i][0].GetDouble());
            await Assert.That(normalized[i].EndFraction).IsEqualTo(expected[i][1].GetDouble());
            await Assert.That(normalized[i].Share).IsEqualTo(expected[i][2].GetDouble());
        }
    }

    private static async Task<JsonElement> ReadCase(string key) =>
        (await SolidCoreReference.ReadRecord("weld_bead_sections", "TEDTOOLKIT_WELD_BEAD_SECTIONS_REFERENCE", key)).Record;

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? double.NaN : value.GetDouble();
    private static Coordinate3 Point(JsonElement point) => new(Number(point[0]), Number(point[1]), Number(point[2]));

    private static async Task CheckPoint(Coordinate3 actual, JsonElement expected)
    {
        await Check(actual.X, expected[0]);
        await Check(actual.Y, expected[1]);
        await Check(actual.Z, expected[2]);
    }

    private static async Task Check(double actual, JsonElement expected)
    {
        var value = expected.GetDouble();
        await Assert.That(actual).IsEqualTo(value).Within(2e-11 * Math.Max(1, Math.Abs(value)));
    }
}
