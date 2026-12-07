using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MetricThreadGrooveTests
{
    private const string Fixture = "metric_thread_grooves";
    private const string Override = "TEDTOOLKIT_METRIC_THREAD_GROOVES_REFERENCE";

    [Test]
    [Arguments("m-basic-external")]
    [Arguments("m-basic-internal")]
    [Arguments("m-modelled-external")]
    [Arguments("m-modelled-internal")]
    [Arguments("m-modelled-positive-deviation")]
    [Arguments("m-fine-unlisted")]
    [Arguments("m-off-table-internal")]
    [Arguments("m-restored")]
    [Arguments("mj-basic-external")]
    [Arguments("mj-basic-internal")]
    [Arguments("mj-modelled-external")]
    [Arguments("mj-modelled-small-internal")]
    [Arguments("mj-modelled-large-internal")]
    public async Task Should_match_portable_metric_grooves_class_placement_and_swept_cut_sections(string key)
    {
        var native = await Read(key);
        var request = ParseRequest(native);
        var serializedRequest = JsonSerializer.Serialize(request);
        var roundTrippedRequest = JsonSerializer.Deserialize<MetricThreadGrooveRequestRecord>(serializedRequest);
        await Assert.That(roundTrippedRequest).IsEqualTo(request);

        var ok = ThreadGrooveOperations.TryGetMetricGroove(roundTrippedRequest, out var groove, out var refusal);
        await Assert.That(ok).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(refusal).IsNull();
        var result = native.GetProperty("result");
        var expected = result.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth,
                groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [expected.GetProperty("flank_lo").GetDouble(), expected.GetProperty("flank_hi").GetDouble(), expected.GetProperty("crest_r").GetDouble(),
                expected.GetProperty("crest_flat").GetDouble(), expected.GetProperty("root_r").GetDouble(), expected.GetProperty("basic_depth").GetDouble(),
                expected.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.Side == ThreadSideRecord.Internal).IsEqualTo(expected.GetProperty("internal").GetBoolean());
        await Assert.That(groove.TaperOnDiameter).IsNull();
        await Assert.That(groove.GaugeLength).IsNull();
        await Assert.That(groove.ThreadLength).IsNull();
        await Assert.That(2 * groove.CrestRadius).IsEqualTo(result.GetProperty("crestDiameter").GetDouble()).Within(1e-12);

        var section = ThreadGrooveOperations.CreateSection(groove, result.GetProperty("faceRadius").GetDouble());
        var corners = result.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
        {
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y],
                [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} section corner {i}");
        }
        await Assert.That(section.AxialWidth).IsEqualTo(result.GetProperty("width").GetDouble()).Within(1e-12);

        var pitchDiameter = request.MajorDiameter - 3 * (request.Pitch * Math.Sqrt(3) / 2) / 4;
        if (request.ToleranceClass is { } name)
        {
            await Assert.That(MetricThreadToleranceClass.TryParse(name.AsSpan(), out var toleranceClass)).IsTrue();
            var bounds = MetricThreadGeometry.GetClassLimits(ThreadGrooveConverter.ToKernel(request.Form), request.MajorDiameter, request.Pitch,
                toleranceClass).Diameters.Pitch;
            pitchDiameter = (bounds.Minimum!.Value + bounds.Maximum!.Value) / 2;
        }
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, pitchDiameter / 2)).IsEqualTo(request.Pitch / 2).Within(1e-12);
    }

    [Test]
    [Arguments("mj-class-not-offered")]
    [Arguments("m-wrong-side")]
    [Arguments("m-class-not-offered")]
    [Arguments("m-not-recommended-for-groove")]
    [Arguments("m-class-not-canonical")]
    [Arguments("m-invalid-shape")]
    public async Task Should_match_native_refusals_for_unavailable_classes_wrong_side_and_invalid_geometry(string key)
    {
        var native = await Read(key);
        var expected = native.GetProperty("result").GetProperty("refusal").GetString();
        var result = ThreadGrooveOperations.TryGetMetricGroove(ParseRequest(native), out var groove, out var refusal);
        await Assert.That(result).IsFalse();
        await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
        await Assert.That(refusal!.Kind.ToString()).IsEqualTo(expected);
    }

    private static MetricThreadGrooveRequestRecord ParseRequest(JsonElement entry)
    {
        var form = entry.GetProperty("form").GetString() == "M" ? MetricThreadFormRecord.M : MetricThreadFormRecord.Mj;
        var side = entry.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var toleranceClass = entry.GetProperty("class");
        return new(form, entry.GetProperty("diameter").GetDouble(), entry.GetProperty("pitch").GetDouble(), side,
            toleranceClass.ValueKind == JsonValueKind.Null ? null : toleranceClass.GetProperty("name").GetString());
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
