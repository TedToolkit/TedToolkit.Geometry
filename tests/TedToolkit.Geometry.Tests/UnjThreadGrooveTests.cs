using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnjThreadGrooveTests
{
    private const string Fixture = "unj_thread_grooves";
    private const string Override = "TEDTOOLKIT_UNJ_THREAD_GROOVES_REFERENCE";

    [Test]
    [Arguments("basic-external")]
    [Arguments("basic-internal")]
    [Arguments("modelled-external")]
    [Arguments("modelled-internal")]
    [Arguments("unje-retained-minor")]
    [Arguments("unjf-retained-minor")]
    [Arguments("unj-eight-retained-pitch")]
    [Arguments("unj-twelve-retained-pitch")]
    [Arguments("unj-sixteen-retained-pitch")]
    [Arguments("coarse-half-tpi")]
    [Arguments("wrong-side")]
    [Arguments("class-not-offered")]
    [Arguments("class-not-canonical")]
    [Arguments("strict-eight-series-end")]
    public async Task Should_match_pinned_ops_groove_geometry_sections_and_refusals(string key)
    {
        var native = (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
        var tolerance = native.GetProperty("class");
        var name = tolerance.ValueKind == JsonValueKind.Null ? null : tolerance.GetProperty("name").GetString();
        var side = native.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var request = new UnjThreadGrooveRequestRecord(native.GetProperty("series").GetString()!,
            native.GetProperty("diameter").GetDouble(), native.GetProperty("tpi").GetDouble(), side, name);
        var roundTripped = JsonSerializer.Deserialize<UnjThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(roundTripped).IsEqualTo(request);

        var success = ThreadGrooveOperations.TryGetUnjGroove(roundTripped, out var groove, out var refusal);
        var reference = native.GetProperty("result");
        if (reference.TryGetProperty("refusal", out var expectedRefusal))
        {
            await Assert.That(success).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(expectedRefusal.GetString());
            return;
        }

        await Assert.That(success).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(refusal).IsNull();
        var fields = reference.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth,
                groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [fields.GetProperty("flank_lo").GetDouble(), fields.GetProperty("flank_hi").GetDouble(), fields.GetProperty("crest_r").GetDouble(),
                fields.GetProperty("crest_flat").GetDouble(), fields.GetProperty("root_r").GetDouble(), fields.GetProperty("basic_depth").GetDouble(),
                fields.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.Side == ThreadSideRecord.Internal).IsEqualTo(fields.GetProperty("internal").GetBoolean());
        await Assert.That(groove.TaperOnDiameter).IsNull();
        await Assert.That(groove.GaugeLength).IsNull();
        await Assert.That(groove.ThreadLength).IsNull();
        await Assert.That(2 * groove.CrestRadius).IsEqualTo(reference.GetProperty("crestDiameter").GetDouble()).Within(1e-12);
        await Assert.That(groove).IsEqualTo(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove)));

        var section = ThreadGrooveOperations.CreateSection(groove, reference.GetProperty("faceRadius").GetDouble());
        var corners = reference.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
        {
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y],
                [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} section corner {i}");
        }
        await Assert.That(section.AxialWidth).IsEqualTo(reference.GetProperty("width").GetDouble()).Within(1e-12);

        await Assert.That(UnjThreadCatalogue.TryParseDesignation(native.GetProperty("designation").GetString(), out var size)).IsTrue();
        UnjThreadClass? toleranceClass = name switch { "3A" => UnjThreadClass.A3, "3B" => UnjThreadClass.B3, _ => null };
        var fromSize = size.GetGroove(ThreadGrooveConverter.ToKernel(side), toleranceClass);
        await Assert.That(ThreadGrooveConverter.ToRecord(fromSize)).IsEqualTo(groove);

        const double millimetresPerInch = 25.4;
        var pitch = size.GetBasicDimensions().Pitch * millimetresPerInch;
        var pitchDiameter = size.Nominal.Inches * millimetresPerInch - 3 * (pitch * Math.Sqrt(3) / 2) / 4;
        if (toleranceClass is { } requested)
        {
            var pitchLimits = size.GetClassLimits(requested).Limits.Pitch;
            pitchDiameter = (pitchLimits.Minimum!.Value * millimetresPerInch + pitchLimits.Maximum!.Value * millimetresPerInch) / 2;
        }
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, pitchDiameter / 2)).IsEqualTo(pitch / 2).Within(1e-12);
    }
}
