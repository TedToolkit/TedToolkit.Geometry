using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnifiedThreadGrooveTests
{
    private const string Fixture = "unified_thread_grooves";
    private const string Override = "TEDTOOLKIT_UNIFIED_THREAD_GROOVES_REFERENCE";

    [Test]
    [Arguments("basic-external")]
    [Arguments("basic-internal")]
    [Arguments("numbered-unf")]
    [Arguments("unef")]
    [Arguments("half-tpi")]
    [Arguments("constant-pitch")]
    [Arguments("class-1a-allowance")]
    [Arguments("class-2a-pitch")]
    [Arguments("class-2b-minor")]
    [Arguments("class-3a-pitch-minimum")]
    [Arguments("round-open-root")]
    [Arguments("decimal-special")]
    [Arguments("unlisted-basic")]
    [Arguments("unlisted-modelled")]
    [Arguments("wrong-side")]
    [Arguments("class-not-offered")]
    [Arguments("unlisted-class-not-offered")]
    [Arguments("class-not-canonical")]
    [Arguments("special-tpi-invalid")]
    public async Task Should_match_native_grooves_sections_and_catalogue_refusals(string key)
    {
        var native = (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
        var classRecord = native.GetProperty("class");
        var name = classRecord.ValueKind == JsonValueKind.Null ? null : classRecord.GetProperty("name").GetString();
        var side = native.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var request = new UnifiedThreadGrooveRequestRecord(native.GetProperty("series").GetString()!,
            native.GetProperty("diameter").GetDouble(), native.GetProperty("tpi").GetDouble(), side, name);
        var roundTripped = JsonSerializer.Deserialize<UnifiedThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(roundTripped).IsEqualTo(request);

        var succeeded = ThreadGrooveOperations.TryGetUnifiedGroove(roundTripped, out var groove, out var refusal);
        var expected = native.GetProperty("result");
        if (expected.TryGetProperty("refusal", out var expectedRefusal))
        {
            await Assert.That(succeeded).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(expectedRefusal.GetString());
            return;
        }
        await Assert.That(succeeded).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(refusal).IsNull();
        var fields = expected.GetProperty("groove");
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
        await Assert.That(2 * groove.CrestRadius).IsEqualTo(expected.GetProperty("crestDiameter").GetDouble()).Within(1e-12);
        await Assert.That(groove).IsEqualTo(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove)));
        if (UnifiedThreadCatalogue.TryFind(request.MajorDiameterInches, request.ThreadsPerInch, out var listed))
        {
            var toleranceClass = UnifiedThreadClasses.TryParse(name, out var parsed) ? (UnifiedThreadClass?)parsed : null;
            var fromSize = listed.GetGroove(ThreadGrooveConverter.ToKernel(side), toleranceClass);
            await Assert.That(ThreadGrooveConverter.ToRecord(fromSize)).IsEqualTo(groove);
        }

        var section = ThreadGrooveOperations.CreateSection(groove, expected.GetProperty("faceRadius").GetDouble());
        var corners = expected.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
        {
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y],
                [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} section corner {i}");
        }
        await Assert.That(section.AxialWidth).IsEqualTo(expected.GetProperty("width").GetDouble()).Within(1e-12);

        var pitch = 25.4 / request.ThreadsPerInch;
        var pitchDiameter = request.MajorDiameterInches * 25.4 - 3 * (pitch * Math.Sqrt(3) / 2) / 4;
        if (name is not null)
        {
            await Assert.That(UnifiedThreadCatalogue.TryParseSeries(request.Series, out var series)).IsTrue();
            await Assert.That(UnifiedThreadClasses.TryParse(name, out var toleranceClass)).IsTrue();
            var pitches = UnifiedThreadGeometry.GetClassLimits(request.MajorDiameterInches, request.ThreadsPerInch, series, toleranceClass).Limits.Pitch;
            pitchDiameter = (pitches.Minimum!.Value * 25.4 + pitches.Maximum!.Value * 25.4) / 2;
        }
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, pitchDiameter / 2)).IsEqualTo(pitch / 2).Within(1e-12);
    }

    [Test]
    public async Task Should_reject_unknown_series_and_a_listed_size_in_the_wrong_series()
    {
        foreach (var series in new[] { "UN", "UNS" })
        {
            var result = ThreadGrooveOperations.TryGetUnifiedGroove(new(series, .25, 20, ThreadSideRecord.External), out var groove, out var refusal);
            await Assert.That(result).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind).IsEqualTo(ThreadGrooveRefusalKindRecord.NotFound);
        }
    }
}
