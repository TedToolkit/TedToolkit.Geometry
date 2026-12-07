using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class StiThreadGrooveTests
{
    private const string Fixture = "sti_thread_grooves";
    private const string Override = "TEDTOOLKIT_STI_THREAD_GROOVES_REFERENCE";

    [Test]
    [Arguments("inch-basic")]
    [Arguments("metric-basic")]
    [Arguments("metric-fine")]
    [Arguments("inch-other")]
    [Arguments("class-2b-retained-minimum")]
    [Arguments("class-3b-retained-major")]
    [Arguments("class-3b-numbered")]
    [Arguments("inactive-but-listed")]
    [Arguments("metric-class-not-offered")]
    [Arguments("inch-class-not-offered")]
    [Arguments("external-class-request")]
    [Arguments("external-basic-counterpart")]
    [Arguments("invalid-symbol")]
    public async Task Should_match_native_tapped_hole_groove_and_section(string key)
    {
        var reference = (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
        var nativeClass = reference.GetProperty("class");
        var name = nativeClass.ValueKind == JsonValueKind.Null ? null : nativeClass.GetProperty("name").GetString();
        var side = reference.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var request = new StiThreadGrooveRequestRecord(reference.GetProperty("designation").GetString()!, side, name);
        var roundTripped = JsonSerializer.Deserialize<StiThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(roundTripped).IsEqualTo(request);

        var success = ThreadGrooveOperations.TryGetStiGroove(roundTripped, out var groove, out var refusal);
        var native = reference.GetProperty("result");
        if (native.TryGetProperty("refusal", out var expectedRefusal))
        {
            await Assert.That(success).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(expectedRefusal.GetString());
            return;
        }
        await Assert.That(success).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(refusal).IsNull();
        var fields = native.GetProperty("groove");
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
        await Assert.That(2 * groove.CrestRadius).IsEqualTo(native.GetProperty("crestDiameter").GetDouble()).Within(1e-12);
        await Assert.That(groove).IsEqualTo(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove)));

        var cut = ThreadGrooveOperations.CreateSection(groove, native.GetProperty("faceRadius").GetDouble());
        var corners = native.GetProperty("section");
        await Assert.That(cut.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < cut.Corners.Length; i++)
            await SplineSpaceTests.Match([cut.Corners[i].X, cut.Corners[i].Y], [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} corner {i}");
        await Assert.That(cut.AxialWidth).IsEqualTo(native.GetProperty("width").GetDouble()).Within(1e-12);

        await Assert.That(StiThreadCatalogue.TryParseDesignation(request.Designation, out var size)).IsTrue();
        StiThreadClass? toleranceClass = name switch { "2B" => StiThreadClass.B2, "3B" => StiThreadClass.B3, _ => null };
        await Assert.That(ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(side), toleranceClass)))
            .IsEqualTo(groove);
        var basic = size.GetBasicDimensions();
        var scale = size.Unit == StiThreadUnit.Inch ? 25.4 : 1;
        var pitch = basic.Pitch * scale;
        var pitchDiameter = basic.MajorDiameter * scale - 3 * (pitch * Math.Sqrt(3) / 2) / 4;
        if (toleranceClass is { } fitClass)
        {
            var bounds = size.GetClassLimits(fitClass).Diameters.Pitch;
            pitchDiameter = (bounds.Minimum!.Value * scale + bounds.Maximum!.Value * scale) / 2;
        }
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, pitchDiameter / 2)).IsEqualTo(pitch / 2).Within(1e-12);
    }
}
