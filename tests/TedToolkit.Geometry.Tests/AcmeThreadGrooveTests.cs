using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class AcmeThreadGrooveTests
{
    private const string Fixture = "acme_thread_grooves";
    private const string Override = "TEDTOOLKIT_ACME_THREAD_GROOVES_REFERENCE";

    [Test]
    [Arguments("basic-external")]
    [Arguments("basic-internal")]
    [Arguments("general-external")]
    [Arguments("general-internal")]
    [Arguments("centralizing-low")]
    [Arguments("centralizing-retained-root")]
    [Arguments("centralizing-misprint")]
    [Arguments("stub-basic")]
    [Arguments("stub-class")]
    [Arguments("sanitary-basic")]
    [Arguments("sanitary-class")]
    [Arguments("unlisted-class")]
    [Arguments("fractional-count")]
    [Arguments("wrong-class-family")]
    [Arguments("centralizing-below-half")]
    [Arguments("too-fine-for-flats")]
    public async Task Should_match_acme_class_positions_sweep_sections_and_catalogue_refusals(string key)
    {
        var reference = (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
        var nativeClass = reference.GetProperty("class");
        var name = nativeClass.ValueKind == JsonValueKind.Null ? null : nativeClass.GetProperty("name").GetString();
        var side = reference.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var request = new AcmeThreadGrooveRequestRecord(reference.GetProperty("series").GetString()!,
            reference.GetProperty("diameter").GetDouble(), reference.GetProperty("tpi").GetDouble(), side, name);
        var roundTripped = JsonSerializer.Deserialize<AcmeThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(roundTripped).IsEqualTo(request);

        var success = ThreadGrooveOperations.TryGetAcmeGroove(roundTripped, out var groove, out var refusal);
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

        var section = ThreadGrooveOperations.CreateSection(groove, native.GetProperty("faceRadius").GetDouble());
        var corners = native.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(native.GetProperty("width").GetDouble()).Within(1e-12);

        await Assert.That(AcmeThreadCatalogue.TryParseSeries(request.Series, out var series)).IsTrue();
        var toleranceClass = AcmeThreadClasses.TryParse(name, out var parsed) ? (AcmeThreadClass?)parsed : null;
        var kernelSide = ThreadGrooveConverter.ToKernel(side);
        if (AcmeThreadCatalogue.TryFind(series, request.MajorDiameterInches, request.ThreadsPerInch, out var size))
            await Assert.That(ThreadGrooveConverter.ToRecord(size.GetGroove(kernelSide, toleranceClass))).IsEqualTo(groove);

        const double scale = 25.4;
        var basic = AcmeThreadGeometry.GetBasicDimensions(series, request.MajorDiameterInches, request.ThreadsPerInch);
        var pitchDiameter = basic.PitchDiameter * scale;
        if (toleranceClass is { } fitClass)
        {
            var bounds = AcmeThreadGeometry.GetClassLimits(series, request.MajorDiameterInches, request.ThreadsPerInch, fitClass, kernelSide).Diameters.Pitch;
            pitchDiameter = (bounds.Minimum!.Value * scale + bounds.Maximum!.Value * scale) / 2;
        }
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, pitchDiameter / 2)).IsEqualTo(basic.Pitch * scale / 2).Within(1e-12);
    }
}
