using System.Globalization;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrapezoidalThreadLimitTests
{
    private const string Fixture = "trapezoidal_thread_limits";
    private const string Override = "TEDTOOLKIT_TRAPEZOIDAL_THREAD_LIMITS_REFERENCE";

    [Test]
    public async Task Should_match_each_pitchs_crest_tolerances_and_position_deviations()
    {
        foreach (var native in (await Read("crest-and-deviation")).EnumerateArray())
        {
            await Assert.That(TrapezoidalPitch.TryFromMicrometres(native.GetProperty("pitch").GetUInt32(), out var pitch)).IsTrue();
            var label = $"pitch {pitch} mm";
            foreach (var position in Enum.GetValues<TrapezoidalTolerancePosition>())
                await MatchValue(IsoTrapezoidalThreadTolerance.GetDeviation(position, pitch),
                    native.GetProperty("deviations")[(int)position], $"{label}, {position}");
            await MatchValue(IsoTrapezoidalThreadTolerance.GetBoltMajorTolerance(pitch), native.GetProperty("boltMajor"), label);
            await MatchValue(IsoTrapezoidalThreadTolerance.GetNutMinorTolerance(pitch), native.GetProperty("nutMinor"), label);
        }
    }

    [Test]
    [Arguments(TrapezoidalDiameterBand.Over5Point6, "Over5p6")]
    [Arguments(TrapezoidalDiameterBand.Over11Point2, "Over11p2")]
    [Arguments(TrapezoidalDiameterBand.Over22Point4, "Over22p4")]
    [Arguments(TrapezoidalDiameterBand.Over45, "Over45")]
    [Arguments(TrapezoidalDiameterBand.Over90, "Over90")]
    [Arguments(TrapezoidalDiameterBand.Over180, "Over180")]
    public async Task Should_match_published_and_predicted_pitch_and_root_tolerances(TrapezoidalDiameterBand band, string key)
    {
        var native = await Read(key);
        var expectedBounds = native.GetProperty("bounds");
        var diameter = native.GetProperty("diameter").GetDouble();
        var bounds = IsoTrapezoidalThreadTolerance.GetBandBounds(band);
        await Assert.That(bounds.ExclusiveMinimum).IsEqualTo(expectedBounds[0].GetDouble());
        await Assert.That(bounds.InclusiveMaximum).IsEqualTo(expectedBounds[1].GetDouble());
        await Assert.That(IsoTrapezoidalThreadTolerance.TryGetDiameterBand(double.BitIncrement(bounds.ExclusiveMinimum), out var justInside)).IsTrue();
        await Assert.That(justInside).IsEqualTo(band);
        await Assert.That(IsoTrapezoidalThreadTolerance.TryGetDiameterBand(bounds.InclusiveMaximum, out var atUpper)).IsTrue();
        await Assert.That(atUpper).IsEqualTo(band);
        var hasPrevious = IsoTrapezoidalThreadTolerance.TryGetDiameterBand(bounds.ExclusiveMinimum, out var below);
        await Assert.That(hasPrevious).IsEqualTo(band != TrapezoidalDiameterBand.Over5Point6);
        if (hasPrevious)
            await Assert.That((int)below).IsEqualTo((int)band - 1);

        foreach (var row in native.GetProperty("pitches").EnumerateArray())
        {
            await Assert.That(TrapezoidalPitch.TryFromMicrometres(row[0].GetUInt32(), out var pitch)).IsTrue();
            foreach (var gradeRow in row[1].EnumerateArray())
            {
                var grade = gradeRow[0].GetInt32();
                var note = $"{key}, pitch {pitch}, grade {grade}";
                for (var sideIndex = 0; sideIndex < 2; sideIndex++)
                {
                    var side = sideIndex == 0 ? ThreadSide.External : ThreadSide.Internal;
                    var sideRow = gradeRow[1][sideIndex];
                    await Assert.That(IsoTrapezoidalThreadTolerance.PredictPitchDiameterTolerance(band, pitch, side, grade))
                        .IsEqualTo(sideRow[0].GetInt32()).Because(note);
                    await MatchPublished(() => IsoTrapezoidalThreadTolerance.GetPitchDiameterTolerance(diameter, pitch, side, grade),
                        sideRow[1], note);
                }

                for (var positionIndex = 0; positionIndex < 2; positionIndex++)
                {
                    var position = positionIndex == 0 ? TrapezoidalTolerancePosition.C : TrapezoidalTolerancePosition.E;
                    var positionRow = gradeRow[2][positionIndex];
                    await Assert.That(IsoTrapezoidalThreadTolerance.PredictBoltMinorTolerance(band, pitch, position, grade))
                        .IsEqualTo(positionRow[0].GetInt32()).Because(note);
                    await MatchPublished(() => IsoTrapezoidalThreadTolerance.GetBoltMinorTolerance(diameter, pitch, position, grade),
                        positionRow[1], note);
                }
            }
        }
    }

    [Test]
    public async Task Should_match_the_class_standing_and_limits_of_every_listed_size()
    {
        var sizes = TrapezoidalThreadCatalogue.GetSizes();
        var native = await Read("catalogue-limits");
        var allClasses = Enum.GetValues<TrapezoidalThreadClass>();
        await Assert.That(sizes.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = native[i];
            var label = size.ToString();
            await Assert.That(label).IsEqualTo(row.GetProperty("designation").GetString());
            await Assert.That(size.GetAvailableClasses().Select(TrapezoidalThreadClasses.GetName)
                .SequenceEqual(row.GetProperty("classes").EnumerateArray().Select(value => value.GetString()))).IsTrue().Because(label);
            for (var j = 0; j < allClasses.Length; j++)
            {
                var toleranceClass = allClasses[j];
                await MatchLimits(() => size.GetClassLimits(toleranceClass), row.GetProperty("limits")[j],
                    $"{label} {TrapezoidalThreadClasses.GetName(toleranceClass)}");
            }
        }
    }

    [Test]
    [Arguments("unlisted-whole-micron")]
    [Arguments("unlisted-fractional-micron")]
    [Arguments("at-band-end")]
    [Arguments("next-band")]
    [Arguments("first-listed-bolt")]
    [Arguments("below-class-range")]
    [Arguments("missing-nut-cell")]
    [Arguments("missing-nut-grade")]
    [Arguments("pitch-not-in-series")]
    [Arguments("pitch-close-to-series")]
    [Arguments("too-coarse")]
    [Arguments("chart-kept")]
    [Arguments("chart-nut-kept")]
    [Arguments("chart-nut-iso-replacement")]
    [Arguments("nonfinite")]
    [Arguments("pitch-nonfinite")]
    public async Task Should_match_off_plan_limits_and_missing_or_invalid_inputs(string key)
    {
        var native = await Read(key);
        var input = native.GetProperty("input");
        var diameter = ReadDouble(input[0]);
        var pitch = ReadDouble(input[1]);
        await Assert.That(TrapezoidalThreadClasses.TryParse(native.GetProperty("class").GetString(), out var toleranceClass)).IsTrue();
        await MatchLimits(() => TrapezoidalThreadGeometry.GetClassLimits(diameter, pitch, toleranceClass), native.GetProperty("limits"), key);
    }

    [Test]
    [Arguments("groove-nut-7h")]
    [Arguments("groove-bolt-7e")]
    [Arguments("groove-bolt-9c")]
    [Arguments("groove-unlisted")]
    [Arguments("groove-nut-iso-replacement")]
    [Arguments("groove-unavailable-nut-class")]
    [Arguments("groove-class-wrong-side")]
    [Arguments("groove-missing-nut-cell")]
    [Arguments("groove-class-wrong-case")]
    public async Task Should_match_cutters_modelled_to_a_tolerance_class(string key)
    {
        var reference = await Read(key);
        var side = reference.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var name = reference.GetProperty("class").GetString()!;
        var request = new TrapezoidalThreadGrooveRequestRecord(reference.GetProperty("diameter").GetDouble(), reference.GetProperty("pitch").GetDouble(), side, name);
        var roundTripped = JsonSerializer.Deserialize<TrapezoidalThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(roundTripped).IsEqualTo(request);

        var succeeded = ThreadGrooveOperations.TryGetTrapezoidalGroove(roundTripped, out var groove, out var refusal);
        var expected = reference.GetProperty("result");
        if (expected.TryGetProperty("refusal", out var expectedRefusal))
        {
            await Assert.That(succeeded).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(expectedRefusal.GetString()).Because(key);
            return;
        }
        await Assert.That(succeeded).IsTrue().Because(refusal?.Detail ?? key);
        var fields = expected.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth,
                groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [fields.GetProperty("flank_lo").GetDouble(), fields.GetProperty("flank_hi").GetDouble(), fields.GetProperty("crest_r").GetDouble(),
                fields.GetProperty("crest_flat").GetDouble(), fields.GetProperty("root_r").GetDouble(), fields.GetProperty("basic_depth").GetDouble(),
                fields.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.Side).IsEqualTo(side);
        await Assert.That(groove).IsEqualTo(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove)));
        var section = ThreadGrooveOperations.CreateSection(groove, expected.GetProperty("faceRadius").GetDouble());
        var corners = expected.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(expected.GetProperty("width").GetDouble()).Within(1e-12);
        await Assert.That(TrapezoidalThreadClasses.TryParse(name, out var classValue)).IsTrue();
        var limits = TrapezoidalThreadGeometry.GetClassLimits(request.MajorDiameterMillimetres, request.PitchMillimetres, classValue).Diameters.Pitch;
        var pitchRadius = (limits.Minimum!.Value + limits.Maximum!.Value) / 4;
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, pitchRadius)).IsEqualTo(groove.Pitch / 2).Within(1e-12);
    }

    private static async Task MatchPublished(Func<TrapezoidalTabulatedTolerance> evaluate, JsonElement native, string note)
    {
        if (native.TryGetProperty("notFound", out _))
        {
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
            return;
        }
        var result = evaluate();
        await Assert.That(result.Source.ToString()).IsEqualTo(native.GetProperty("source").GetString()).Because(note);
        await MatchValue(result.Value, native.GetProperty("tolerance"), note);
    }

    private static async Task MatchValue(TrapezoidalToleranceValue value, JsonElement native, string note)
    {
        await Assert.That(value.Micrometres).IsEqualTo(native.GetProperty("micrometres").GetInt32()).Because(note);
        await Assert.That(value.RuleMicrometres).IsEqualTo(native.GetProperty("rule").GetInt32()).Because(note);
        var kept = native.GetProperty("kept");
        await Assert.That(value.Correction.HasValue).IsEqualTo(kept.ValueKind != JsonValueKind.Null).Because(note);
        if (value.Correction is { } cell)
            await MatchCorrection(cell, kept, note);
    }

    private static async Task MatchLimits(Func<TrapezoidalThreadClassLimits> evaluate, JsonElement native, string note)
    {
        if (native.TryGetProperty("notFound", out _))
        {
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
            return;
        }
        if (native.TryGetProperty("range", out var range))
        {
            var error = await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo(range.GetString() == "pitch" ? "pitchMillimetres" : "majorDiameter");
            return;
        }
        if (native.TryGetProperty("invalid", out _))
        {
            await Assert.That(evaluate).Throws<ArgumentException>();
            return;
        }
        var actual = evaluate();
        await Assert.That(TrapezoidalThreadClasses.GetName(actual.ToleranceClass)).IsEqualTo(native.GetProperty("class").GetString()).Because(note);
        await Assert.That(actual.Side).IsEqualTo(TrapezoidalThreadClasses.GetSide(actual.ToleranceClass)).Because(note);
        await Assert.That(actual.DeviationMicrometres).IsEqualTo(native.GetProperty("deviation").GetInt32()).Because(note);
        await Assert.That(actual.PitchToleranceMicrometres).IsEqualTo(native.GetProperty("pitch").GetInt32()).Because(note);
        await Assert.That(actual.CrestToleranceMicrometres).IsEqualTo(native.GetProperty("crest").GetInt32()).Because(note);
        var root = native.GetProperty("root");
        await Assert.That(actual.RootToleranceMicrometres).IsEqualTo(root.ValueKind == JsonValueKind.Null ? null : root.GetInt32()).Because(note);
        await Assert.That(actual.PitchToleranceSource.ToString()).IsEqualTo(native.GetProperty("source").GetString()).Because(note);
        await Assert.That(actual.HasStandardEvidence).IsEqualTo(native.GetProperty("standard").GetBoolean()).Because(note);
        await Assert.That(actual.Diameters.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None);
        double?[] diameters =
        [
            actual.Diameters.Major.Minimum, actual.Diameters.Major.Maximum, actual.Diameters.Pitch.Minimum, actual.Diameters.Pitch.Maximum,
            actual.Diameters.Minor.Minimum, actual.Diameters.Minor.Maximum,
        ];
        var limits = native.GetProperty("diameters");
        for (var i = 0; i < diameters.Length; i++)
            await Assert.That(diameters[i]).IsEqualTo(limits[i].ValueKind == JsonValueKind.Null ? null : limits[i].GetDouble()).Because(note);
        var kept = native.GetProperty("kept");
        await Assert.That(actual.Corrections.Length).IsEqualTo(kept.GetArrayLength()).Because(note);
        for (var i = 0; i < actual.Corrections.Length; i++)
            await MatchCorrection(actual.Corrections[i], kept[i], note);
    }

    private static async Task MatchCorrection(TrapezoidalToleranceCorrection cell, JsonElement native, string note)
    {
        var expectedQuantity = cell.Quantity switch
        {
            TrapezoidalToleranceQuantity.DeviationC => "Deviation(C)",
            TrapezoidalToleranceQuantity.BoltPitchTolerance => $"BoltPitchTolerance({cell.Grade})",
            TrapezoidalToleranceQuantity.NutPitchTolerance => $"NutPitchTolerance({cell.Grade})",
            _ => cell.Quantity.ToString(),
        };
        var band = cell.DiameterBand switch
        {
            TrapezoidalDiameterBand.Over5Point6 => "Over5p6",
            TrapezoidalDiameterBand.Over11Point2 => "Over11p2",
            TrapezoidalDiameterBand.Over22Point4 => "Over22p4",
            null => null,
            _ => cell.DiameterBand.Value.ToString(),
        };
        await Assert.That(expectedQuantity).IsEqualTo(native[0].GetString()).Because(note);
        await Assert.That(cell.PitchMicrometres).IsEqualTo(native[1].GetUInt32()).Because(note);
        await Assert.That(band).IsEqualTo(native[2].GetString()).Because(note);
        await Assert.That(cell.Micrometres).IsEqualTo(native[3].GetInt32()).Because(note);
        await Assert.That(cell.RuleMicrometres).IsEqualTo(native[4].GetInt32()).Because(note);
        await Assert.That(cell.IsFromStandard).IsEqualTo(native[5].GetString() == "Standard").Because(note);
    }

    private static double ReadDouble(JsonElement value) =>
        BitConverter.UInt64BitsToDouble(ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture));

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
