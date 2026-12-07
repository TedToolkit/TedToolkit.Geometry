using System.Globalization;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrapezoidalPlanAndSquareTests
{
    private const string Fixture = "trapezoidal_plan_and_square";
    private const string Override = "TEDTOOLKIT_TRAPEZOIDAL_PLAN_SQUARE_REFERENCE";

    [Test]
    public async Task Should_match_the_iso_pitch_series_and_general_plan()
    {
        var nativePitches = await Read("pitches");
        var pitches = TrapezoidalPitch.All;
        await Assert.That(pitches.Length).IsEqualTo(nativePitches.GetArrayLength());
        for (var i = 0; i < pitches.Length; i++)
        {
            var pitch = pitches[i];
            var native = nativePitches[i];
            await Assert.That(pitch.Micrometres).IsEqualTo(native[0].GetUInt32());
            await Assert.That(pitch.ToString()).IsEqualTo(native[1].GetString());
            await Assert.That(TrapezoidalThreadGeometry.GetCrestClearance(pitch.Millimetres)).IsEqualTo(native[2].GetUInt32() / 1000.0);
            await Assert.That(TrapezoidalPitch.TryFromMicrometres(pitch.Micrometres, out var exact)).IsTrue();
            await Assert.That(exact).IsEqualTo(pitch);
        }

        var nativePlan = await Read("plan");
        var plan = TrapezoidalThreadCatalogue.Plan;
        var sizes = TrapezoidalThreadCatalogue.GetSizes();
        await Assert.That(plan.Length).IsEqualTo(nativePlan.GetArrayLength());
        var sizeIndex = 0;
        for (var i = 0; i < plan.Length; i++)
        {
            var line = plan[i];
            var row = nativePlan[i];
            await Assert.That(line.DiameterMillimetres).IsEqualTo(row.GetProperty("diameter").GetUInt16());
            var columns = row.GetProperty("columns");
            var expectedMiddle = columns[1].ValueKind == JsonValueKind.Null ? (uint?)null : columns[1].GetUInt32();
            var expectedSmallest = columns[2].ValueKind == JsonValueKind.Null ? (uint?)null : columns[2].GetUInt32();
            await Assert.That(line.Largest.Micrometres).IsEqualTo(columns[0].GetUInt32());
            await Assert.That(line.Middle?.Micrometres).IsEqualTo(expectedMiddle);
            await Assert.That(line.Smallest?.Micrometres).IsEqualTo(expectedSmallest);
            await Assert.That(line.Preferred.Micrometres).IsEqualTo(row.GetProperty("preferred").GetUInt32());
            await Assert.That(TrapezoidalThreadCatalogue.TryGetPlanLine(line.DiameterMillimetres, out var fromDiameter)).IsTrue();
            await Assert.That(fromDiameter).IsEqualTo(line);

            var nativeSizes = row.GetProperty("sizes");
            var linePitches = line.GetPitches();
            await Assert.That(linePitches.Length).IsEqualTo(nativeSizes.GetArrayLength());
            for (var j = 0; j < linePitches.Length; j++)
            {
                var size = sizes[sizeIndex++];
                var expected = nativeSizes[j];
                var designation = expected[1].GetString()!;
                await Assert.That(linePitches[j].Micrometres).IsEqualTo(expected[0].GetUInt32());
                await Assert.That(size.ToString()).IsEqualTo(designation);
                await Assert.That(TrapezoidalThreadCatalogue.TryParseDesignation(designation, out var fromText)).IsTrue();
                await Assert.That(fromText).IsEqualTo(size);
                await MatchBasic(size.GetBasicDimensions(), expected[2], designation);
            }
        }
        await Assert.That(sizeIndex).IsEqualTo(sizes.Length);
    }

    [Test]
    public async Task Should_match_every_inferred_square_thread_and_its_catalogue_standing()
    {
        var native = await Read("square");
        var sizes = SquareThreadCatalogue.GetSizes();
        await Assert.That(sizes.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = native[i];
            var label = row.GetProperty("designation").GetString()!;
            await Assert.That(size.ToString()).IsEqualTo(label);
            await Assert.That((double)size.DiameterMillimetres).IsEqualTo(row.GetProperty("diameter").GetDouble());
            await Assert.That(size.Pitch.Millimetres).IsEqualTo(row.GetProperty("pitch").GetDouble());
            await Assert.That(size.UsualDepth).IsEqualTo(row.GetProperty("depth").GetDouble());
            await Assert.That(SquareThreadCatalogue.SourceDescription).IsEqualTo(row.GetProperty("source").GetString());
            await Assert.That(SquareThreadCatalogue.TryFind(size.DiameterMillimetres, out var exact)).IsTrue();
            await Assert.That(exact).IsEqualTo(size);
            await Assert.That(SquareThreadCatalogue.TryParseDesignation(label, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);
        }
    }

    [Test]
    public async Task Should_match_designation_and_numeric_lookup_boundaries()
    {
        foreach (var row in (await Read("trapezoidal-designations")).EnumerateArray())
        {
            var label = row[0].GetString()!;
            var found = TrapezoidalThreadCatalogue.TryParseDesignation(label, out var size);
            await MatchFound(found, size.ToString(), row[1], label);
        }
        foreach (var row in (await Read("square-designations")).EnumerateArray())
        {
            var label = row[0].GetString()!;
            var found = SquareThreadCatalogue.TryParseDesignation(label, out var size);
            await MatchFound(found, size.ToString(), row[1], label);
        }
        foreach (var row in (await Read("numeric")).EnumerateArray())
        {
            var input = row.GetProperty("input");
            var diameter = ReadDouble(input[0]);
            var pitch = ReadDouble(input[1]);
            var label = $"{diameter:R} by {pitch:R}";
            await MatchFound(TrapezoidalThreadCatalogue.TryFind(diameter, pitch, out var tr), tr.ToString(), row.GetProperty("trapezoidal"), label);
            await MatchFound(SquareThreadCatalogue.TryFind(diameter, pitch, out var sq), sq.ToString(), row.GetProperty("square"), label);
        }
    }

    [Test]
    public async Task Should_match_the_clearance_steps_at_and_around_each_pitch_transition()
    {
        foreach (var row in (await Read("clearance")).EnumerateArray())
        {
            var pitch = ReadDouble(row[0]);
            var expected = row[1].ValueKind == JsonValueKind.Null ? (double?)null : row[1].GetDouble();
            await Assert.That(TrapezoidalThreadGeometry.GetCrestClearance(pitch)).IsEqualTo(expected).Because($"pitch {pitch:R}");
        }
    }

    [Test]
    [Arguments("minor-zero")]
    [Arguments("minor-above-zero")]
    [Arguments("unlisted")]
    [Arguments("maximum-diameter")]
    [Arguments("diameter-above-maximum")]
    [Arguments("nonfinite")]
    public async Task Should_match_basic_trapezoidal_domain_and_positive_root_limits(string key)
    {
        var native = await Read(key);
        var diameter = ReadDouble(native.GetProperty("diameter"));
        await Assert.That(TrapezoidalPitch.TryFromMicrometres(native.GetProperty("pitch").GetUInt32(), out var pitch)).IsTrue();
        var expected = native.GetProperty("basic");
        if (expected.ValueKind == JsonValueKind.Array)
        {
            await MatchBasic(TrapezoidalThreadGeometry.GetBasicDimensions(diameter, pitch), expected, key);
        }
        else if (expected.TryGetProperty("range", out _))
        {
            var error = await Assert.That(() => TrapezoidalThreadGeometry.GetBasicDimensions(diameter, pitch)).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo("majorDiameter");
        }
        else
        {
            var error = await Assert.That(() => TrapezoidalThreadGeometry.GetBasicDimensions(diameter, pitch)).Throws<ArgumentException>();
            await Assert.That(error!.ParamName).IsEqualTo(nameof(pitch));
        }
    }

    [Test]
    [Arguments("square-external", 22, 5)]
    [Arguments("square-internal", 100, 12)]
    [Arguments("tr-external", 40, 7)]
    [Arguments("tr-internal", 40, 7)]
    [Arguments("tr-special", 25.25, 7)]
    public async Task Should_match_basic_cutting_grooves_and_directed_section_geometry(string key, double diameter, double pitch)
    {
        var native = await Read(key);
        var side = native.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var expected = native.GetProperty("result");
        var square = key.StartsWith("square", StringComparison.Ordinal);
        var found = square
            ? ThreadGrooveOperations.TryGetSquareGroove(native.GetProperty("designation").GetString(), side, out var groove, out var refusal)
            : ThreadGrooveOperations.TryGetTrapezoidalGroove(new(diameter, pitch, side), out groove, out refusal);
        await Assert.That(found).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(refusal).IsNull();
        var shape = expected.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth,
                groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [shape.GetProperty("flank_lo").GetDouble(), shape.GetProperty("flank_hi").GetDouble(), shape.GetProperty("crest_r").GetDouble(),
                shape.GetProperty("crest_flat").GetDouble(), shape.GetProperty("root_r").GetDouble(), shape.GetProperty("basic_depth").GetDouble(),
                shape.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.Side).IsEqualTo(side);
        await Assert.That(groove).IsEqualTo(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove)));
        var section = ThreadGrooveOperations.CreateSection(groove, expected.GetProperty("faceRadius").GetDouble());
        var corners = expected.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(expected.GetProperty("width").GetDouble()).Within(1e-12);
        await Assert.That(ThreadGrooveOperations.GetWidth(groove, (diameter - pitch / 2) / 2)).IsEqualTo(pitch / 2).Within(1e-12);
    }

    private static async Task MatchBasic(TrapezoidalThreadBasicDimensions actual, JsonElement native, string note)
    {
        double[] values =
        [
            actual.MajorDiameter, actual.Pitch, actual.CrestClearance, actual.PitchDiameter,
            actual.ExternalMinorDiameter, actual.InternalMinorDiameter, actual.InternalMajorDiameter,
        ];
        for (var i = 0; i < values.Length; i++)
            await Assert.That(BitConverter.DoubleToUInt64Bits(values[i])).IsEqualTo(ReadBits(native[i])).Because(note);
        await Assert.That(actual.ExternalMinorDiameter > 0 && actual.ExternalMinorDiameter < actual.InternalMinorDiameter &&
            actual.InternalMinorDiameter < actual.PitchDiameter && actual.PitchDiameter < actual.MajorDiameter &&
            actual.MajorDiameter < actual.InternalMajorDiameter).IsTrue().Because(note);
    }

    private static async Task MatchFound(bool found, string actual, JsonElement expected, string label)
    {
        await Assert.That(found).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(label);
        if (found)
            await Assert.That(actual).IsEqualTo(expected.GetString()).Because(label);
    }

    private static double ReadDouble(JsonElement value) => BitConverter.UInt64BitsToDouble(ReadBits(value));

    private static ulong ReadBits(JsonElement value) => ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
