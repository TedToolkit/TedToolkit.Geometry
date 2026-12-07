using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class AmericanStraightPipeThreadTests
{
    private const string Fixture = "american_straight_pipe_threads";
    private const string Override = "TEDTOOLKIT_AMERICAN_STRAIGHT_PIPE_THREADS_REFERENCE";

    [Test]
    [Arguments(AmericanPipeThreadSeries.Npsm)]
    [Arguments(AmericanPipeThreadSeries.Npsl)]
    [Arguments(AmericanPipeThreadSeries.Npsc)]
    [Arguments(AmericanPipeThreadSeries.Npsf)]
    [Arguments(AmericanPipeThreadSeries.Npsi)]
    public async Task Should_match_the_listed_series_sizes_classes_and_rule_limits(AmericanPipeThreadSeries series)
    {
        var rows = await Read(AmericanPipeThreadCatalogue.GetSymbol(series));
        var sizes = AmericanPipeThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsGreaterThan(0);
        await Assert.That(sizes.Length).IsEqualTo(rows.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            await Assert.That(size.NominalSize.Sixteenths).IsEqualTo(row.GetProperty("size").GetUInt32());
            await Assert.That(size.ThreadsPerInch).IsEqualTo(row.GetProperty("tpi").GetDouble());
            await Assert.That(size.IsTapered).IsFalse();
            await Assert.That(size.AvailableClasses.Select(AmericanPipeThreadGeometry.GetClassName).SequenceEqual(
                row.GetProperty("classes").EnumerateArray().Select(c => c.GetString()))).IsTrue().Because(note);
            await Assert.That(AmericanPipeThreadCatalogue.TryFind(series, size.NominalSize, out var bySize)).IsTrue();
            await Assert.That(bySize).IsEqualTo(size);
            await Assert.That(AmericanPipeThreadCatalogue.TryParseDesignation(note, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);
            await Assert.That(() => size.GetGauge(ThreadSide.Internal)).Throws<ArgumentException>();
            await Assert.That(size.GetBasicDimensions()).IsEqualTo(AmericanPipeThreadGeometry.GetNptBasicDimensions(size.NominalSize));
            var hasCutter = series is AmericanPipeThreadSeries.Npsm or AmericanPipeThreadSeries.Npsl;
            await Assert.That(size.IsInAggregateCatalogue).IsEqualTo(hasCutter);
            if (!hasCutter)
                await Assert.That(() => size.GetGroove(ThreadSide.Internal)).Throws<KeyNotFoundException>();
            foreach (var toleranceClass in Enum.GetValues<AmericanPipeThreadClass>())
                await MatchLimits(() => size.GetClassLimits(toleranceClass), row.GetProperty("limits")[(int)toleranceClass], note);
            await MatchLimits(() => AmericanPipeThreadGeometry.PredictInternalClassLimits(series, size.NominalSize),
                row.GetProperty("rule")[(int)AmericanPipeThreadClass.Internal], note);
        }
    }

    [Test]
    [Arguments("npsc-off-table-5")]
    [Arguments("npsc-off-table-6")]
    [Arguments("npsf-off-table-2")]
    [Arguments("npsi-off-table-15")]
    [Arguments("prediction-unknown-size")]
    [Arguments("prediction-unsupported-series")]
    public async Task Should_compute_rule_predictions_without_creating_catalogue_sizes(string key)
    {
        var row = await Read(key);
        var series = Enum.Parse<AmericanPipeThreadSeries>(row.GetProperty("series").GetString()!, ignoreCase: true);
        var size = new PipeNominalSize(row.GetProperty("size").GetUInt32());
        await Assert.That(AmericanPipeThreadCatalogue.TryFind(series, size, out _)).IsEqualTo(row.GetProperty("catalogue").GetBoolean());
        await MatchLimits(() => AmericanPipeThreadGeometry.PredictInternalClassLimits(series, size), row.GetProperty("result"), key);
    }

    [Test]
    [Arguments("npsm-half")]
    [Arguments("npsm-half-alt")]
    [Arguments("npsc-joined")]
    [Arguments("npsl-pitch-omitted")]
    [Arguments("npsi-dryseal")]
    [Arguments("npsf-too-big")]
    [Arguments("npsl-wrong-tpi")]
    [Arguments("npsf-wrong-case")]
    public async Task Should_match_the_handbook_designations(string key)
    {
        var row = await Read(key);
        var found = AmericanPipeThreadCatalogue.TryParseDesignation(row.GetProperty("input").GetString(), out var size);
        await Assert.That(found ? size.ToString() : null).IsEqualTo(row.GetProperty("result").GetString());
    }

    [Test]
    [Arguments("npsm-basic")]
    [Arguments("npsm-2a")]
    [Arguments("npsm-2b")]
    [Arguments("npsl-external")]
    [Arguments("npsl-internal")]
    [Arguments("npsc-internal")]
    [Arguments("npsf-internal")]
    [Arguments("npsi-internal")]
    [Arguments("npsc-bad-class")]
    [Arguments("npsm-other-side")]
    public async Task Should_match_portable_class_cutters_and_refusals(string key) => await AmericanTaperPipeThreadTests.MatchPortableGroove(await Read(key), key);

    private static async Task MatchLimits(Func<AmericanPipeThreadClassLimits> evaluate, JsonElement expected, string note)
    {
        if (expected.TryGetProperty("notFound", out _))
        {
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
            return;
        }
        if (expected.TryGetProperty("invalid", out _))
        {
            await Assert.That(evaluate).Throws<ArgumentException>();
            return;
        }
        var actual = evaluate();
        var d = actual.Diameters;
        var limits = expected.GetProperty("diameters");
        double?[] values = [d.Major.Minimum, d.Major.Maximum, d.Pitch.Minimum, d.Pitch.Maximum, d.Minor.Minimum, d.Minor.Maximum];
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(ReadNumber(limits[i])).Because($"{note}, diameter {i}");
        await Assert.That(d.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None);
        await Assert.That(AmericanPipeThreadGeometry.GetClassName(actual.Class)).IsEqualTo(expected.GetProperty("class").GetString());
        await Assert.That(actual.Side == ThreadSide.Internal).IsEqualTo(expected.GetProperty("internal").GetBoolean());
        await Assert.That(actual.Allowance).IsEqualTo(ReadNumber(expected.GetProperty("allowance")));
        var kept = expected.GetProperty("kept");
        await Assert.That(actual.PitchCorrection.HasValue).IsEqualTo(kept.GetArrayLength() == 1);
        if (actual.PitchCorrection is { } correction)
        {
            await Assert.That(correction.Printed).IsEqualTo(kept[0][2].GetDouble());
            await Assert.That(correction.Predicted).IsEqualTo(kept[0][3].GetDouble());
            await Assert.That(correction.SetsMinimum).IsEqualTo(correction.Printed != 1.2365);
        }
    }

    private static double? ReadNumber(JsonElement item) => item.ValueKind == JsonValueKind.Null ? null : item.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
