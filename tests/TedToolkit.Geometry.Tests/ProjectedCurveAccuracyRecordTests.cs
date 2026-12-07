using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedCurveAccuracyRecordTests
{
    /// <summary>Verifies the pinned tagged JSON shapes, including a measured sample deviation of zero.</summary>
    [Test]
    [Arguments("""{"kind":"analytic"}""", "analytic", null, 0d)]
    [Arguments("""{"kind":"bounded","max_deviation_mm":0.5}""", "bounded", "max_deviation_mm", .5)]
    [Arguments("""{"kind":"sampled","max_sample_deviation_mm":0.0}""", "sampled", "max_sample_deviation_mm", 0d)]
    [Arguments("""{"max_sample_deviation_mm":0.125,"kind":"sampled"}""", "sampled", "max_sample_deviation_mm", .125)]
    public async Task Should_round_trip_the_native_accuracy_shape(string json, string kind, string? field, double deviation)
    {
        CurveAccuracyRecord expected = kind switch
        {
            "analytic" => new CurveAccuracyRecord.Analytic(),
            "bounded" => new CurveAccuracyRecord.Bounded(deviation),
            "sampled" => new CurveAccuracyRecord.Sampled(deviation),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var accuracy = JsonSerializer.Deserialize<CurveAccuracyRecord>(json);
        await Assert.That(accuracy).IsEqualTo(expected);

        using var serialized = JsonDocument.Parse(JsonSerializer.Serialize<CurveAccuracyRecord>(expected));
        await Assert.That(serialized.RootElement.GetProperty("kind").GetString()).IsEqualTo(kind);
        await Assert.That(serialized.RootElement.EnumerateObject().Count()).IsEqualTo(field is null ? 1 : 2);
        if (field is not null)
            await Assert.That(serialized.RootElement.GetProperty(field).GetDouble()).IsEqualTo(deviation);
    }

    /// <summary>Verifies that the record rejects fields and values outside the selected tagged variant.</summary>
    [Test]
    [Arguments("""{"kind":"exact"}""")]
    [Arguments("""{"kind":"bounded","max_deviation_mm":0.1,"exact":true}""")]
    [Arguments("""{"max_deviation_mm":0.1}""")]
    [Arguments("""{"kind":"bounded"}""")]
    [Arguments("""{"kind":"sampled"}""")]
    [Arguments("""{"kind":"analytic","max_deviation_mm":0}""")]
    [Arguments("""{"kind":"sampled","max_deviation_mm":0}""")]
    [Arguments("""{"kind":"sampled","max_sample_deviation_mm":null}""")]
    [Arguments("""{"kind":"sampled","max_sample_deviation_mm":"0"}""")]
    [Arguments("""{"kind":"bounded","max_deviation_mm":1e400}""")]
    [Arguments("""{"kind":"analytic","kind":"sampled","max_sample_deviation_mm":0}""")]
    [Arguments("""{"kind":"bounded","max_deviation_mm":0.5,"max_deviation_mm":0.7}""")]
    [Arguments("null")]
    public async Task Should_refuse_invalid_tagged_accuracy_json(string json)
    {
        await Assert.That(() => JsonSerializer.Deserialize<CurveAccuracyRecord>(json)).Throws<JsonException>();
    }

    /// <summary>Verifies that a positive geometric scale preserves the category and scales its deviation.</summary>
    [Test]
    [Arguments(.5)]
    [Arguments(2d)]
    public async Task Should_scale_deviation_without_changing_the_accuracy_category(double factor)
    {
        CurveAccuracyRecord analytic = new CurveAccuracyRecord.Analytic();
        CurveAccuracyRecord bounded = new CurveAccuracyRecord.Bounded(.5);
        CurveAccuracyRecord sampled = new CurveAccuracyRecord.Sampled(.25);
        CurveAccuracyRecord sampledZero = new CurveAccuracyRecord.Sampled(0);
        await Assert.That(analytic.Scale(factor)).IsEqualTo(analytic);
        await Assert.That(bounded.Scale(factor)).IsEqualTo(new CurveAccuracyRecord.Bounded(.5 * factor));
        await Assert.That(sampled.Scale(factor)).IsEqualTo(new CurveAccuracyRecord.Sampled(.25 * factor));
        await Assert.That(sampledZero.Scale(factor)).IsEqualTo(sampledZero);
    }
}
