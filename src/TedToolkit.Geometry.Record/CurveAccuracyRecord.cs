// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-record/src/accuracy.rs and solidcore/src/hlr.rs.

using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Describes how a projected curve represents its source.</summary>
/// <remarks>
/// Use <see cref="CurveAccuracyRecord"/> as the declared type when serializing or deserializing JSON.
/// The tagged JSON reader rejects unknown properties in every variant.
/// </remarks>
[JsonConverter(typeof(CurveAccuracyRecordJsonConverter))]
public abstract record CurveAccuracyRecord
{
    private CurveAccuracyRecord()
    {
    }

    /// <summary>An analytic representation without fitting.</summary>
    public sealed record Analytic : CurveAccuracyRecord;

    /// <summary>A representation with a producer-established bound on deviation.</summary>
    /// <param name="MaximumDeviationMillimeters">The established bound in millimeters.</param>
    public sealed record Bounded(double MaximumDeviationMillimeters) : CurveAccuracyRecord;

    /// <summary>A representation with a deviation measured at sample points.</summary>
    /// <param name="MaximumSampleDeviationMillimeters">The largest measured deviation in millimeters.</param>
    public sealed record Sampled(double MaximumSampleDeviationMillimeters) : CurveAccuracyRecord;

    /// <summary>Scales the deviation for uniform scaling of the curve.</summary>
    /// <param name="factor">The positive finite scale factor.</param>
    /// <returns>The accuracy in the same category after scaling.</returns>
    public CurveAccuracyRecord Scale(double factor) => this switch
    {
        Bounded bounded => new Bounded(bounded.MaximumDeviationMillimeters * factor),
        Sampled sampled => new Sampled(sampled.MaximumSampleDeviationMillimeters * factor),
        _ => this,
    };
}

internal sealed class CurveAccuracyRecordJsonConverter : JsonConverter<CurveAccuracyRecord>
{
    private const string BoundProperty = "max_deviation_mm";
    private const string SampleProperty = "max_sample_deviation_mm";

    public override bool HandleNull => true;

    public override CurveAccuracyRecord Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
    {
        using var document = JsonDocument.ParseValue(ref reader);
        if (document.RootElement.ValueKind != JsonValueKind.Object)
            throw new JsonException("Curve accuracy requires a tagged object.");

        string? kind = null;
        JsonProperty? deviation = null;
        foreach (var property in document.RootElement.EnumerateObject())
        {
            switch (property.Name)
            {
                case "kind" when kind is null && property.Value.ValueKind == JsonValueKind.String:
                    kind = property.Value.GetString();
                    break;
                case BoundProperty or SampleProperty when deviation is null:
                    deviation = property;
                    break;
                default:
                    throw new JsonException($"Unexpected curve accuracy property '{property.Name}'.");
            }
        }

        return kind switch
        {
            "analytic" when deviation is null => new CurveAccuracyRecord.Analytic(),
            "bounded" => new CurveAccuracyRecord.Bounded(ReadDeviation(deviation, BoundProperty)),
            "sampled" => new CurveAccuracyRecord.Sampled(ReadDeviation(deviation, SampleProperty)),
            _ => throw new JsonException("Invalid curve accuracy kind or properties."),
        };
    }

    private static double ReadDeviation(JsonProperty? property, string name)
    {
        if (property is { } field && field.NameEquals(name) && field.Value.ValueKind == JsonValueKind.Number &&
            field.Value.TryGetDouble(out var deviation) && double.IsFinite(deviation))
            return deviation;
        throw new JsonException($"Curve accuracy requires a finite number for '{name}'.");
    }

    public override void Write(Utf8JsonWriter writer, CurveAccuracyRecord value, JsonSerializerOptions options)
    {
        writer.WriteStartObject();
        switch (value)
        {
            case CurveAccuracyRecord.Analytic:
                writer.WriteString("kind", "analytic");
                break;
            case CurveAccuracyRecord.Bounded bounded:
                writer.WriteString("kind", "bounded");
                writer.WriteNumber(BoundProperty, bounded.MaximumDeviationMillimeters);
                break;
            case CurveAccuracyRecord.Sampled sampled:
                writer.WriteString("kind", "sampled");
                writer.WriteNumber(SampleProperty, sampled.MaximumSampleDeviationMillimeters);
                break;
            default:
                throw new JsonException("Invalid curve accuracy value.");
        }
        writer.WriteEndObject();
    }
}
