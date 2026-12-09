// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authored label in solidcore-record/src/brep/sweep.rs.

using System.Text.Json;

namespace TedToolkit.Geometry.Record;

/// <summary>A SolidCore screw surface label carried for exchange on its original spline and parameter chart.</summary>
/// <remarks>Readers recheck the native record and its association with the face before retaining the label.
/// The label supplies no evaluation or deviation certificate.</remarks>
public sealed record NativeScrewSweepProvenanceRecord
{
    // Match the per-document tagged value limit used by SolidCoreTaggedBinary.
    internal const int MaximumBodyValues = 20_000_000;

    /// <summary>Creates an independent copy of an authored SolidCore screw label.</summary>
    /// <param name="surface">The original native surface object with its screw definition.</param>
    /// <param name="formFingerprint">The hexadecimal fingerprint of the spline and its modeled rectangle.</param>
    public NativeScrewSweepProvenanceRecord(JsonElement surface, string formFingerprint)
    {
        Surface = surface.ValueKind == JsonValueKind.Undefined ? default : surface.Clone();
        FormFingerprint = formFingerprint;
    }

    /// <summary>Gets the original native surface object, including its profile, map and claimed bound.</summary>
    public JsonElement Surface { get; }

    /// <summary>Gets the version-one SHA-256 fingerprint of the associated modeled spline record.</summary>
    public string FormFingerprint { get; }

    internal void ValidateStructure(ref int remaining)
    {
        BrepRecord.Require(FormFingerprint is { Length: 64 } && FormFingerprint.All(char.IsAsciiHexDigitUpper) &&
            Surface.ValueKind == JsonValueKind.Object, "A native screw label requires a surface and its form fingerprint.");
        ValidateValue(Surface, 0, ref remaining);
    }

    private static void ValidateValue(JsonElement value, int depth, ref int remaining)
    {
        BrepRecord.Require(remaining > 0 && depth <= 8, "Native screw labels exceed the portable geometry budget.");
        remaining--;
        switch (value.ValueKind)
        {
            case JsonValueKind.Object:
                foreach (var field in value.EnumerateObject())
                    ValidateValue(field.Value, depth + 1, ref remaining);
                break;
            case JsonValueKind.Array:
                foreach (var item in value.EnumerateArray())
                    ValidateValue(item, depth + 1, ref remaining);
                break;
            case JsonValueKind.Number:
                BrepRecord.Require(value.TryGetDouble(out var number) && Math.Abs(number) <= 1e12,
                    "A native screw label contains a number outside the SolidCore record range.");
                break;
            case JsonValueKind.String:
            case JsonValueKind.True:
            case JsonValueKind.False:
            case JsonValueKind.Null:
                break;
            default:
                throw new ArgumentException("A native screw label contains an invalid value.");
        }
    }
}
