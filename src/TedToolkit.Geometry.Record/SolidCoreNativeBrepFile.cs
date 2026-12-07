// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the SCBREP05 envelope in solidcore-record/src/native.rs.

using System.Text.Json;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents the wire document of a SolidCore SCBREP05 body file.</summary>
/// <remarks>The envelope accepts SolidCore geometry schema versions four and five. Binary framing and envelope checks occur
/// here. A geometry consumer validates the contents of the topology and support tables before use.</remarks>
public sealed partial class SolidCoreNativeBrepFile
{
    private const double MaximumFileMagnitude = 1e12;
    private static ReadOnlySpan<byte> Magic => "SCBREP05"u8;

    private SolidCoreNativeBrepFile(JsonElement payload)
    {
        Payload = payload;
    }

    /// <summary>Gets the complete wire document, preserving field order and numeric kinds.</summary>
    public JsonElement Payload { get; }

    /// <summary>Gets the geometry tables in their original SolidCore schema version.</summary>
    public JsonElement Solid => Payload.GetProperty("solid");

    /// <summary>Gets the version-one metadata, including geometry provenance and pass-through appearance fields.</summary>
    public JsonElement Metadata => Payload.GetProperty("metadata");

    /// <summary>Gets the original measured body size in model units. Zero represents an unmeasured body.</summary>
    public double MeasuredSize => Payload.GetProperty("runtime").GetProperty("size").GetDouble();

    /// <summary>Reads an SCBREP05 file into an independent wire document.</summary>
    /// <exception cref="InvalidDataException">The header, tagged data, or envelope is invalid.</exception>
    public static SolidCoreNativeBrepFile Decode(ReadOnlySpan<byte> bytes)
    {
        if (bytes.Length > SolidCoreTaggedBinary.MaximumBytes || !bytes.StartsWith(Magic))
            throw new InvalidDataException("The native B-rep version or size is invalid.");
        var payload = SolidCoreTaggedBinary.Decode(bytes[Magic.Length..], MaximumFileMagnitude);
        ValidateEnvelope(payload);
        return new(payload);
    }

    /// <summary>Copies a supplied wire document after checking its envelope.</summary>
    /// <param name="payload">The SolidCore object with solid, metadata and runtime fields.</param>
    /// <exception cref="InvalidDataException">The envelope is invalid.</exception>
    public static SolidCoreNativeBrepFile FromPayload(JsonElement payload)
    {
        ValidateEnvelope(payload);
        return new(payload.Clone());
    }

    /// <summary>Writes the wire document as SCBREP05 bytes.</summary>
    /// <exception cref="ArgumentException">A value exceeds the file's encoding limits.</exception>
    public byte[] Encode() => SolidCoreTaggedBinary.Encode(Payload, Magic, MaximumFileMagnitude);
}
