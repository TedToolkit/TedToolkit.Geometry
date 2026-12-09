// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the isolated vertex shell in solidcore-record/src/brep.rs and brep/topology.rs.

using System.Buffers;
using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteIsolatedVertex(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (!record.Faces.IsEmpty || !record.Edges.IsEmpty || !record.Loops.IsEmpty ||
            record.Vertices is not [{ MassAttribute: null } vertex] ||
            record.Shells is not [{ Vertex: 0, Faces.IsEmpty: true, WireEdges.IsEmpty: true }] ||
            record.Regions is not [{ IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 }] }])
            throw new NotSupportedException("Native point output requires one isolated vertex without a mass attribute in the exterior region.");

        // With no faces or edges, the vertex inherits the body's zone and supplies the fallback when the body zone is zero.
        var bodyZone = record.Tolerance ?? Brep.DefaultTolerance;
        var vertexZone = Math.Max(bodyZone, vertex.Tolerance);
        var bodyBand = Band(bodyZone > 0 ? bodyZone : vertexZone);

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", bodyBand);

            json.WriteStartArray("regions");
            json.WriteStartObject();
            json.WriteStartArray("shells");
            json.WriteNumberValue(0);
            json.WriteEndArray();
            json.WriteBoolean("void", false);
            json.WriteEndObject();
            json.WriteEndArray();

            json.WriteStartArray("shells");
            json.WriteStartObject();
            json.WriteString("kind", "vertex");
            json.WriteNumber("vertex", 0);
            json.WriteEndObject();
            json.WriteEndArray();

            json.WriteStartArray("faces");
            json.WriteEndArray();
            json.WriteStartArray("edges");
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            WriteVertex(json, vertex, vertexZone);
            json.WriteEndArray();
            json.WriteEndObject();

            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        // The native serializer orders object keys lexicographically. Apply this before creating the new wire document.
        using var payload = JsonDocument.Parse(bytes.WrittenMemory);
        var orderedBytes = new ArrayBufferWriter<byte>();
        using (var ordered = new Utf8JsonWriter(orderedBytes))
            WritePointValueInNativeOrder(ordered, payload.RootElement);

        var file = ReadNativeOutput(orderedBytes.WrittenMemory, out var restored);
        if (!BrepConverter.ToKernel(restored, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new NotSupportedException("The native point does not pass full B-rep validation.");
        return file;
    }

    private static void WritePointValueInNativeOrder(Utf8JsonWriter json, JsonElement value)
    {
        switch (value.ValueKind)
        {
            case JsonValueKind.Object:
                json.WriteStartObject();
                foreach (var property in value.EnumerateObject().OrderBy(property => property.Name, StringComparer.Ordinal))
                {
                    json.WritePropertyName(property.Name);
                    WritePointValueInNativeOrder(json, property.Value);
                }
                json.WriteEndObject();
                break;
            case JsonValueKind.Array:
                json.WriteStartArray();
                foreach (var item in value.EnumerateArray())
                    WritePointValueInNativeOrder(json, item);
                json.WriteEndArray();
                break;
            case JsonValueKind.Number:
                json.WriteRawValue(value.GetRawText(), skipInputValidation: true);
                break;
            default:
                value.WriteTo(json);
                break;
        }
    }
}
