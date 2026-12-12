// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Maps crates/kernel/src/native.rs::encode_native_body and solidcore-record/src/brep.rs::Surface::PlacedRevolution.

using System.Buffers;
using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedPlacedRevolution(BrepRecord record, bool preserveBoundaries)
    {
        BrepConverter.ValidateRecord(record);
        if (record is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2 } ||
            record.Shells is not [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 3 }] ||
            record.Regions is not
            [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] },
            ] || exterior.IsReversed == material.IsReversed ||
            record.Faces.Count(face => face.SurfaceLabel is PlacedRevolutionSurfaceRecord) != 1 ||
            record.Faces.Any(face => face is not { Loops.Length: 1, ModeledDomain: not null, FirstSideIsReversed: false,
                ExactRoundDefinition: null, ProceduralBlend: null, ScrewSweep: null, NativeScrewSweepProvenance: null,
                Draft: null, MassAttribute: null }) ||
            record.Loops.Any(loop => loop.Vertex is not null || loop.Trims.Any(trim => trim.Edge is null ||
                trim.SingularVertex is not null || trim.ParameterInterval is not null ||
                trim.ParameterCurve is not (SplineCurve2dRecord or HomogeneousSplineCurve2dRecord))) ||
            record.Edges.Any(edge => edge is not { IsRayTraversalReversed: false, MassAttribute: null, StartVertex: not null,
                EndVertex: not null, CurveLabel: null or CircleRecord or EllipseRecord }) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedClosedPlacedRevolution();

        record = record.CreateCanonicalPart().Record;
        if (record is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2 } ||
            record.Edges.Any(edge => edge.Uses is not [{ } first, { } second] || first.IsUpper == second.IsUpper))
            throw UnsupportedClosedPlacedRevolution();

        foreach (var face in record.Faces)
        {
            var loop = record.Loops[face.Loops[0]];
            var supported = face switch
            {
                { Plane: null, Surface: not null, SurfaceLabel: PlacedRevolutionSurfaceRecord { Profile: SegmentRecord } } =>
                    loop.Trims.Length == 4,
                { Plane: not null, Surface: null, SurfaceLabel: null } => loop.Trims.Length == 1,
                _ => false,
            };
            if (!supported)
                throw UnsupportedClosedPlacedRevolution();
        }

        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, record.Tolerance.GetValueOrDefault());
        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", Band(bodyZone));
            WriteClosedOwnership(json, record);
            json.WriteStartArray("faces");
            foreach (var face in record.Faces)
            {
                json.WriteStartObject();
                json.WritePropertyName("surface");
                if (face.SurfaceLabel is PlacedRevolutionSurfaceRecord revolution)
                {
                    WritePlacedRevolution(json, revolution);
                    // The cached NURBS supplies the native face and trim parameterization.
                    json.WritePropertyName("nurbs");
                    WriteSurface(json, face.Surface!);
                }
                else
                    WritePlane(json, face.Plane!);
                var domain = face.ModeledDomain!.Value;
                json.WriteStartArray("domain");
                Pair(json, domain.UStart, domain.UEnd);
                Pair(json, domain.VStart, domain.VEnd);
                json.WriteEndArray();
                WriteLoop(json, record.Loops[face.Loops[0]]);
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var i = 0; i < record.Edges.Length; i++)
                WriteEdge(json, record.Edges[i], edgeZones[i], record.Edges[i].CurveLabel, nativeLineBodyZone: bodyZone);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var i = 0; i < record.Vertices.Length; i++)
                WriteVertex(json, record.Vertices[i], vertexZones[i]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        using var payload = JsonDocument.Parse(bytes.WrittenMemory);
        var orderedBytes = new ArrayBufferWriter<byte>();
        using (var ordered = new Utf8JsonWriter(orderedBytes))
            WritePointValueInNativeOrder(ordered, payload.RootElement);
        return ReadNativeOutput(orderedBytes.WrittenMemory, out _);
    }

    // solidcore-convert/src/lib.rs::record_surface_inner copies the profile and placement fields.
    private static void WritePlacedRevolution(Utf8JsonWriter json, PlacedRevolutionSurfaceRecord revolution)
    {
        json.WriteStartObject();
        json.WriteString("kind", "placed_revolution");
        json.WritePropertyName("profile");
        WriteCurve(json, revolution.Profile);
        json.WritePropertyName("origin");
        Point(json, revolution.AxisOrigin);
        json.WritePropertyName("axis");
        Point(json, revolution.AxisDirection);
        json.WriteStartArray("matrix");
        // Each managed row is a native column. Both encodings have the same linear element order.
        for (var column = 0; column < 4; column++)
        {
            json.WriteStartArray();
            foreach (var value in revolution.PlacementMatrix.AsSpan().Slice(column * 4, 4))
                Float(json, value);
            json.WriteEndArray();
        }
        json.WriteEndArray();
        json.WriteBoolean("forward", revolution.ProfileParameterFirst);
        json.WriteEndObject();
    }

    private static NotSupportedException UnsupportedClosedPlacedRevolution() =>
        new("Native placed revolution output requires a line profile, a held wall chart and two single-loop planar caps.");
}
