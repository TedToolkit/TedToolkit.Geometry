// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the capped cone and singular-side omission in SolidCore gallery case #11774.

using System.Buffers;
using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedApexCone(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (record is not { Faces.Length: 2, Loops.Length: 2, Edges.Length: 2, Vertices.Length: 2 } ||
            record.Shells is not [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 2 }] ||
            record.Regions is not [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] }
            ] || exterior.IsReversed == material.IsReversed ||
            record.Faces.Any(face => face is not { Loops.Length: 1, ProceduralBlend: null, ScrewSweep: null,
                NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null }) ||
            record.Loops.Any(loop => loop.Vertex is not null || loop.Trims.Any(trim => trim.ParameterInterval is not null)) ||
            record.Edges.Any(edge => edge.IsRayTraversalReversed || edge.MassAttribute is not null || edge.StartVertex is null || edge.EndVertex is null) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedApexCone();

        record = record.CreateCanonicalPart().Record;
        var walls = Enumerable.Range(0, record.Faces.Length).Where(i => record.Faces[i].SurfaceLabel is ConeSurfaceRecord).ToArray();
        if (record is not { Faces.Length: 2, Loops.Length: 2, Edges.Length: 2, Vertices.Length: 2 } || walls is not [var wallIndex] ||
            record.Faces[wallIndex] is not { Plane: null, Surface: { } wallForm, SurfaceLabel: ConeSurfaceRecord cone })
            throw UnsupportedApexCone();
        var capIndex = 1 - wallIndex;
        var cap = record.Faces[capIndex];
        var capLoop = record.Loops[cap.Loops[0]];

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var band = Band(bodyZone);
        var frame = ReadFrame(cone.Frame);
        var reach = Math.Min(bodyZone / 128, 1e-9);
        var wallFace = body.GetFace(new(wallIndex));
        var coneChart = ReadApexConeChart(wallFace, cone, frame, reach);
        var (domain, apexRow, radius, apexPoint) = coneChart;
        RequireEncodableApex(wallForm, apexRow, apexPoint);
        var wallLoop = ReadApexConeLoop(record, wallIndex, domain, apexRow);
        if (cap.SurfaceLabel is not null || capLoop.Trims is not [{ Edge: int capRim, SingularVertex: null } capTrim] ||
            capRim != wallLoop.Rim || !WithinNativeCylinderReach(Read(record.Vertices[wallLoop.Apex].Point), apexPoint, reach))
            throw UnsupportedApexCone();

        var station = apexRow == 0 ? domain.VEnd : 0;
        var circle = ReadFrustumRim(record, wallLoop.Rim, wallIndex, frame, radius, station, reach, out var rimVertex);
        var (low, high) = apexRow == 0 ? (wallLoop.Apex, rimVertex) : (rimVertex, wallLoop.Apex);
        CheckFrustumSeam(record, wallLoop.Seam, wallIndex, low, high, frame, apexRow == 0 ? 0 : radius,
            apexRow == 0 ? radius : 0, domain.VEnd, reach);
        var capPlane = ReadCylinderCap(cap, body.GetFace(new(capIndex)), frame, station, reach, out var capDomain);
        var encodedCap = capLoop with { Trims = [capTrim with { ParameterCurve = ReadCylinderCapTrim(capTrim.ParameterCurve, 1) }] };
        if (!HasOutwardApexCone(body.WithTolerance(bodyZone)))
            throw new ArgumentException("The capped cone does not pass full and outward B-rep validation.", nameof(record));

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", band);
            WriteClosedOwnership(json, record);
            json.WriteStartArray("faces");
            for (var index = 0; index < record.Faces.Length; index++)
            {
                json.WriteStartObject();
                json.WritePropertyName("surface");
                if (index == wallIndex)
                {
                    json.WriteStartObject();
                    json.WriteString("kind", "cone");
                    WriteNativeFrame(json, cone.Frame);
                    FloatProperty(json, "radius_at_origin", cone.RadiusAtOrigin);
                    FloatProperty(json, "half_angle", cone.HalfAngleRadians);
                    json.WriteEndObject();
                    json.WritePropertyName("nurbs");
                    WriteSurface(json, wallForm);
                }
                else
                    WritePlane(json, capPlane);
                var chart = index == wallIndex ? domain : capDomain;
                json.WriteStartArray("domain");
                Pair(json, chart.UStart, chart.UEnd);
                Pair(json, chart.VStart, chart.VEnd);
                json.WriteEndArray();
                WriteLoop(json, index == wallIndex ? wallLoop.Encoded : encodedCap);
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var index = 0; index < record.Edges.Length; index++)
            {
                var edge = record.Edges[index];
                WriteEdge(json, edge with { Uses = CompactUses(edge, wallIndex, wallLoop.Positions) }, edgeZones[index],
                    index == wallLoop.Rim ? circle : null, nativeLineBodyZone: index == wallLoop.Seam ? bodyZone : 0);
            }
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var index = 0; index < record.Vertices.Length; index++)
                WriteVertex(json, record.Vertices[index], vertexZones[index]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        var sorted = new ArrayBufferWriter<byte>();
        using (var payload = JsonDocument.Parse(bytes.WrittenMemory))
        using (var json = new Utf8JsonWriter(sorted))
            WritePointValueInNativeOrder(json, payload.RootElement);
        var file = ReadNativeOutput(sorted.WrittenMemory, out var restored);
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        var rebuiltChart = ReadApexConeChart(rebuilt.GetFace(new(wallIndex)), cone, frame, reach);
        var rebuiltLoop = ReadApexConeLoop(restored, wallIndex, domain, apexRow);
        if (rebuiltChart != coneChart || rebuiltLoop.Apex != wallLoop.Apex || rebuiltLoop.Seam != wallLoop.Seam ||
            rebuiltLoop.Rim != wallLoop.Rim || restored.Faces[wallIndex].SurfaceLabel != cone ||
            restored.Edges[wallLoop.Rim].CurveLabel != circle || !HasOutwardApexCone(rebuilt) ||
            !rebuilt.TryBoundEdgeTrimGap(new(wallLoop.Seam), reach, out _) ||
            !HasFrustumRimLifts(restored, rebuilt, wallIndex, wallLoop.Rim, 1 - apexRow, reach))
            throw UnsupportedApexCone();
        for (var index = 0; index < record.Edges.Length; index++)
            if (!CompactUses(record.Edges[index], wallIndex, wallLoop.Positions)
                    .SequenceEqual(CompactUses(restored.Edges[index], wallIndex, rebuiltLoop.Positions)))
                throw UnsupportedApexCone();
        return file;
    }

    private static (FaceDomainRecord Domain, int ApexRow, double Radius, Point3d Apex) ReadApexConeChart(
        BrepFace face, ConeSurfaceRecord cone, Frame3d frame, double reach)
    {
        var form = face.NurbsForm;
        var height = form.DomainV.End;
        var domain = new FaceDomainRecord(0, 0, 1, height);
        if (!(reach > 0 && height > reach && Math.Abs(cone.HalfAngleRadians) >= 1e-12 &&
              Math.Abs(cone.HalfAngleRadians) < Math.PI / 2 && cone.RadiusAtOrigin >= 0) || !HasNativeCylinderFrame(frame) ||
            form is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2, Weights.Length: 18 } ||
            form.DomainU != (0d, 1d) || form.DomainV.Start != 0 || face.ModeledDomain is { } modeled && modeled != form.ActiveSurfaceBounds ||
            !form.KnotsV.SequenceEqual([0d, 0, height, height]) || !HasNativeCylinderQuarterClock(form.KnotsU, 1))
            throw UnsupportedApexCone();

        var support = new ConeSurface3d(frame, cone.RadiusAtOrigin, cone.HalfAngleRadians);
        var apexRow = cone.RadiusAtOrigin == 0 ? 0 : 1;
        var radius = apexRow == 0 ? support.Slope * height : cone.RadiusAtOrigin;
        var apexStation = apexRow == 0 ? 0 : height;
        var magnitude = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(radius).TightAdd(height);
        var rounding = magnitude.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32))).High;
        var declaredApexRadius = ((RoundedInterval)support.Slope).TightMultiply(apexStation).TightAdd(cone.RadiusAtOrigin);
        if (!(radius > reach && rounding > 0 && rounding <= reach && declaredApexRadius.Magnitude <= rounding) ||
            !form.LiesOnAnalyticSupport(support))
            throw UnsupportedApexCone();

        var reference = SurfaceOfRevolution3d.CreateCone(frame, apexRow == 0 ? 0 : radius,
            apexRow == 0 ? radius : 0, height).ToBSplineSurface();
        var apex = form.ControlPoints[apexRow];
        for (var index = 0; index < form.ControlPoints.Length; index++)
            if (!(form.Weights[index] > 0) || Math.Abs(form.Weights[index] - reference.Weights[index]) > CertifiedGeometry.Gamma(4) ||
                !WithinNativeCylinderReach(form.ControlPoints[index], reference.ControlPoints[index], rounding) ||
                index % 2 == apexRow && form.ControlPoints[index] != apex)
                throw UnsupportedApexCone();
        // The clamped endpoint row is exactly constant and has positive weights.
        return (domain, apexRow, radius, apex);
    }

    private static (LoopRecord Encoded, int Rim, int Seam, int Apex, int[] Positions) ReadApexConeLoop(
        BrepRecord record, int wallIndex, FaceDomainRecord domain, int apexRow)
    {
        var loop = record.Loops[record.Faces[wallIndex].Loops[0]];
        if (loop is not { Vertex: null, Trims.Length: 4 })
            throw UnsupportedApexCone();
        Coordinate2[] corners = [new(0, 0), new(1, 0), new(1, domain.VEnd), new(0, domain.VEnd)];
        var encoded = ImmutableArray.CreateBuilder<TrimRecord>(3);
        var positions = new int[4];
        var edges = new int[4];
        var collapsedSide = 2 * apexRow;
        var apex = -1;
        var rotation = -1;
        for (var index = 0; index < loop.Trims.Length; index++)
        {
            var trim = loop.Trims[index];
            var (start, end) = trim.Edge is { } edge ? (record.Edges[edge].Start, record.Edges[edge].End) : (0d, 1d);
            var (a, b) = ReadCylinderLinearUv(trim.ParameterCurve, start, end);
            var (from, to) = trim.IsReversed ? (b, a) : (a, b);
            if (index == 0)
                rotation = Array.IndexOf(corners, from);
            if (rotation < 0)
                throw UnsupportedApexCone();
            var side = (rotation + index) % corners.Length;
            if (from != corners[side] || to != corners[(side + 1) % corners.Length])
                throw UnsupportedApexCone();
            if (side == collapsedSide)
            {
                if (trim.Edge is not null || trim.SingularVertex is not { } vertex)
                    throw UnsupportedApexCone();
                apex = vertex;
                positions[index] = -1;
                continue;
            }
            if (trim.Edge is not { } spatialEdge || trim.SingularVertex is not null)
                throw UnsupportedApexCone();
            edges[side] = spatialEdge;
            positions[index] = encoded.Count;
            encoded.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [a, b], [start, start, end, end]) });
        }
        var rim = edges[2 - collapsedSide];
        if (apex < 0 || edges[1] != edges[3] || edges[1] == rim)
            throw UnsupportedApexCone();
        return (loop with { Trims = encoded.MoveToImmutable() }, rim, edges[1], apex, positions);
    }

    private static void RequireEncodableApex(SplineSurfaceRecord form, int apexRow, Point3d apex)
    {
        var exact = Write(apex);
        for (var index = apexRow; index < form.Controls.Length; index += 2)
        {
            var point = form.Controls[index];
            var weight = form.Weights[index];
            // The wire stores rounded homogeneous numerators. The reader divides them by the stored weight.
            var decoded = new Coordinate3((point.X * weight) / weight, (point.Y * weight) / weight, (point.Z * weight) / weight);
            if (decoded != exact)
                throw new NotSupportedException("The native rational control encoding cannot preserve the exactly collapsed apex.");
        }
    }

    private static ImmutableArray<EdgeUseReferenceRecord> CompactUses(EdgeRecord edge, int wall, int[] positions) =>
        [.. edge.Uses!.Value.Select(use => use.Face == wall ? use with { TrimIndex = positions[use.TrimIndex] } : use)];

    private static bool HasOutwardApexCone(Brep body) =>
        body.IsManifoldSolid && body.GetMaterialCensus() == (1, 0) && body.CheckBrep(BrepValidationLevel.Full).IsValid &&
        body.GetCertifiedVolumeSign() == BrepVolumeSign.Positive;

    private static NotSupportedException UnsupportedApexCone() =>
        new("Native capped cone output requires a full conical wall, one proved apex, its double-used affine seam and one disk cap.");
}
