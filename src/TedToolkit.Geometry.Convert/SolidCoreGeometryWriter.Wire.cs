// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wire shell and labeled conic carrier in solidcore-record/src/brep.rs.

using System.Buffers;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteStandaloneWire(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (record is not { Faces.IsEmpty: true, Loops.IsEmpty: true, Edges.IsEmpty: false } ||
            record.Shells is not [{ Faces.IsEmpty: true, Vertex: null } shell] ||
            record.Regions is not [{ IsExterior: true, IsVoid: false, Shells: [{ Shell: 0, IsReversed: false }] }] ||
            shell.WireEdges.Length != record.Edges.Length || shell.WireEdges.Distinct().Count() != record.Edges.Length ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedWire();

        var vertexCount = record.Vertices.Length;
        record = record.CreateCanonicalPart().Record;
        if (record.Vertices.Length != vertexCount)
            throw UnsupportedWire();
        var isLinePath = record.Edges.Length > 1;
        CurveRecord? conic = null;
        if (isLinePath)
        {
            if (!HasLinePathShape(record))
                throw UnsupportedLineWirePath();
        }
        else
            conic = ReadSingleWireConic(record);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var first = record.Edges[0];
        if (first.Curve is PolylineRecord || conic is not null)
        {
            var last = first.EndVertex!.Value;
            var curve = body.GetEdge(new(0)).Curve;
            if (curve.Evaluate(first.Start, SplineKnotSide.Right) != body.Vertices[0].Point ||
                curve.Evaluate(first.End, SplineKnotSide.Left) != body.Vertices[last].Point)
                throw conic switch
                {
                    CircleRecord => UnsupportedCircularWire(),
                    EllipseRecord => UnsupportedEllipticalWire(),
                    _ => UnsupportedWire(),
                };
        }
        var bodyTolerance = body.Tolerance;
        var edgeZones = record.Edges.Select(edge => Math.Max(bodyTolerance, edge.Tolerance)).ToArray();
        var vertexZones = record.Vertices.Select(vertex => Math.Max(bodyTolerance, vertex.Tolerance)).ToArray();
        // Without incident faces an edge or vertex inherits only the body zone. A zero body uses the least local zone.
        var bodyZone = bodyTolerance > 0 ? bodyTolerance : Math.Min(edgeZones.Min(), vertexZones.Min());
        var bodyBand = Band(bodyZone);
        var checkedBody = body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full);
        if (!checkedBody.IsValid)
        {
            if (isLinePath && checkedBody.TopologyIssues.Count != 0)
                throw UnsupportedLineWirePath();
            throw new ArgumentException("The wire does not pass full B-rep validation.", nameof(record));
        }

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
            json.WriteString("kind", "wire");
            json.WriteStartArray("edges");
            foreach (var member in record.Shells[0].WireEdges)
                json.WriteNumberValue(member);
            json.WriteEndArray();
            json.WriteEndObject();
            json.WriteEndArray();

            json.WriteStartArray("faces");
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var i = 0; i < record.Edges.Length; i++)
            {
                var edge = record.Edges[i];
                if (edge.Curve is PolylineRecord polyline)
                    WritePolylineWireEdge(json, polyline, edge, edgeZones[i]);
                else
                    WriteEdge(json, edge, edgeZones[i], conic);
            }
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var i = 0; i < vertexZones.Length; i++)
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
        var file = ReadNativeOutput(orderedBytes.WrittenMemory, out var restored);
        if (conic is not null && !PreservesConicWire(first, restored.Edges[0]))
            throw new NotSupportedException(conic is CircleRecord
                ? "The native circular wire changed its circle label, authored spline, or endpoints on readback."
                : "The native elliptical wire changed its ellipse label, authored spline, or endpoints on readback.");
        if (isLinePath && !PreservesLineWirePath(record, restored))
            throw new NotSupportedException("The native wire changed its directed line path on readback.");
        if (!BrepConverter.ToKernel(restored, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new NotSupportedException("The native wire does not pass full B-rep validation.");
        return file;
    }

    private static CurveRecord? ReadSingleWireConic(BrepRecord record)
    {
        if (record.Edges[0] is not { StartVertex: 0, EndVertex: int last, Uses: [],
                IsRayTraversalReversed: false, MassAttribute: null } edge)
            throw UnsupportedWire();
        if (edge.CurveLabel is CircleRecord circle)
        {
            var edgeZone = Math.Max(record.Tolerance ?? Brep.DefaultTolerance, edge.Tolerance);
            return HasCircularWireForm(record, edge, circle, last, edgeZone) ? circle : throw UnsupportedCircularWire();
        }
        if (edge.CurveLabel is EllipseRecord ellipse)
        {
            var edgeZone = Math.Max(record.Tolerance ?? Brep.DefaultTolerance, edge.Tolerance);
            return HasEllipticalWireForm(record, edge, ellipse, last, edgeZone) ? ellipse : throw UnsupportedEllipticalWire();
        }

        if (edge.CurveLabel is not null || last != 1 || record.Vertices.Length != 2 ||
            record.Vertices[0].Point == record.Vertices[1].Point || edge.Curve is not (SegmentRecord or PolylineRecord))
            throw UnsupportedWire();
        if (edge.Curve is SegmentRecord line)
        {
            if (edge.Start != 0 || edge.End != 1 || line.Start != record.Vertices[0].Point || line.End != record.Vertices[1].Point)
                throw UnsupportedWire();
        }
        else if (!(edge.Start < edge.End))
            throw UnsupportedWire();
        return null;
    }

    private static bool HasLinePathShape(BrepRecord record)
    {
        var triangle = record is { Vertices.Length: 3, Edges.Length: 3 };
        if (!triangle && record.Vertices.Length - 1 != record.Edges.Length)
            return false;
        var degree = new int[record.Vertices.Length];
        foreach (var edge in record.Edges)
        {
            if (edge is not { Curve: SegmentRecord line, CurveLabel: null, Start: 0, End: 1, Uses: [],
                    StartVertex: int start, EndVertex: int end, IsRayTraversalReversed: false, MassAttribute: null } ||
                line.Start == line.End || line.Start != record.Vertices[start].Point || line.End != record.Vertices[end].Point)
                return false;
            if (++degree[start] > 2 || ++degree[end] > 2)
                return false;
        }
        // Full checks connectivity by shared vertex IDs. Member order does not impose a traversal.
        if (!triangle)
            return true;

        // A three-edge cycle has no overlapping or crossing sides when its vertices are proved noncollinear.
        var origin = new RoundedVector3d(Read(record.Vertices[0].Point));
        var a = new RoundedVector3d(Read(record.Vertices[1].Point)) - origin;
        var b = new RoundedVector3d(Read(record.Vertices[2].Point)) - origin;
        var area = a.Cross(b).ScaledLength();
        return degree.All(count => count == 2) && area.Low > 0 && double.IsFinite(area.High);
    }

    private static bool PreservesLineWirePath(BrepRecord authored, BrepRecord restored) =>
        restored.Edges.Length == authored.Edges.Length &&
        restored.Shells[0].WireEdges.SequenceEqual(authored.Shells[0].WireEdges) &&
        restored.Vertices.Select(vertex => vertex.Point).SequenceEqual(authored.Vertices.Select(vertex => vertex.Point)) &&
        authored.Edges.Zip(restored.Edges).All(pair =>
            pair.First.Curve == pair.Second.Curve && pair.First.Start == pair.Second.Start && pair.First.End == pair.Second.End &&
            pair.First.StartVertex == pair.Second.StartVertex && pair.First.EndVertex == pair.Second.EndVertex);
    private static bool HasCircularWireForm(BrepRecord record, EdgeRecord edge, CircleRecord circle, int last, double edgeZone)
    {
        if (edge.Curve is not HomogeneousSplineCurveRecord { Degree: 2, Controls.Length: >= 3 and <= 9 } held ||
            !(edge.Start < edge.End && double.IsFinite(edge.End - edge.Start) && circle.Radius > 0 && double.IsFinite(circle.Radius)) ||
            held.Controls.Any(control => control.Weight < 1e-12) ||
            !Frame3d.TryReadOrthonormalAxes(Read(circle.Center), ReadVector(circle.XAxis), ReadVector(circle.YAxis), out var frame) ||
            !HasNativeCylinderFrame(frame))
            return false;

        var closed = last == 0;
        if (closed ? record.Vertices.Length != 1 || held.Controls[0] != held.Controls[^1]
            : last != 1 || record.Vertices.Length != 2 || record.Vertices[0].Point == record.Vertices[1].Point)
            return false;

        if (BrepConverter.ReadCurve(held) is not HomogeneousBSplineCurve source || !source.TryToBSplineCurve(out var form) ||
            !form.IsClamped || edge.Start != form.DomainStart || edge.End != form.DomainEnd ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(source, frame, circle.Radius, circle.Radius, out var sweep))
            return false;
        const double turnSlack = 1e-9 * Math.PI / 180;
        if (closed ? Math.Abs(sweep - Math.Tau) > turnSlack : sweep >= Math.Tau - turnSlack)
            return false;
        return FitsCircularWireSupport(held, form, frame, circle.Radius, edgeZone);
    }

    private static bool FitsCircularWireSupport(HomogeneousSplineCurveRecord held, BSplineCurve form, Frame3d frame,
        double radius, double edgeZone)
    {
        // The proxy and held carrier share their positive rational basis. The largest control conversion error bounds their difference throughout.
        var conversionError = 0d;
        var scale = Math.Max(radius, frame.Origin.MaximumMagnitude);
        for (var i = 0; i < held.Controls.Length; i++)
        {
            var control = held.Controls[i];
            var point = form.ControlPoints[i];
            var weight = (RoundedInterval)control.Weight;
            var delta = (new RoundedVector3d(point) * weight - new RoundedVector3d(Read(control.Numerator))) / weight;
            conversionError = Math.Max(conversionError, delta.ScaledLength().High);
            scale = Math.Max(scale, point.MaximumMagnitude);
        }
        var evaluation = ((RoundedInterval)scale).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32)));
        var deviation = evaluation.TightAdd(conversionError).High;
        var allowance = Math.Min(edgeZone, radius / 1024) / 2;
        if (!(deviation < allowance && double.IsFinite(allowance)))
            return false;
        var band = BSplineSurface.CreateRuledBand(form, form);
        var bounds = band.ActiveSurfaceBounds;
        // Together the two absolute enclosures bound the distance to the circle within the exported edge zone.
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
        return band.IsWithinStripSupport(bounds, plane, deviation, allowance, default) &&
            band.IsWithinStripSupport(bounds, new CylinderSurface3d(frame, radius), deviation, allowance, default);
    }

    private static bool PreservesConicWire(EdgeRecord authored, EdgeRecord restored) =>
        authored.Curve is HomogeneousSplineCurveRecord source && restored.Curve is HomogeneousSplineCurveRecord read &&
        restored.CurveLabel == authored.CurveLabel && restored.Start == authored.Start && restored.End == authored.End &&
        restored.StartVertex == authored.StartVertex && restored.EndVertex == authored.EndVertex &&
        source.Degree == read.Degree && source.Knots.SequenceEqual(read.Knots) && source.Controls.SequenceEqual(read.Controls);

    private static void WritePolylineWireEdge(Utf8JsonWriter json, PolylineRecord polyline, EdgeRecord edge, double zone)
    {
        json.WriteStartObject();
        json.WriteStartObject("curve");
        json.WriteString("kind", "polyline");
        json.WriteStartArray("points");
        foreach (var point in polyline.Points)
            Point(json, point);
        json.WriteEndArray();
        json.WriteEndObject();
        json.WritePropertyName("interval");
        Pair(json, edge.Start, edge.End);
        json.WriteStartArray("vertices");
        json.WriteNumberValue(0);
        json.WriteNumberValue(1);
        json.WriteEndArray();
        FloatProperty(json, "tolerance", Band(zone));
        json.WriteStartArray("uses");
        json.WriteEndArray();
        json.WriteEndObject();
    }

    private static NotSupportedException UnsupportedWire() =>
        new("Native wire output requires one exact straight segment or marked open polyline, one certified circular or open elliptical edge, or a supported line path in a single exterior wire shell.");

    private static NotSupportedException UnsupportedLineWirePath() =>
        new("Native wire path output requires a connected open path or a noncollinear triangle of exact directed unit-clock lines in one exterior shell.");

    private static NotSupportedException UnsupportedCircularWire() =>
        new("Native circular wire output requires a proved open arc or one-turn seam on its complete held quadratic rational form.");
}
