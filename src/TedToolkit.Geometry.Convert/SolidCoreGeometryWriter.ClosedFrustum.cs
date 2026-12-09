// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the capped frustum in solidcore-convert/tests/brep.rs::every_primitive_goes_round_unchanged.

using System.Buffers;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedFrustum(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (record is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2 } ||
            record.Shells is not [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 3 }] ||
            record.Regions is not [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] }
            ] || exterior.IsReversed == material.IsReversed ||
            record.Faces.Any(face => face is not { Loops.Length: 1, ProceduralBlend: null, ScrewSweep: null,
                NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null }) ||
            record.Loops.Any(loop => loop.Vertex is not null || loop.Trims.Any(trim => trim.SingularVertex is not null || trim.ParameterInterval is not null)) ||
            record.Edges.Any(edge => edge.IsRayTraversalReversed || edge.MassAttribute is not null || edge.StartVertex is null || edge.EndVertex is null) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedFrustum();

        record = record.CreateCanonicalPart().Record;
        var walls = Enumerable.Range(0, record.Faces.Length).Where(index => record.Faces[index].SurfaceLabel is ConeSurfaceRecord).ToArray();
        if (record is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2 } || walls is not [var wallIndex] ||
            record.Faces[wallIndex] is not { Plane: null, Surface: { } wallForm, SurfaceLabel: ConeSurfaceRecord cone })
            throw UnsupportedFrustum();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var bodyBand = Band(bodyZone);
        if (!body.IsManifoldSolid || !body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new ArgumentException("The capped frustum does not pass full B-rep validation.", nameof(record));

        var frame = ReadFrame(cone.Frame);
        var wall = body.GetFace(new(wallIndex)).NurbsForm;
        var chart = ReadNativeFrustumChart(wall, cone, frame, record.Faces[wallIndex].ModeledDomain, bodyZone,
            out var topRadius, out var reach);
        var wallLoop = record.Loops[record.Faces[wallIndex].Loops[0]];
        // Identify the four exact rectangle sides without adopting the cylinder's retimed seam clock.
        _ = ReadCylinderWallLoop(record, wallLoop, chart, out var lowerRim, out var upperRim, out var seam);
        var lower = ReadFrustumRim(record, lowerRim, wallIndex, frame, cone.RadiusAtOrigin, 0, reach, out var lowVertex);
        var upper = ReadFrustumRim(record, upperRim, wallIndex, frame, topRadius, chart.VEnd, reach, out var highVertex);
        CheckFrustumSeam(record, seam, wallIndex, lowVertex, highVertex, frame, cone.RadiusAtOrigin, topRadius, chart.VEnd, reach);

        var domains = new FaceDomainRecord[3];
        var capPlanes = new PlanarSurfaceRecord?[3];
        var loops = new LoopRecord[3];
        domains[wallIndex] = chart;
        loops[wallIndex] = wallLoop with { Trims = [.. wallLoop.Trims.Select(trim => PreserveFrustumWallTrim(record, trim))] };
        var caps = new HashSet<int>();
        for (var index = 0; index < record.Faces.Length; index++)
        {
            if (index == wallIndex)
                continue;
            var face = record.Faces[index];
            var loop = record.Loops[face.Loops[0]];
            if (face.SurfaceLabel is not null || loop.Trims is not [{ Edge: int rim } trim] ||
                rim != lowerRim && rim != upperRim || !caps.Add(rim))
                throw UnsupportedFrustum();
            capPlanes[index] = ReadCylinderCap(face, body.GetFace(new(index)), frame, rim == lowerRim ? 0 : chart.VEnd,
                reach, out domains[index]);
            loops[index] = loop with { Trims = [trim with { ParameterCurve = ReadCylinderCapTrim(trim.ParameterCurve, chart.UEnd) }] };
        }

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", bodyBand);
            WriteClosedOwnership(json, record, separated: false);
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
                    WritePlane(json, capPlanes[index]!);
                var domain = domains[index];
                json.WriteStartArray("domain");
                Pair(json, domain.UStart, domain.UEnd);
                Pair(json, domain.VStart, domain.VEnd);
                json.WriteEndArray();
                WriteLoop(json, loops[index]);
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var index = 0; index < record.Edges.Length; index++)
                WriteEdge(json, record.Edges[index], edgeZones[index], index == seam ? null : index == lowerRim ? lower : upper,
                    nativeLineBodyZone: index == seam ? bodyZone : 0);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var index = 0; index < record.Vertices.Length; index++)
                WriteVertex(json, record.Vertices[index], vertexZones[index]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        using var payload = JsonDocument.Parse(bytes.WrittenMemory);
        var orderedBytes = new ArrayBufferWriter<byte>();
        using (var sorted = new Utf8JsonWriter(orderedBytes))
            WritePointValueInNativeOrder(sorted, payload.RootElement);

        var file = ReadNativeOutput(orderedBytes.WrittenMemory, out var restored);
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        if (restored.Faces[wallIndex].SurfaceLabel != cone || restored.Edges[lowerRim].CurveLabel != lower ||
            restored.Edges[upperRim].CurveLabel != upper || !rebuilt.IsManifoldSolid ||
            !rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid || rebuilt.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            throw UnsupportedFrustum();
        if (!rebuilt.TryBoundEdgeTrimGap(new(seam), reach, out _) ||
            !HasFrustumRimLifts(restored, rebuilt, wallIndex, lowerRim, 0, reach) ||
            !HasFrustumRimLifts(restored, rebuilt, wallIndex, upperRim, 1, reach))
            throw UnsupportedFrustum();
        return file;
    }

    private static bool HasFrustumRimLifts(BrepRecord record, Brep body, int wallIndex, int rimIndex, int row, double reach)
    {
        var edge = record.Edges[rimIndex];
        if (edge is not { Start: 0, End: 1, Curve: HomogeneousSplineCurveRecord { Degree: 2, Controls.Length: 9 } rim,
                Uses: [{ } a, { } b] } || a.Face == b.Face || a.Face != wallIndex && b.Face != wallIndex)
            return false;

        var (wallUse, capUse) = a.Face == wallIndex ? (a, b) : (b, a);
        var wall = body.GetFace(new(wallIndex)).NurbsForm;
        var station = row == 0 ? wall.DomainV.Start : wall.DomainV.End;
        var wallTrim = ReadTrim(wallUse);
        // The authored UV line is exactly (t, station). The clamped transverse basis selects its boundary row.
        if (wallTrim is not { ParameterCurve: SplineCurve2dRecord { Degree: 1, Knots: [0, 0, 1, 1], Controls: [var start, var end] } } ||
            start != new Coordinate2(0, station) || end != new Coordinate2(1, station) ||
            wall is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2, Weights.Length: 18 } ||
            !wall.KnotsV.SequenceEqual([wall.DomainV.Start, wall.DomainV.Start, wall.DomainV.End, wall.DomainV.End]) ||
            !rim.Knots.AsSpan().SequenceEqual(wall.KnotsU))
            return false;

        var capTrim = ReadTrim(capUse);
        var cap = body.GetFace(new(capUse.Face));
        if (cap.Plane is not { } plane || cap.ModeledDomain is not { } capDomain ||
            capTrim is not { ParameterCurve: HomogeneousSplineCurve2dRecord { Degree: 2, Controls.Length: 9 } uv } ||
            !rim.Knots.AsSpan().SequenceEqual(uv.Knots.AsSpan()))
            return false;

        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var capGap = 0d;
        var outsideU = 0d;
        var outsideV = 0d;
        for (var i = 0; i < rim.Controls.Length; i++)
        {
            var rimControl = rim.Controls[i];
            var uvControl = uv.Controls[i];
            var wallControl = 2 * i + row;
            if (!(rimControl.Weight > 0 && double.IsFinite(rimControl.Weight)) ||
                uvControl.Weight != rimControl.Weight || wall.Weights[wallControl] != rimControl.Weight)
                return false;

            // Equal positive weights and knots make every paired point difference a convex combination
            // of these outward-enclosed control differences, over all spans and both endpoint limits.
            RoundedInterval weight = rimControl.Weight;
            var rimPoint = new RoundedVector3d(Read(rimControl.Numerator)) / weight;
            if (!((new RoundedVector3d(wall.ControlPoints[wallControl]) - rimPoint).ScaledLength().High <= reach))
                return false;
            var u = ((RoundedInterval)uvControl.Numerator.X).TightDivide(weight);
            var v = ((RoundedInterval)uvControl.Numerator.Y).TightDivide(weight);
            if (!u.IsFinite || !v.IsFinite)
                return false;
            var lifted = origin + axisU * u + axisV * v;
            capGap = Math.Max(capGap, (lifted - rimPoint).ScaledLength().High);
            outsideU = Math.Max(outsideU, Outside(u, capDomain.U));
            outsideV = Math.Max(outsideV, Outside(v, capDomain.V));
        }

        // Also debit any distance to the finite UV rectangle. The rounded corner enclosure can
        // straddle an exact cap limit by a few ulps without increasing the allowed model-space gap.
        return ((RoundedInterval)capGap).TightAdd(axisU.ScaledLength().TightMultiply(outsideU))
            .TightAdd(axisV.ScaledLength().TightMultiply(outsideV)).High <= reach;

        TrimRecord ReadTrim(EdgeUseReferenceRecord use) =>
            record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

        static double Outside(RoundedInterval coordinate, ParameterInterval domain) => Math.Max(
            ((RoundedInterval)domain.Min).TightSubtract(coordinate.Low).High,
            ((RoundedInterval)coordinate.High).TightSubtract(domain.Max).High);
    }

    private static FaceDomainRecord ReadNativeFrustumChart(BSplineSurface wall, ConeSurfaceRecord cone, Frame3d frame,
        FaceDomainRecord? modeled, double bodyZone, out double topRadius, out double reach)
    {
        var height = wall.DomainV.End;
        var chart = new FaceDomainRecord(0, 0, 1, height);
        reach = Math.Min(bodyZone / 128, 1e-9);
        if (!(cone.RadiusAtOrigin > reach && height > reach && Math.Abs(cone.HalfAngleRadians) >= 1e-12 &&
              Math.Abs(cone.HalfAngleRadians) < Math.PI / 2) || !HasNativeCylinderFrame(frame) ||
            wall is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            wall.DomainU != (0d, 1d) || wall.DomainV.Start != 0 || modeled is { } explicitChart && explicitChart != chart ||
            !wall.KnotsV.SequenceEqual([0d, 0, height, height]) || !HasNativeCylinderQuarterClock(wall.KnotsU, 1))
            throw UnsupportedFrustum();

        var support = new ConeSurface3d(frame, cone.RadiusAtOrigin, cone.HalfAngleRadians);
        var endRadius = ((RoundedInterval)support.Slope).TightMultiply(height).TightAdd(cone.RadiusAtOrigin);
        topRadius = Math.FusedMultiplyAdd(support.Slope, height, cone.RadiusAtOrigin);
        if (!endRadius.IsFinite || !(endRadius.Low > reach) || topRadius == cone.RadiusAtOrigin)
            throw UnsupportedFrustum();
        var magnitude = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(Math.Max(cone.RadiusAtOrigin, endRadius.High)).TightAdd(height);
        var rounding = magnitude.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32))).High;
        if (!(rounding > 0 && rounding <= reach))
            throw UnsupportedFrustum();

        // The support equation and the full reference net establish both the positive nappe and the authored quarter phase.
        var reference = SurfaceOfRevolution3d.CreateCone(frame, cone.RadiusAtOrigin, topRadius, height).ToBSplineSurface();
        if (wall.Weights.Length != reference.Weights.Length || !wall.LiesOnAnalyticSupport(support))
            throw UnsupportedFrustum();
        for (var index = 0; index < wall.Weights.Length; index++)
            if (Math.Abs(wall.Weights[index] - reference.Weights[index]) > CertifiedGeometry.Gamma(4) ||
                !WithinNativeCylinderReach(wall.ControlPoints[index], reference.ControlPoints[index], rounding))
                throw UnsupportedFrustum();
        return chart;
    }

    private static CircleRecord ReadFrustumRim(BrepRecord record, int id, int wall, Frame3d frame, double radius,
        double station, double reach, out int vertex)
    {
        var edge = record.Edges[id];
        if (edge is not { Start: 0, End: 1, StartVertex: int end, Uses: [{ LoopIndex: 0 } first, { LoopIndex: 0 } second] } ||
            edge.EndVertex != end || first.Face == second.Face || first.IsUpper == second.IsUpper ||
            (first.Face != wall && second.Face != wall) || edge.CurveLabel is not (null or CircleRecord))
            throw UnsupportedFrustum();
        vertex = end;
        var center = frame.ToWorld(new Point3d(0, 0, station));
        var circle = edge.CurveLabel as CircleRecord ?? new(Write(center), Write(frame.XAxis), Write(frame.YAxis), radius);
        var rimFrame = ReadFrame(new(circle.Center, circle.XAxis, circle.YAxis));
        var radiusGap = ((RoundedInterval)circle.Radius).TightSubtract(radius).Magnitude;
        if (!HasNativeCylinderFrame(rimFrame) || circle.XAxis != Write(frame.XAxis) || circle.YAxis != Write(frame.YAxis) ||
            !(circle.Radius > 0 && radiusGap <= reach) || !WithinNativeCylinderReach(rimFrame.Origin, center, reach) ||
            !WithinNativeCylinderReach(Read(record.Vertices[vertex].Point), frame.ToWorld(new Point3d(radius, 0, station)), reach))
            throw UnsupportedFrustum();

        var (count, knots) = edge.Curve switch
        {
            SplineCurveRecord { Degree: 2 } spline => (spline.Controls.Length, spline.Knots),
            HomogeneousSplineCurveRecord { Degree: 2 } spline => (spline.Controls.Length, spline.Knots),
            _ => throw UnsupportedFrustum(),
        };
        if (count != 9 || !HasNativeCylinderQuarterClock(knots.AsSpan(), 1) ||
            HomogeneousBSplineCurve.ClassifyNativeConicForm(BrepConverter.ReadCurve(edge.Curve), rimFrame, circle.Radius,
                circle.Radius) != HomogeneousBSplineCurve.ConicFormAgreement.Matched)
            throw UnsupportedFrustum();
        return circle;
    }

    private static void CheckFrustumSeam(BrepRecord record, int id, int wall, int low, int high, Frame3d frame,
        double baseRadius, double topRadius, double height, double reach)
    {
        var edge = record.Edges[id];
        if (low == high || edge is not { CurveLabel: null, Uses: [{ LoopIndex: 0 } first, { LoopIndex: 0 } second] } ||
            first.Face != wall || second.Face != wall || first.IsUpper == second.IsUpper || first.TrimIndex == second.TrimIndex)
            throw UnsupportedFrustum();
        var forward = edge.StartVertex == low && edge.EndVertex == high;
        if (!forward && (edge.StartVertex != high || edge.EndVertex != low))
            throw UnsupportedFrustum();

        var (a, b) = edge.Curve switch
        {
            SegmentRecord segment when edge.Start == 0 && edge.End == 1 => (segment.Start, segment.End),
            SplineCurveRecord { Degree: 1, Controls: [var start, var end], Knots: [var k0, var k1, var k2, var k3] } spline
                when spline.Weights.IsDefaultOrEmpty && k0 == edge.Start && k1 == k0 && k2 == edge.End && k3 == k2 => (start, end),
            _ => throw UnsupportedFrustum(),
        };
        var expectedStart = frame.ToWorld(new Point3d(baseRadius, 0, 0));
        var expectedEnd = frame.ToWorld(new Point3d(topRadius, 0, height));
        if (!forward)
            (expectedStart, expectedEnd) = (expectedEnd, expectedStart);
        if (!WithinNativeCylinderReach(Read(a), expectedStart, reach) || !WithinNativeCylinderReach(Read(b), expectedEnd, reach) ||
            !WithinNativeCylinderReach(Read(a), Read(record.Vertices[edge.StartVertex!.Value].Point), reach) ||
            !WithinNativeCylinderReach(Read(b), Read(record.Vertices[edge.EndVertex!.Value].Point), reach))
            throw UnsupportedFrustum();
    }

    private static TrimRecord PreserveFrustumWallTrim(BrepRecord record, TrimRecord trim)
    {
        var edge = record.Edges[trim.Edge!.Value];
        var (a, b) = ReadCylinderLinearUv(trim.ParameterCurve, edge.Start, edge.End);
        return trim with { ParameterCurve = new SplineCurve2dRecord(1, [a, b], [edge.Start, edge.Start, edge.End, edge.End]) };
    }

    private static NotSupportedException UnsupportedFrustum() =>
        new("Native frustum output requires a full positive-radius conical wall, its straight seam and two planar single-rim caps.");
}
