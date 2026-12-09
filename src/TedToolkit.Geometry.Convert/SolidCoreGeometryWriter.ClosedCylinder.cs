// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cylinder, caps and matched edge-use clocks in solidcore-convert/src/brep/record.rs.

using System.Buffers;
using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedCylinder(BrepRecord record, bool preserveBoundaries)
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
            throw UnsupportedCylinder();

        record = record.CreateCanonicalPart().Record;
        if (record is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2 })
            throw UnsupportedCylinder();
        var wallFaces = Enumerable.Range(0, record.Faces.Length)
            .Where(index => record.Faces[index].SurfaceLabel is CylinderSurfaceRecord).ToArray();
        if (wallFaces is not [var wallIndex] ||
            record.Faces[wallIndex] is not { Plane: null, Surface: { } wallForm, SurfaceLabel: CylinderSurfaceRecord cylinder })
            throw UnsupportedCylinder();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var bodyBand = Band(bodyZone);
        if (!body.IsManifoldSolid || !body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new ArgumentException("The capped cylinder does not pass full B-rep validation.", nameof(record));

        var frame = ReadFrame(cylinder.Frame);
        if (!HasNativeCylinderFrame(frame))
            throw UnsupportedCylinder();
        var wall = body.GetFace(new(wallIndex)).NurbsForm;
        var domain = ReadNativeCylinderChart(wall, cylinder, frame, record.Faces[wallIndex].ModeledDomain, bodyZone, out var reach);
        var wallLoop = ReadCylinderWallLoop(record, record.Loops[record.Faces[wallIndex].Loops[0]], domain,
            out var lowerRim, out var upperRim, out var seam);
        var lower = ReadCylinderRim(record, lowerRim, wallIndex, frame, cylinder.Radius, domain.UEnd, 0, reach, out var lowVertex);
        var upper = ReadCylinderRim(record, upperRim, wallIndex, frame, cylinder.Radius, domain.UEnd, domain.VEnd, reach, out var highVertex);
        var line = ReadCylinderSeam(record, seam, wallIndex, lowVertex, highVertex, frame, cylinder.Radius, domain.VEnd, reach);
        var faceDomains = new FaceDomainRecord[3];
        var capPlanes = new PlanarSurfaceRecord?[3];
        var loops = new LoopRecord[3];
        faceDomains[wallIndex] = domain;
        loops[wallIndex] = wallLoop;
        var caps = new HashSet<int>();
        for (var index = 0; index < record.Faces.Length; index++)
        {
            if (index == wallIndex)
                continue;
            var face = record.Faces[index];
            var loop = record.Loops[face.Loops[0]];
            if (face.SurfaceLabel is not null || loop.Trims is not [{ Edge: int rim } trim] ||
                (rim != lowerRim && rim != upperRim) || !caps.Add(rim))
                throw UnsupportedCylinder();
            var cap = body.GetFace(new(index));
            capPlanes[index] = ReadCylinderCap(face, cap, frame, rim == lowerRim ? 0 : domain.VEnd, reach, out faceDomains[index]);
            loops[index] = loop with { Trims = [trim with { ParameterCurve = ReadCylinderCapTrim(trim.ParameterCurve, domain.UEnd) }] };
        }

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", bodyBand);
            WriteClosedOwnership(json, record);
            json.WriteStartArray("faces");
            for (var index = 0; index < record.Faces.Length; index++)
            {
                json.WriteStartObject();
                json.WritePropertyName("surface");
                if (index == wallIndex)
                {
                    json.WriteStartObject();
                    json.WriteString("kind", "cylinder");
                    WriteNativeFrame(json, cylinder.Frame);
                    FloatProperty(json, "radius", cylinder.Radius);
                    json.WriteEndObject();
                    json.WritePropertyName("nurbs");
                    WriteSurface(json, wallForm);
                }
                else
                    WritePlane(json, capPlanes[index]!);
                var chart = faceDomains[index];
                json.WriteStartArray("domain");
                Pair(json, chart.UStart, chart.UEnd);
                Pair(json, chart.VStart, chart.VEnd);
                json.WriteEndArray();
                WriteLoop(json, loops[index]);
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var index = 0; index < record.Edges.Length; index++)
                if (index == seam)
                    WriteEdge(json, line, edgeZones[index]);
                else
                    WriteEdge(json, record.Edges[index], edgeZones[index], index == lowerRim ? lower : upper);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var index = 0; index < record.Vertices.Length; index++)
                WriteVertex(json, record.Vertices[index], vertexZones[index]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        // The native binary encoder sorts object keys and leaves the original number kinds intact.
        using var payload = JsonDocument.Parse(bytes.WrittenMemory);
        var orderedBytes = new ArrayBufferWriter<byte>();
        using (var ordered = new Utf8JsonWriter(orderedBytes))
            WritePointValueInNativeOrder(ordered, payload.RootElement);

        var file = ReadNativeOutput(orderedBytes.WrittenMemory, out var restored);
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        if (restored.Faces[wallIndex].SurfaceLabel is not CylinderSurfaceRecord ||
            restored.Edges[lowerRim].CurveLabel is not CircleRecord || restored.Edges[upperRim].CurveLabel is not CircleRecord ||
            !rebuilt.IsManifoldSolid || !rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new NotSupportedException("The native capped cylinder does not retain its analytic carriers and full B-rep validation.");
        return file;
    }

    private static bool HasNativeCylinderFrame(Frame3d frame)
    {
        // Both the native cylinder and its circle labels require unit, perpendicular axes to eight machine epsilons.
        var limit = 8 * (Math.BitIncrement(1) - 1);
        var x = new RoundedVector3d(frame.XAxis);
        var y = new RoundedVector3d(frame.YAxis);
        return (x.Length() - 1).Magnitude <= limit && (y.Length() - 1).Magnitude <= limit && x.Dot(y).Magnitude <= limit;
    }

    private static FaceDomainRecord ReadNativeCylinderChart(BSplineSurface wall, CylinderSurfaceRecord label, Frame3d frame,
        FaceDomainRecord? modeled, double bodyZone, out double reach, bool useFusedQuarterResidual = false)
    {
        var u = Math.Tau * label.Radius;
        var h = wall.DomainV.End;
        var chart = new FaceDomainRecord(0, 0, u, h);
        // The cache is authoritative. Admit arithmetic noise in a complete quarter net without rewriting its knots or controls.
        reach = Math.Min(bodyZone / 128, 1e-9);
        var magnitude = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(label.Radius).TightAdd(h);
        var rounding = magnitude.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32))).High;
        if (!(label.Radius > 0 && h > 0 && rounding > 0 && rounding <= reach) ||
            wall is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            wall.DomainU != (0d, u) || wall.DomainV.Start != 0 || modeled is { } explicitChart && explicitChart != chart ||
            !wall.KnotsV.SequenceEqual([0d, 0, h, h]) || !HasNativeCylinderQuarterClock(wall.KnotsU, u, useFusedQuarterResidual))
            throw UnsupportedCylinder();
        var reference = SurfaceOfRevolution3d.CreateBoundedCylinder(frame, label.Radius, h).ToBSplineSurface();
        if (wall.Weights.Length != reference.Weights.Length ||
            !wall.LiesOnAnalyticSupport(new CylinderSurface3d(frame, label.Radius)))
            throw UnsupportedCylinder();
        for (var i = 0; i < wall.Weights.Length; i++)
            if (Math.Abs(wall.Weights[i] - reference.Weights[i]) > CertifiedGeometry.Gamma(4) ||
                !WithinNativeCylinderReach(wall.ControlPoints[i], reference.ControlPoints[i], rounding))
                throw UnsupportedCylinder();
        return chart;
    }

    private static bool HasNativeCylinderQuarterClock(ReadOnlySpan<double> knots, double end, bool useFusedQuarterResidual = false)
    {
        if (knots is not [0, 0, 0, var a, var aa, var b, var bb, var c, var cc, var d, var dd, var ddd] ||
            a != aa || b != bb || c != cc || d != end || dd != end || ddd != end)
            return false;
        var roundoff = ((RoundedInterval)end).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(4)));
        if (useFusedQuarterResidual)
        {
            // A fused residual avoids widening the large quarter value before subtracting it.
            // The outward neighbor bounds the exact difference against the same gamma budget.
            return WithinFusedResidual(a, .25) && WithinFusedResidual(b, .5) && WithinFusedResidual(c, .75);
        }
        return ((RoundedInterval)a - (RoundedInterval)end * .25).Magnitude <= roundoff.High &&
            ((RoundedInterval)b - (RoundedInterval)end * .5).Magnitude <= roundoff.High &&
            ((RoundedInterval)c - (RoundedInterval)end * .75).Magnitude <= roundoff.High;

        bool WithinFusedResidual(double knot, double fraction) =>
            Math.BitIncrement(Math.Abs(Math.FusedMultiplyAdd(end, fraction, -knot))) <= roundoff.Low;
    }

    private static LoopRecord ReadCylinderWallLoop(BrepRecord record, LoopRecord loop, FaceDomainRecord domain,
        out int lowerRim, out int upperRim, out int seam)
    {
        if (loop.Trims.Length != 4)
            throw UnsupportedCylinder();
        Coordinate2[] corners = [new(0, 0), new(domain.UEnd, 0), new(domain.UEnd, domain.VEnd), new(0, domain.VEnd)];
        var edges = new int[4];
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        var rotation = -1;
        for (var i = 0; i < loop.Trims.Length; i++)
        {
            var trim = loop.Trims[i];
            if (trim.Edge is not int edgeIndex)
                throw UnsupportedCylinder();
            var edge = record.Edges[edgeIndex];
            var (from, to) = ReadCylinderLinearUv(trim.ParameterCurve, edge.Start, edge.End);
            var start = trim.IsReversed ? to : from;
            var end = trim.IsReversed ? from : to;
            if (i == 0)
                rotation = Array.IndexOf(corners, start);
            var side = (rotation + i) % 4;
            if (rotation < 0 || start != corners[side] || end != corners[(side + 1) % 4])
                throw UnsupportedCylinder();
            edges[side] = edgeIndex;
            var clock = side % 2 == 0 ? domain.UEnd : domain.VEnd;
            trims.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [from, to], [0, 0, clock, clock]) });
        }
        if (edges[0] == edges[2] || edges[1] != edges[3] || edges[0] == edges[1] || edges[2] == edges[1])
            throw UnsupportedCylinder();
        lowerRim = edges[0];
        upperRim = edges[2];
        seam = edges[1];
        return loop with { Trims = trims.MoveToImmutable() };
    }

    private static (Coordinate2 Start, Coordinate2 End) ReadCylinderLinearUv(CurveRecord curve, double a, double b)
    {
        return curve switch
        {
            SegmentRecord { Start.Z: 0, End.Z: 0 } line when a == 0 && b == 1 =>
                (new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y)),
            SplineCurve2dRecord { Degree: 1, Knots: [var u0, var u1, var u2, var u3], Controls: [var p, var q] }
                when u0 == a && u1 == a && u2 == b && u3 == b => (p, q),
            SplineCurveRecord { Degree: 1, Knots: [var u0, var u1, var u2, var u3], Controls: [var p, var q] } spline
                when p.Z == 0 && q.Z == 0 && spline.Weights.IsDefaultOrEmpty && u0 == a && u1 == a && u2 == b && u3 == b =>
                (new(p.X, p.Y), new(q.X, q.Y)),
            _ => throw UnsupportedCylinder(),
        };
    }

    private static CircleRecord ReadCylinderRim(BrepRecord record, int id, int wall, Frame3d frame, double radius,
        double turn, double station, double reach, out int vertex)
    {
        var edge = record.Edges[id];
        if (edge is not { Start: 0, StartVertex: int end, Uses: [{ LoopIndex: 0 } first, { LoopIndex: 0 } second] } ||
            edge.End != turn || edge.EndVertex != end || first.Face == second.Face || first.IsUpper == second.IsUpper ||
            (first.Face != wall && second.Face != wall) || edge.CurveLabel is not (null or CircleRecord))
            throw UnsupportedCylinder();
        vertex = end;
        var center = frame.ToWorld(new Point3d(0, 0, station));
        var rimFrame = ReadFrame(new(Write(center), Write(frame.XAxis), Write(frame.YAxis)));
        var circle = new CircleRecord(Write(center), Write(frame.XAxis), Write(frame.YAxis), radius);
        if (edge.CurveLabel is CircleRecord label && label != circle ||
            !WithinNativeCylinderReach(Read(record.Vertices[vertex].Point), frame.ToWorld(new Point3d(radius, 0, station)), reach))
            throw UnsupportedCylinder();
        var (count, knots) = edge.Curve switch
        {
            SplineCurveRecord { Degree: 2 } spline => (spline.Controls.Length, spline.Knots),
            HomogeneousSplineCurveRecord { Degree: 2 } spline => (spline.Controls.Length, spline.Knots),
            _ => throw UnsupportedCylinder(),
        };
        if (count != 9 || !HasNativeCylinderQuarterClock(knots.AsSpan(), turn) ||
            HomogeneousBSplineCurve.ClassifyNativeConicForm(BrepConverter.ReadCurve(edge.Curve), rimFrame, radius, radius) !=
                HomogeneousBSplineCurve.ConicFormAgreement.Matched)
            throw UnsupportedCylinder();
        return circle;
    }

    private static EdgeRecord ReadCylinderSeam(BrepRecord record, int id, int wall, int low, int high, Frame3d frame,
        double radius, double height, double reach)
    {
        var edge = record.Edges[id];
        if (low == high || edge is not { Start: 0, CurveLabel: null, Uses: [{ LoopIndex: 0 } first, { LoopIndex: 0 } second] } ||
            edge.StartVertex != low || edge.EndVertex != high || first.Face != wall || second.Face != wall ||
            first.IsUpper == second.IsUpper || first.TrimIndex == second.TrimIndex)
            throw UnsupportedCylinder();
        var (a, b) = edge.Curve switch
        {
            SegmentRecord segment when edge.End == 1 => (segment.Start, segment.End),
            SplineCurveRecord { Degree: 1, Controls: [var start, var end], Knots: [0, 0, var hi, var hh] } spline
                when spline.Weights.IsDefaultOrEmpty && edge.End == height && hi == height && hh == height => (start, end),
            _ => throw UnsupportedCylinder(),
        };
        var lower = record.Vertices[low].Point;
        var upper = record.Vertices[high].Point;
        var lowerPoint = Read(lower);
        var upperPoint = Read(upper);
        var heldStart = Read(a);
        var heldEnd = Read(b);
        var expectedStart = frame.ToWorld(new Point3d(radius, 0, 0));
        var expectedEnd = frame.ToWorld(new Point3d(radius, 0, height));
        if (edge.Curve is SegmentRecord && (a != lower || b != upper) ||
            !WithinNativeCylinderReach(heldStart, lowerPoint, reach) || !WithinNativeCylinderReach(heldEnd, upperPoint, reach) ||
            !WithinNativeCylinderReach(heldStart, expectedStart, reach) || !WithinNativeCylinderReach(heldEnd, expectedEnd, reach))
            throw UnsupportedCylinder();

        // Use the authored lower vertex as the line origin. A decoded length-clock spline can differ at its upper
        // endpoint by a rounding of the native affine evaluation, even when the fresh segment was endpoint-exact.
        var basisPoint = lowerPoint.Along(frame.ZAxis, 1);
        var lineOrigin = new RoundedVector3d(lowerPoint);
        var direction = new RoundedVector3d(basisPoint) - lineOrigin;
        var offset = direction * (RoundedInterval)height;
        if (basisPoint == lowerPoint || !WithinNativeCylinderReach(lowerPoint, expectedStart, reach) ||
            !CoversEnd(upperPoint) || !CoversEnd(heldEnd) || !CoversEnd(expectedEnd))
            throw UnsupportedCylinder();
        return edge with { Curve = new SegmentRecord(lower, Write(basisPoint)), End = height };

        bool CoversEnd(Point3d point) => ((new RoundedVector3d(point) - lineOrigin) - offset).ScaledLength().High <= reach;
    }

    private static PlanarSurfaceRecord ReadCylinderCap(FaceRecord face, BrepFace cap, Frame3d frame, double station,
        double reach, out FaceDomainRecord chart)
    {
        var bounds = cap.Surface.ActiveSurfaceBounds;
        var natural = new FaceDomainRecord(bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y);
        chart = face.ModeledDomain ?? natural;
        var centerPoint = frame.ToWorld(new Point3d(0, 0, station));
        var center = new RoundedVector3d(centerPoint);
        var spline = cap.Plane is null ? cap.NurbsForm : null;
        if (spline is not null && (chart != natural || spline is not
            { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true }))
            throw UnsupportedCylinder();

        // The primitive's lower cap swaps the wall frame axes. Read the actual spline's four controls below
        // to verify this chart. Differencing translated oblique controls can perturb the axes out of square.
        var plane = cap.Plane ?? (station == 0
            ? new PlanarSurface3d(centerPoint, frame.YAxis, frame.XAxis)
            : new PlanarSurface3d(centerPoint, frame.XAxis, frame.YAxis));
        if (!HasNativeSquareAxes(plane))
            throw UnsupportedCylinder();
        var axis = new RoundedVector3d(frame.ZAxis);
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        (double U, double V)[] corners = [(chart.UStart, chart.VStart), (chart.UStart, chart.VEnd),
            (chart.UEnd, chart.VStart), (chart.UEnd, chart.VEnd)];
        for (var i = 0; i < corners.Length; i++)
        {
            var mapped = origin + u * (RoundedInterval)corners[i].U + v * (RoundedInterval)corners[i].V;
            // The four differences bound the complete affine or bilinear replacement with nonnegative basis weights.
            if ((mapped - center).Dot(axis).Magnitude > reach || spline is not null &&
                (mapped - new RoundedVector3d(spline.ControlPoints[i])).ScaledLength().High > reach)
                throw UnsupportedCylinder();
        }
        return face.Plane ?? SurfaceConverter.WritePlane(plane);
    }

    private static HomogeneousSplineCurve2dRecord ReadCylinderCapTrim(CurveRecord curve, double turn,
        bool useFusedQuarterResidual = false)
    {
        var authored = curve switch
        {
            HomogeneousSplineCurve2dRecord { Degree: 2, Controls.Length: 9 } uv => uv,
            SplineCurveRecord { Degree: 2, Controls.Length: 9, Weights.Length: 9 } uv
                when uv.Controls.All(point => point.Z == 0) => new HomogeneousSplineCurve2dRecord(2,
                    [.. uv.Controls.Select((point, i) => new HomogeneousCoordinate2(new(point.X * uv.Weights[i], point.Y * uv.Weights[i]), uv.Weights[i]))], uv.Knots),
            _ => throw UnsupportedCylinder(),
        };
        if (!HasNativeCylinderQuarterClock(authored.Knots.AsSpan(), turn, useFusedQuarterResidual) ||
            authored.Controls.Any(point => !(point.Weight >= 1e-12)))
            throw UnsupportedCylinder();
        return authored;
    }

    private static bool WithinNativeCylinderReach(Point3d lhs, Point3d rhs, double reach) =>
        (new RoundedVector3d(lhs) - new RoundedVector3d(rhs)).ScaledLength().High <= reach;

    private static void WriteNativeFrame(Utf8JsonWriter json, FrameRecord frame)
    {
        json.WriteStartObject("frame");
        json.WritePropertyName("origin");
        Point(json, frame.Origin);
        json.WritePropertyName("x_axis");
        Point(json, frame.XAxis);
        json.WritePropertyName("y_axis");
        Point(json, frame.YAxis);
        json.WriteEndObject();
    }

    private static NotSupportedException UnsupportedCylinder() =>
        new("Native cylinder output requires one full cylindrical wall, its paired straight seam and two planar single-rim caps.");
}
