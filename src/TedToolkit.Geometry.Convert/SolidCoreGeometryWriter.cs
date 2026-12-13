// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline sheet, sweep label and ordering in solidcore-convert/src/brep/record.rs.

using System.Buffers;
using System.Globalization;
using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteSheet(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (record.Faces is not [var face] || face.Surface is not { } form || face.Loops is not [0] ||
            face.FirstSideIsReversed || face.Plane is not null || face.SurfaceLabel is not null ||
            face.ProceduralBlend is not null || face.Draft is not null || face.MassAttribute is not null ||
            record.Loops is not [{ Vertex: null } loop] || loop.Trims.Length != 4 ||
            record.Edges.Length != 4 || record.Vertices.Length != 4 ||
            record.Shells is not [{ Vertex: null, WireEdges.IsEmpty: true } shell] ||
            record.Regions is not [{ IsExterior: true, IsVoid: false, Shells: [{ Shell: 0, IsReversed: false }] }] ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedSheet();

        // The native sheet keeps the natural use, which also selects the canonical face-loop walk.
        if (shell.Faces is [{ Face: 0 } compact])
        {
            if (compact.IsReversed)
                throw new NotSupportedException("Native export requires the natural authored side of a compact sheet.");
        }
        else if (shell.Faces is [var side, var opposite] && side.Face == 0 && opposite.Face == 0 &&
            side.IsReversed != opposite.IsReversed)
        {
            if (side.IsReversed)
                record = record with { Shells = [shell with { Faces = [opposite, side] }] };
        }
        else
            throw UnsupportedSheet();

        record = record.CreateCanonicalPart().Record;
        if (record.Edges.Length != 4 || record.Vertices.Length != 4)
            throw UnsupportedSheet();
        loop = record.Loops[0];
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var faceZone = Math.Max(body.Tolerance, face.Tolerance);
        // Native output carries face tolerance through its boundary zones. A zero body takes the least available boundary zone.
        var bodyZone = body.Tolerance > 0 ? body.Tolerance :
            Math.Max(faceZone, Math.Min(record.Edges.Min(edge => edge.Tolerance), record.Vertices.Min(vertex => vertex.Tolerance)));
        var bodyBand = Band(bodyZone);
        // Validate the same geometry and local zones at the body zone the native file will carry.
        var checkedBody = body.WithTolerance(bodyZone);
        if (!checkedBody.CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new ArgumentException("The spline sheet does not pass full B-rep validation.", nameof(record));
        var kernelFace = body.GetFace(new(0));
        var bounds = kernelFace.Surface.ActiveSurfaceBounds;
        var domain = new FaceDomainRecord(bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y);
        CheckRectangularBoundary(record, loop, domain);
        var screw = ScrewSweepDefinitionConverter.Write(kernelFace.ScrewSweepDefinition);
        var provenance = face.NativeScrewSweepProvenance;
        if (face.ScrewSweep is not null && screw is null ||
            provenance is not null && (screw is not null || kernelFace.NativeScrewProvenance is null))
            throw new NotSupportedException("The screw label does not certify on the authored spline sheet.");

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", bodyBand);
            WriteSheetOwnership(json);

            json.WriteStartArray("faces");
            json.WriteStartObject();
            json.WritePropertyName("surface");
            if (provenance is not null)
                provenance.Surface.WriteTo(json);
            else if (screw is not null)
                WriteScrew(json, screw);
            else
                WriteSurface(json, form);
            if (screw is not null || provenance is not null)
            {
                json.WritePropertyName("nurbs");
                WriteSurface(json, form);
            }
            json.WriteStartArray("domain");
            Pair(json, domain.UStart, domain.UEnd);
            Pair(json, domain.VStart, domain.VEnd);
            json.WriteEndArray();
            WriteLoop(json, loop);
            json.WriteEndObject();
            json.WriteEndArray();

            json.WriteStartArray("edges");
            for (var index = 0; index < record.Edges.Length; index++)
            {
                var edge = record.Edges[index];
                var nativeLineBodyZone = edge.NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: not null } &&
                    SheetLineFitsNativeReach(checkedBody, new(index), bodyZone) ? bodyZone : 0;
                WriteEdge(json, edge, Math.Max(faceZone, edge.Tolerance), nativeLineBodyZone: nativeLineBodyZone);
            }
            json.WriteEndArray();

            json.WriteStartArray("vertices");
            foreach (var vertex in record.Vertices)
                WriteVertex(json, vertex, Math.Max(faceZone, vertex.Tolerance));
            json.WriteEndArray();
            json.WriteEndObject();

            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        var file = ReadNativeOutput(bytes.WrittenMemory, out var restored);
        if (screw is not null && restored.Faces[0].ScrewSweep is null)
            throw new NotSupportedException("The screw label could not be retained in the native output.");
        // A raw label binds to the stored net, including its Cartesian bits after decoding homogeneous coordinates.
        if (provenance is not null && restored.Faces[0].NativeScrewSweepProvenance?.FormFingerprint != provenance.FormFingerprint)
            throw new NotSupportedException("The native spline encoding changed the cache bound to the raw screw label.");
        if (!BrepConverter.ToKernel(restored, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new NotSupportedException("The native spline sheet does not pass full B-rep validation.");
        return file;
    }

    private static SolidCoreNativeBrepFile ReadNativeOutput(ReadOnlyMemory<byte> json, out BrepRecord restored)
    {
        using var document = JsonDocument.Parse(json);
        var file = SolidCoreNativeBrepFile.FromPayload(document.RootElement);
        try
        {
            restored = BrepConverter.FromSolidCoreNative(file);
        }
        catch (InvalidDataException error)
        {
            throw new NotSupportedException("The geometry exceeds the supported native record constraints.", error);
        }
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        return file;
    }

    private static void WriteMetadataAndRuntime(Utf8JsonWriter json, bool preserveBoundaries)
    {
        json.WriteStartObject("metadata");
        json.WriteNumber("version", 1);
        json.WriteNull("color");
        json.WriteNull("paint");
        json.WriteNull("boundaries");
        json.WriteNull("face_sources");
        json.WriteNull("history");
        json.WriteBoolean("preserve_boundaries", preserveBoundaries);
        json.WriteEndObject();
        json.WriteStartObject("runtime");
        FloatProperty(json, "size", 0);
        json.WriteNull("coarse_missing");
        json.WriteEndObject();
    }

    private static void WriteEdge(Utf8JsonWriter json, EdgeRecord edge, double zone, CurveRecord? conic = null,
        double nativeLineBodyZone = 0)
    {
        json.WriteStartObject();
        json.WritePropertyName("curve");
        if (conic is not null)
        {
            json.WriteStartObject();
            switch (conic)
            {
                case CircleRecord circle:
                    json.WriteString("kind", "circle");
                    WriteNativeFrame(json, new(circle.Center, circle.XAxis, circle.YAxis));
                    FloatProperty(json, "radius", circle.Radius);
                    break;
                case EllipseRecord ellipse:
                    json.WriteString("kind", "ellipse");
                    WriteNativeFrame(json, new(ellipse.Center, ellipse.XAxis, ellipse.YAxis));
                    json.WritePropertyName("radii");
                    Pair(json, ellipse.XRadius, ellipse.YRadius);
                    break;
                default:
                    throw new ArgumentException("The native edge label must be a circle or ellipse.", nameof(conic));
            }
            json.WriteEndObject();
            json.WritePropertyName("nurbs");
        }
        var carrier = edge.Curve;
        if (conic is null && nativeLineBodyZone > 0 &&
            edge.NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: not null } native &&
            native.TryRead(edge, out var basis) && basis is not null &&
            NativeBareLineFits(edge, basis, Math.Min(zone, nativeLineBodyZone)))
            carrier = basis;
        WriteCurve(json, carrier);
        json.WritePropertyName("interval");
        Pair(json, edge.Start, edge.End);
        json.WriteStartArray("vertices");
        json.WriteNumberValue(edge.StartVertex!.Value);
        json.WriteNumberValue(edge.EndVertex!.Value);
        json.WriteEndArray();
        FloatProperty(json, "tolerance", Band(zone));
        json.WriteStartArray("uses");
        foreach (var use in edge.Uses!.Value)
        {
            json.WriteStartObject();
            json.WriteNumber("face", use.Face);
            json.WriteNumber("loop", use.LoopIndex);
            json.WriteNumber("position", use.TrimIndex);
            json.WriteBoolean("upper", use.IsUpper);
            json.WriteEndObject();
        }
        json.WriteEndArray();
        json.WriteEndObject();
    }

    private static bool SheetLineFitsNativeReach(Brep body, BrepEdgeId id, double bodyZone)
    {
        var edge = body.GetEdge(id);
        var reach = NativeLineReach(bodyZone);
        return reach > 0 && edge.StartVertex is { } start && edge.EndVertex is { } end &&
            WithinNativeCylinderReach(edge.Curve.Evaluate(edge.Interval.Min), body.GetVertex(start).Point, reach) &&
            WithinNativeCylinderReach(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), body.GetVertex(end).Point, reach) &&
            body.TryBoundEdgeTrimGap(id, reach, out _);
    }

    private static double NativeLineReach(double zone) => Math.Min(((RoundedInterval)zone).TightDivide(128).Low, 1e-9);

    internal static bool NativeBareLineFits(EdgeRecord edge, SegmentRecord basis, double zone)
    {
        var reach = NativeLineReach(zone);
        var from = CoordinateConversion.Read(basis.Start);
        var to = CoordinateConversion.Read(basis.End);
        var parameter = Math.Max(Math.Abs(edge.Start), Math.Abs(edge.End));
        if (!(reach > 0 && parameter <= NativeScalarMaximum && Math.Max(from.MaximumMagnitude, to.MaximumMagnitude) <= NativeScalarMaximum) ||
            edge.Curve is not SplineCurveRecord { Degree: 1, Controls: [var first, var last], Weights.IsDefaultOrEmpty: true })
            return false;

        var delta = to.OffsetFrom(from);
        var square = ((RoundedInterval)delta.X).TightMultiply(delta.X).TightAdd(((RoundedInterval)delta.Y).TightMultiply(delta.Y))
            .TightAdd(((RoundedInterval)delta.Z).TightMultiply(delta.Z));
        // The native canonical line divides its rounded basis difference by sqrt of the sum of squares.
        if (!square.IsFinite || !(square.Low >= 2.2250738585072014e-308))
            return false;
        var length = RoundedInterval.Outward(Math.Sqrt(square.Low), Math.Sqrt(square.High));
        var error = new RoundedVector3d(CoordinateError(from.X, delta.X, first.X, last.X),
            CoordinateError(from.Y, delta.Y, first.Y, last.Y), CoordinateError(from.Z, delta.Z, first.Z, last.Z));
        return error.ScaledLength().High <= reach;

        double CoordinateError(double origin, double component, double a, double b)
        {
            if (component == 0)
                return Math.Max(((RoundedInterval)origin).TightSubtract(a).Magnitude, ((RoundedInterval)origin).TightSubtract(b).Magnitude);
            var unit = ((RoundedInterval)component).TightDivide(length);
            var slopeError = length.TightMultiply(unit).TightSubtract(component).Magnitude;
            var drift = ((RoundedInterval)parameter).TightMultiply(slopeError);
            // The native point paths multiply t, scale and unit in either order, then add the origin.
            var magnitude = ((RoundedInterval)parameter).TightMultiply(length.High).TightMultiply(unit.Magnitude)
                .TightAdd(Math.Abs(origin));
            var subnormal = ((RoundedInterval)length.High).TightAdd(unit.Magnitude).TightAdd(8).TightMultiply(double.Epsilon);
            var evaluated = magnitude.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(3))).TightAdd(subnormal);
            // The difference between the exact affine basis and the stored clamped form is affine on the whole interval.
            var source = Math.Max(FmaEndpointError(edge.Start, a), FmaEndpointError(edge.End, b));
            return drift.TightAdd(evaluated).TightAdd(source).High;

            double FmaEndpointError(double t, double stored) =>
                ((RoundedInterval)t).TightMultiply(component).TightAdd(origin).TightSubtract(stored).Magnitude;
        }
    }

    private static void WriteVertex(Utf8JsonWriter json, VertexRecord vertex, double zone)
    {
        json.WriteStartObject();
        json.WritePropertyName("point");
        Point(json, vertex.Point);
        FloatProperty(json, "tolerance", Band(zone));
        json.WriteEndObject();
    }

    private static void CheckRectangularBoundary(BrepRecord record, LoopRecord loop, FaceDomainRecord domain, bool sheet = true)
    {
        Coordinate2[] corners = [new(domain.UStart, domain.VStart), new(domain.UEnd, domain.VStart),
            new(domain.UEnd, domain.VEnd), new(domain.UStart, domain.VEnd)];
        var firstCorner = -1;
        for (var position = 0; position < loop.Trims.Length; position++)
        {
            var trim = loop.Trims[position];
            if (trim.Edge is not int edgeId || sheet && edgeId != position ||
                trim.ParameterCurve is not SplineCurve2dRecord { Degree: 1, Controls: [var a, var b], Knots.Length: 4 } uv)
                throw sheet ? UnsupportedSheet() : UnsupportedClosedPlanarBody();
            var edge = record.Edges[edgeId];
            if (edge.StartVertex is not int start || edge.EndVertex is not int end || start == end ||
                (sheet ? edge.Curve is not (SplineCurveRecord or HomogeneousSplineCurveRecord) : edge.Curve is not SegmentRecord) ||
                edge.CurveLabel is not null ||
                edge.IsRayTraversalReversed || edge.MassAttribute is not null ||
                trim.ParameterInterval is { } range && (range.Start != edge.Start || range.End != edge.End) ||
                uv.Knots[0] != edge.Start || uv.Knots[1] != edge.Start || uv.Knots[2] != edge.End || uv.Knots[3] != edge.End)
                throw sheet ? UnsupportedSheet() : UnsupportedClosedPlanarBody();

            var (from, to) = trim.IsReversed ? (b, a) : (a, b);
            if (position == 0)
                firstCorner = Array.IndexOf(corners, from);
            if (firstCorner < 0 || from != corners[(firstCorner + position) % 4] || to != corners[(firstCorner + position + 1) % 4])
                throw sheet ? UnsupportedSheet() : UnsupportedClosedPlanarBody();
        }
    }

    private static void WriteSheetOwnership(Utf8JsonWriter json)
    {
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
        json.WriteString("kind", "faces");
        json.WriteStartArray("faces");
        json.WriteStartObject();
        json.WriteNumber("face", 0);
        // The native sheet stores the single use on the support's natural side.
        json.WriteBoolean("forward", true);
        json.WriteEndObject();
        json.WriteEndArray();
        json.WriteStartArray("wires");
        json.WriteEndArray();
        json.WriteEndObject();
        json.WriteEndArray();
    }

    private static void WriteLoop(Utf8JsonWriter json, LoopRecord loop)
    {
        json.WriteStartArray("loops");
        WriteNativeLoopValue(json, loop);
        json.WriteEndArray();
    }

    private static void WriteNativeLoopValue(Utf8JsonWriter json, LoopRecord loop)
    {
        json.WriteStartObject();
        json.WriteString("kind", "edges");
        json.WriteStartArray("edges");
        for (var position = 0; position < loop.Trims.Length; position++)
        {
            var trim = loop.Trims[position];
            json.WriteStartObject();
            json.WriteNumber("edge", trim.Edge!.Value);
            json.WriteBoolean("forward", !trim.IsReversed);
            json.WriteStartObject("pcurve");
            if (trim.ParameterCurve is HomogeneousSplineCurve2dRecord rational)
            {
                json.WriteString("kind", "rational_spline");
                Numbers(json, "knots", rational.Knots.AsSpan());
                json.WriteStartArray("homogeneous");
                foreach (var control in rational.Controls)
                {
                    json.WriteStartArray();
                    Float(json, control.Numerator.X);
                    Float(json, control.Numerator.Y);
                    Float(json, control.Weight);
                    json.WriteEndArray();
                }
            }
            else
            {
                var uv = (SplineCurve2dRecord)trim.ParameterCurve;
                json.WriteString("kind", "spline");
                Numbers(json, "knots", uv.Knots.AsSpan());
                json.WriteStartArray("points");
                foreach (var point in uv.Controls)
                    Pair(json, point.X, point.Y);
            }
            json.WriteEndArray();
            json.WriteEndObject();
            json.WriteEndObject();
        }
        json.WriteEndArray();
        json.WriteEndObject();
    }

    private static void WriteScrew(Utf8JsonWriter json, ScrewSweepFaceDefinitionRecord sweep)
    {
        if (!sweep.Placement.IsDefaultOrEmpty || sweep.U.From != sweep.U.SourceFrom || sweep.U.To != sweep.U.SourceTo ||
            sweep.V.From != sweep.V.SourceFrom || sweep.V.To != sweep.V.SourceTo || !(sweep.FormDeviationBound <= 1000))
            throw new NotSupportedException("Native operational screw output requires identity chart maps and placement.");

        json.WriteStartObject();
        json.WriteString("kind", "sweep");
        json.WriteStartObject("definition");
        json.WritePropertyName("profile");
        WriteCurve(json, sweep.Profile);
        json.WriteStartObject("motion");
        json.WriteString("kind", "screw");
        json.WritePropertyName("origin");
        Point(json, sweep.Origin);
        json.WritePropertyName("axis");
        Point(json, sweep.Axis);
        FloatProperty(json, "pitch", sweep.Pitch);
        if (sweep.RadialDirection is { } direction)
        {
            json.WriteStartObject("law");
            json.WritePropertyName("direction");
            Point(json, direction);
            json.WriteStartArray("angles");
            foreach (var point in sweep.RadialOffsets)
                Float(json, point.Angle);
            json.WriteEndArray();
            json.WriteStartArray("offsets");
            foreach (var point in sweep.RadialOffsets)
                Float(json, point.Offset);
            json.WriteEndArray();
            json.WriteEndObject();
        }
        json.WriteEndObject();
        Numbers(json, "stations", sweep.Stations.AsSpan());
        json.WriteStartArray("half_angles");
        for (var i = 1; i < sweep.Stations.Length; i++)
        {
            var half = sweep.HalfAngles.IsDefaultOrEmpty ? .5 * (sweep.Stations[i] - sweep.Stations[i - 1]) : sweep.HalfAngles[i - 1];
            if (!(half > 0 && half <= Math.Tau / 16))
                throw new NotSupportedException("A screw half angle is outside the native record range.");
            Float(json, half);
        }
        json.WriteEndArray();
        json.WriteStartObject("map");
        json.WritePropertyName("a");
        Pair(json, 0, 0);
        json.WritePropertyName("b");
        Pair(json, 1, 1);
        json.WriteBoolean("swapped", !sweep.Swapped);
        json.WriteEndObject();
        FloatProperty(json, "bound", sweep.FormDeviationBound);
        json.WriteEndObject();
        json.WriteEndObject();
    }

    private static void WriteSurface(Utf8JsonWriter json, SplineSurfaceRecord form)
    {
        var rational = !form.Weights.IsDefaultOrEmpty;
        var countU = form.KnotsU.Length - form.DegreeU - 1;
        var countV = form.KnotsV.Length - form.DegreeV - 1;
        json.WriteStartObject();
        json.WriteString("kind", rational ? "rational_spline" : "spline");
        Numbers(json, "u_knots", form.KnotsU.AsSpan());
        Numbers(json, "v_knots", form.KnotsV.AsSpan());
        json.WriteStartArray(rational ? "homogeneous" : "points");
        for (var u = 0; u < countU; u++)
        {
            json.WriteStartArray();
            for (var v = 0; v < countV; v++)
            {
                var index = u * countV + v;
                SplineControl(json, form.Controls[index], rational ? form.Weights[index] : null);
            }
            json.WriteEndArray();
        }
        json.WriteEndArray();
        json.WriteEndObject();
    }

    private static void WriteCurve(Utf8JsonWriter json, CurveRecord curve)
    {
        json.WriteStartObject();
        switch (curve)
        {
            case SegmentRecord line:
                json.WriteString("kind", "line");
                json.WritePropertyName("start");
                Point(json, line.Start);
                json.WritePropertyName("end");
                Point(json, line.End);
                break;
            case PolylineRecord polyline:
                json.WriteString("kind", "polyline");
                json.WriteStartArray("points");
                foreach (var point in polyline.Points)
                    Point(json, point);
                json.WriteEndArray();
                break;
            case SurfaceIntersectionCurveRecord
                { FirstSurface: PlaneSurfaceRecord first, SecondSurface: PlaneSurfaceRecord second, Leader: PolylineRecord leader } trace:
                // solidcore-record/src/brep.rs::Curve::SurfaceIntersection preserves the support order and leader clock.
                json.WriteString("kind", "surface_intersection");
                json.WriteStartArray("surfaces");
                WritePlane(json, first);
                WritePlane(json, second);
                json.WriteEndArray();
                json.WritePropertyName("leader");
                WriteCurve(json, leader);
                FloatProperty(json, "tolerance", trace.Tolerance);
                break;
            case HomogeneousSplineCurveRecord homogeneous:
                json.WriteString("kind", "rational_spline");
                Numbers(json, "knots", homogeneous.Knots.AsSpan());
                json.WriteStartArray("homogeneous");
                foreach (var control in homogeneous.Controls)
                    Point(json, control.Numerator, control.Weight);
                json.WriteEndArray();
                break;
            case SplineCurveRecord spline:
                var rational = !spline.Weights.IsDefaultOrEmpty;
                json.WriteString("kind", rational ? "rational_spline" : "spline");
                Numbers(json, "knots", spline.Knots.AsSpan());
                json.WriteStartArray(rational ? "homogeneous" : "points");
                for (var i = 0; i < spline.Controls.Length; i++)
                    SplineControl(json, spline.Controls[i], rational ? spline.Weights[i] : null);
                json.WriteEndArray();
                break;
            default:
                throw new NotSupportedException("The curve is outside the native export scope.");
        }
        json.WriteEndObject();
    }

    private static void SplineControl(Utf8JsonWriter json, Coordinate3 point, double? weight)
    {
        if (weight is double w)
            Point(json, new(point.X * w, point.Y * w, point.Z * w), w);
        else
            Point(json, point);
    }

    private static void Point(Utf8JsonWriter json, Coordinate3 point, double? weight = null)
    {
        json.WriteStartArray();
        Float(json, point.X);
        Float(json, point.Y);
        Float(json, point.Z);
        if (weight is double w)
        {
            if (!(w >= 1e-12))
                throw new NotSupportedException("A spline weight is below the native record minimum.");
            Float(json, w);
        }
        json.WriteEndArray();
    }

    private static void Pair(Utf8JsonWriter json, double first, double second)
    {
        json.WriteStartArray();
        Float(json, first);
        Float(json, second);
        json.WriteEndArray();
    }

    private static void Numbers(Utf8JsonWriter json, string name, ReadOnlySpan<double> values)
    {
        json.WriteStartArray(name);
        foreach (var value in values)
            Float(json, value);
        json.WriteEndArray();
    }

    private static void FloatProperty(Utf8JsonWriter json, string name, double value)
    {
        json.WritePropertyName(name);
        Float(json, value);
    }

    private const double NativeScalarMaximum = 1e12;

    private static void Float(Utf8JsonWriter json, double value)
    {
        Span<byte> token = stackalloc byte[64];
        if (!(Math.Abs(value) <= NativeScalarMaximum) || !value.TryFormat(token, out var length, "R", CultureInfo.InvariantCulture))
            throw new NotSupportedException("A number exceeds the native B-rep range.");
        // A decimal marker preserves the float tag for whole numbers and signed zero.
        if (token[..length].IndexOfAny((byte)'.', (byte)'E', (byte)'e') < 0)
        {
            token[length++] = (byte)'.';
            token[length++] = (byte)'0';
        }
        json.WriteRawValue(token[..length], skipInputValidation: true);
    }

    private static double Band(double zone)
    {
        var band = 2 * zone;
        return band is > 0 and <= 1000 ? band :
            throw new NotSupportedException("A tolerance is outside the native intersection-band range.");
    }

    private static NotSupportedException UnsupportedSheet() =>
        new("Native output requires one rectangular spline sheet with four spline edges and matching UV intervals.");
}
