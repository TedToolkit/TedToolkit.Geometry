// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the multi-loop cylinder and plane records in solidcore-record/src/brep.rs.

using System.Buffers;
using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedAnnularCylinder(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (!HasAnnularCylinderSize(record))
            throw UnsupportedAnnularCylinder();

        record = record.CreateCanonicalPart().Record;
        var plan = ReadAnnularCylinder(record);
        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", Band(plan.BodyZone));
            WriteClosedOwnership(json, record);
            json.WriteStartArray("faces");
            for (var index = 0; index < record.Faces.Length; index++)
            {
                var face = record.Faces[index];
                json.WriteStartObject();
                json.WritePropertyName("surface");
                if (face.SurfaceLabel is CylinderSurfaceRecord cylinder)
                {
                    json.WriteStartObject();
                    json.WriteString("kind", "cylinder");
                    WriteNativeFrame(json, cylinder.Frame);
                    FloatProperty(json, "radius", cylinder.Radius);
                    json.WriteEndObject();
                    json.WritePropertyName("nurbs");
                    WriteSurface(json, face.Surface!);
                }
                else
                    WritePlane(json, plan.CapPlanes[index]!);
                var domain = plan.Domains[index];
                json.WriteStartArray("domain");
                Pair(json, domain.UStart, domain.UEnd);
                Pair(json, domain.VStart, domain.VEnd);
                json.WriteEndArray();
                json.WriteStartArray("loops");
                foreach (var loop in plan.FaceLoops[index])
                    WriteNativeLoopValue(json, loop);
                json.WriteEndArray();
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var index = 0; index < record.Edges.Length; index++)
                WriteEdge(json, record.Edges[index], plan.EdgeZones[index], record.Edges[index].CurveLabel, nativeLineBodyZone: plan.BodyZone);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var index = 0; index < record.Vertices.Length; index++)
                WriteVertex(json, record.Vertices[index], plan.VertexZones[index]);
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
        _ = ReadAnnularCylinder(restored);
        for (var index = 0; index < record.Faces.Length; index++)
            if (record.Faces[index].SurfaceLabel != restored.Faces[index].SurfaceLabel ||
                plan.Domains[index] != restored.Faces[index].ModeledDomain)
                throw UnsupportedAnnularCylinder();
        for (var index = 0; index < record.Edges.Length; index++)
        {
            var before = record.Edges[index];
            var after = restored.Edges[index];
            if (before.Start != after.Start || before.End != after.End || before.StartVertex != after.StartVertex ||
                before.EndVertex != after.EndVertex || before.CurveLabel != after.CurveLabel ||
                !before.Uses!.Value.AsSpan().SequenceEqual(after.Uses!.Value.AsSpan()))
                throw UnsupportedAnnularCylinder();
        }
        return file;
    }

    private sealed record AnnularCylinderPlan(FaceDomainRecord[] Domains, PlanarSurfaceRecord?[] CapPlanes,
        LoopRecord[][] FaceLoops, double BodyZone, double[] EdgeZones, double[] VertexZones);

    private readonly record struct AnnularWall(int LowerRim, int UpperRim, double Height, double Reach,
        FaceDomainRecord Chart, LoopRecord Loop);

    private static bool HasAnnularCylinderSize(BrepRecord record) =>
        record is { Faces.Length: 4, Loops.Length: 6, Edges.Length: 6, Vertices.Length: 4 } &&
        record.Shells is [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 4 }];

    private static AnnularCylinderPlan ReadAnnularCylinder(BrepRecord record)
    {
        if (!HasAnnularCylinderSize(record) || record.Regions is not
            [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] }
            ] || exterior.IsReversed == material.IsReversed ||
            record.Shells[0].Faces.Any(side => !(side.IsReversed ^ material.IsReversed)) ||
            record.Faces.Any(face => face is not { FirstSideIsReversed: false, ProceduralBlend: null, ScrewSweep: null,
                NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null } || face.Loops.Length is not (1 or 2)) ||
            record.Loops.Any(loop => loop.Vertex is not null || loop.Trims.Any(trim => trim.Edge is null ||
                trim.SingularVertex is not null || trim.ParameterInterval is not null)) ||
            record.Edges.Any(edge => edge is not { IsRayTraversalReversed: false, MassAttribute: null,
                StartVertex: not null, EndVertex: not null, Uses: [{ } a, { } b] } || a.IsUpper == b.IsUpper) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedAnnularCylinder();

        var walls = Enumerable.Range(0, record.Faces.Length).Where(index =>
            record.Faces[index].SurfaceLabel is CylinderSurfaceRecord)
            .OrderByDescending(index => ((CylinderSurfaceRecord)record.Faces[index].SurfaceLabel!).Radius).ToArray();
        if (walls is not [var outside, var inside] ||
            record.Faces[outside].SurfaceLabel is not CylinderSurfaceRecord outsideCylinder ||
            record.Faces[inside].SurfaceLabel is not CylinderSurfaceRecord insideCylinder ||
            outsideCylinder.Frame != insideCylinder.Frame)
            throw UnsupportedAnnularCylinder();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadAnnularZones(record, body.Tolerance);
        var frame = ReadFrame(outsideCylinder.Frame);
        if (!HasNativeCylinderFrame(frame) || !body.IsManifoldSolid ||
            !body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full).IsValid ||
            body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            throw UnsupportedAnnularCylinder();

        var outer = ReadAnnularWall(record, body, outside, outsideCylinder, frame, bodyZone, transposed: false);
        var inner = ReadAnnularWall(record, body, inside, insideCylinder, frame, bodyZone, transposed: true);
        var zone = Math.Max(bodyZone, Math.Max(edgeZones.Max(), vertexZones.Max()));
        var margin = ((RoundedInterval)zone).TightMultiply(4).High;
        if (!(insideCylinder.Radius > margin && outer.Height > margin && inner.Height == outer.Height &&
            ((RoundedInterval)outsideCylinder.Radius).TightSubtract(insideCylinder.Radius).Low > margin))
            throw UnsupportedAnnularCylinder();

        var domains = new FaceDomainRecord[record.Faces.Length];
        var planes = new PlanarSurfaceRecord?[record.Faces.Length];
        var loops = new LoopRecord[record.Faces.Length][];
        domains[outside] = outer.Chart;
        domains[inside] = inner.Chart;
        loops[outside] = [outer.Loop];
        loops[inside] = [inner.Loop];
        var stations = new HashSet<int>();
        var reach = Math.Min(outer.Reach, inner.Reach);
        for (var index = 0; index < record.Faces.Length; index++)
        {
            if (index == outside || index == inside)
                continue;
            var face = record.Faces[index];
            if (face.SurfaceLabel is not null || face.Loops is not [var outerId, var innerId] ||
                record.Loops[outerId].Trims is not [{ Edge: int outerRim } outerTrim] ||
                record.Loops[innerId].Trims is not [{ Edge: int innerRim } innerTrim])
                throw UnsupportedAnnularCylinder();
            var lower = outerRim == outer.LowerRim && innerRim == inner.LowerRim;
            if (!lower && (outerRim != outer.UpperRim || innerRim != inner.UpperRim) ||
                !stations.Add(lower ? 0 : 1) || outerTrim.IsReversed != lower || innerTrim.IsReversed == lower)
                throw UnsupportedAnnularCylinder();

            var station = lower ? 0 : outer.Height;
            var planeRecord = ReadCylinderCap(face, body.GetFace(new(index)), frame, station, reach, out domains[index]);
            var plane = SurfaceConverter.ReadPlane(planeRecord);
            var normalSign = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV)).Dot(new(frame.ZAxis));
            if (!(lower ? normalSign.High < 0 : normalSign.Low > 0))
                throw UnsupportedAnnularCylinder();
            planes[index] = planeRecord;
            loops[index] =
            [
                record.Loops[outerId] with { Trims = [ReadAnnularCapRim(body, outerTrim, plane, domains[index], frame, station, reach)] },
                record.Loops[innerId] with { Trims = [ReadAnnularCapRim(body, innerTrim, plane, domains[index], frame, station, reach)] },
            ];
        }
        return new(domains, planes, loops, bodyZone, edgeZones, vertexZones);
    }

    private static (double Body, double[] Edges, double[] Vertices) ReadAnnularZones(BrepRecord record, double tolerance)
    {
        var (body, edges, vertices) = ReadClosedZones(record, tolerance);
        // The common single-loop helper has already covered each outer face loop.
        foreach (var face in record.Faces)
            foreach (var loop in face.Loops.AsSpan()[1..])
                foreach (var trim in record.Loops[loop].Trims)
                {
                    var index = trim.Edge!.Value;
                    var edge = record.Edges[index];
                    edges[index] = Math.Max(edges[index], face.Tolerance);
                    vertices[edge.StartVertex!.Value] = Math.Max(vertices[edge.StartVertex.Value], face.Tolerance);
                    vertices[edge.EndVertex!.Value] = Math.Max(vertices[edge.EndVertex.Value], face.Tolerance);
                }
        return (tolerance > 0 ? body : Math.Min(edges.Min(), vertices.Min()), edges, vertices);
    }

    private static AnnularWall ReadAnnularWall(BrepRecord record, Brep body, int faceIndex, CylinderSurfaceRecord label,
        Frame3d frame, double bodyZone, bool transposed)
    {
        var face = record.Faces[faceIndex];
        if (face is not { Plane: null, Surface: not null, Loops: [var loopIndex] } ||
            record.Loops[loopIndex].Trims.Length != 4)
            throw UnsupportedAnnularCylinder();
        var held = body.GetFace(new(faceIndex)).NurbsForm;
        var wall = transposed ? held.SwapUV() : held;
        var chart = ReadNativeCylinderChart(wall, label, frame,
            face.ModeledDomain is { } domain && transposed ? SwapAnnularDomain(domain) : face.ModeledDomain,
            bodyZone, out var reach, useFusedQuarterResidual: true);
        var loop = record.Loops[loopIndex];
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        Coordinate2[] corners = [new(0, 0), new(chart.UEnd, 0), new(chart.UEnd, chart.VEnd), new(0, chart.VEnd)];
        var stride = transposed ? -1 : 1;
        var rotation = -1;
        var sideEdges = new int[4];
        var (uSpeed, vSpeed, uWindow, vWindow) = AnnularWallDerivativeBounds(wall, frame.Origin);
        for (var position = 0; position < loop.Trims.Length; position++)
        {
            var trim = loop.Trims[position];
            var edgeIndex = trim.Edge!.Value;
            var edge = record.Edges[edgeIndex];
            var (rawFrom, rawTo) = ReadCylinderLinearUv(trim.ParameterCurve, edge.Start, edge.End);
            var from = transposed ? new Coordinate2(rawFrom.Y, rawFrom.X) : rawFrom;
            var to = transposed ? new Coordinate2(rawTo.Y, rawTo.X) : rawTo;
            var beginning = trim.IsReversed ? to : from;
            if (position == 0)
                rotation = Array.FindIndex(corners, corner => AnnularUvDebit(beginning, corner) <= reach);
            if (rotation < 0)
                throw UnsupportedAnnularCylinder();
            var a = (rotation + 4 + stride * position) % 4;
            var b = (a + 4 + stride) % 4;
            var side = stride > 0 ? a : b;
            var expectedFrom = corners[trim.IsReversed ? b : a];
            var expectedTo = corners[trim.IsReversed ? a : b];
            var debit = Math.Max(AnnularUvDebit(from, expectedFrom), AnnularUvDebit(to, expectedTo));
            if (!(debit <= reach))
                throw UnsupportedAnnularCylinder();
            sideEdges[side] = edgeIndex;

            var range = new ParameterInterval(edge.Start, edge.End);
            var curve = body.GetEdge(new(edgeIndex)).Curve;
            var rim = side % 2 == 0;
            var carrier = rim ? wall.CreateIsoCurveAtV(expectedFrom.Y) : wall.CreateIsoCurveAtU(expectedFrom.X);
            var carrierRange = new ParameterInterval(carrier.DomainStart, carrier.DomainEnd);
            var reverse = rim ? expectedFrom.X > expectedTo.X : expectedFrom.Y > expectedTo.Y;
            double gap;
            if (rim)
            {
                var center = frame.ToWorld(new Point3d(0, 0, expectedFrom.Y));
                var expectedCircle = new CircleRecord(Write(center), Write(frame.XAxis), Write(frame.YAxis), label.Radius);
                if (reverse || range != carrierRange || edge.StartVertex != edge.EndVertex ||
                    edge.CurveLabel != expectedCircle || !HasAnnularRimClock(curve, chart.UEnd) ||
                    HomogeneousBSplineCurve.ClassifyNativeConicForm(curve, ReadFrame(new(
                        expectedCircle.Center, expectedCircle.XAxis, expectedCircle.YAxis)), label.Radius, label.Radius) !=
                    HomogeneousBSplineCurve.ConicFormAgreement.Matched)
                    throw UnsupportedAnnularCylinder();
                if (!TryBoundAnnularWallRim(curve, carrier, out gap) &&
                    !curve.TryBoundCorrespondenceGap(range, carrier, carrierRange, out gap))
                    throw UnsupportedAnnularCylinder();
            }
            else if (edge.StartVertex == edge.EndVertex || edge.CurveLabel is not null || !HasWritableSeamClock(edge, curve) ||
                !curve.TryBoundCorrespondenceGap(range, carrier, carrierRange, out gap, reverseSecond: reverse))
                throw UnsupportedAnnularCylinder();

            if (!(((RoundedInterval)gap).TightAdd(debit).High <= reach))
                throw UnsupportedAnnularCylinder();
            // Keep both the unreversed pcurve and its actual edge clock, including near-corner native roundoff.
            trims.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [rawFrom, rawTo],
                [edge.Start, edge.Start, edge.End, edge.End]) });
        }
        if (sideEdges[1] != sideEdges[3] || sideEdges[0] == sideEdges[2] ||
            sideEdges[0] == sideEdges[1] || sideEdges[2] == sideEdges[1])
            throw UnsupportedAnnularCylinder();
        return new(sideEdges[0], sideEdges[2], chart.VEnd, reach,
            transposed ? SwapAnnularDomain(chart) : chart, loop with { Trims = trims.MoveToImmutable() });

        double AnnularUvDebit(Coordinate2 point, Coordinate2 expected)
        {
            var du = ((RoundedInterval)point.X).TightSubtract(expected.X).Magnitude;
            var dv = ((RoundedInterval)point.Y).TightSubtract(expected.Y).Magnitude;
            return du <= uWindow && dv <= vWindow
                ? ((RoundedInterval)du).TightMultiply(uSpeed).TightAdd(((RoundedInterval)dv).TightMultiply(vSpeed)).High
                : double.PositiveInfinity;
        }
    }

    private static bool HasWritableSeamClock(EdgeRecord edge, ICurve3d curve) => edge.Curve switch
    {
        SegmentRecord => edge.Start == 0 && edge.End == 1,
        _ => curve is BSplineCurve spline && spline.Degree == 1 && spline.ControlPoints.Length == 2 && spline.Weights.IsEmpty,
    };

    private static bool HasAnnularRimClock(ICurve3d curve, double turn) => curve switch
    {
        BSplineCurve { Degree: 2 } spline when spline.ControlPoints.Length == 9 && spline.Weights.Length == 9 =>
            HasNativeCylinderQuarterClock(spline.Knots, turn, useFusedQuarterResidual: true),
        HomogeneousBSplineCurve { Degree: 2 } spline when spline.ControlPoints.Length == 9 =>
            HasNativeCylinderQuarterClock(spline.Knots, turn, useFusedQuarterResidual: true),
        _ => false,
    };

    private static ReadOnlySpan<double> AnnularRimKnots(ICurve3d curve) => curve switch
    {
        BSplineCurve spline => spline.Knots,
        HomogeneousBSplineCurve spline => spline.Knots,
        _ => throw UnsupportedAnnularCylinder(),
    };

    private static (RoundedVector3d Point, double Weight) ReadAnnularRimControl(ICurve3d curve, int index)
    {
        if (curve is BSplineCurve spline)
            return (new(spline.ControlPoints[index]), spline.Weights[index]);
        var control = ((HomogeneousBSplineCurve)curve).ControlPoints[index];
        return (new RoundedVector3d(control.Numerator) / (RoundedInterval)control.Weight, control.Weight);
    }

    private static bool TryBoundAnnularWallRim(ICurve3d rim, BSplineCurve boundary, out double bound)
    {
        bound = 0;
        if (!AnnularRimKnots(rim).SequenceEqual(boundary.Knots) || boundary.Weights.Length != 9)
            return false;
        // Clamping the axial station selects a full wall control row. The identical knots and
        // positive weights then bound the actual same-parameter gap by the control differences.
        for (var index = 0; index < boundary.Weights.Length; index++)
        {
            var (point, weight) = ReadAnnularRimControl(rim, index);
            if (!(weight > 0 && double.IsFinite(weight)) || weight != boundary.Weights[index])
                return false;
            bound = Math.Max(bound, (point - new RoundedVector3d(boundary.ControlPoints[index])).ScaledLength().High);
        }
        return double.IsFinite(bound);
    }

    private static FaceDomainRecord SwapAnnularDomain(FaceDomainRecord chart) =>
        new(chart.VStart, chart.UStart, chart.VEnd, chart.UEnd);

    private static (double USpeed, double VSpeed, double UWindow, double VWindow) AnnularWallDerivativeBounds(
        BSplineSurface wall, Point3d origin)
    {
        foreach (var weight in wall.Weights)
            if (!(weight is >= .5 and <= 1))
                throw UnsupportedAnnularCylinder();
        var center = new RoundedVector3d(origin);
        var radius = 0d;
        foreach (var control in wall.ControlPoints)
            radius = Math.Max(radius, (new RoundedVector3d(control) - center).ScaledLength().High);
        var minimumU = AnnularMinimumSpan(wall.KnotsU);
        var minimumV = AnnularMinimumSpan(wall.KnotsV);
        // Each normalized continuation stays within 1e-12 of a clamped Bézier cell. The sum of
        // absolute Bernstein basis values is <1.001 and the weight stays >.49. The quotient
        // rule bounds each normalized partial by 32 times the centered control radius.
        var derivative = ((RoundedInterval)radius).TightMultiply(32);
        return (derivative.TightDivide(minimumU).High, derivative.TightDivide(minimumV).High,
            ((RoundedInterval)minimumU).TightMultiply(1e-12).Low, ((RoundedInterval)minimumV).TightMultiply(1e-12).Low);
    }

    private static TrimRecord ReadAnnularCapRim(Brep body, TrimRecord trim, PlanarSurface3d plane,
        FaceDomainRecord domain, Frame3d frame, double station, double reach)
    {
        var edge = body.GetEdge(new(trim.Edge!.Value));
        var uv = ReadCylinderCapTrim(trim.ParameterCurve, edge.Interval.Max, useFusedQuarterResidual: true);
        var rim = edge.Curve;
        if (!HasAnnularRimClock(rim, edge.Interval.Max))
            throw UnsupportedAnnularCylinder();
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var center = new RoundedVector3d(frame.ToWorld(new Point3d(0, 0, station)));
        var radius = 0d;
        var capGap = 0d;
        var outsideU = 0d;
        var outsideV = 0d;
        var smallestWeight = double.PositiveInfinity;
        var greatestWeight = 0d;
        for (var index = 0; index < uv.Controls.Length; index++)
        {
            var point = uv.Controls[index];
            var (rimPoint, rimWeight) = ReadAnnularRimControl(rim, index);
            if (point.Weight != rimWeight)
                throw UnsupportedAnnularCylinder();
            smallestWeight = Math.Min(smallestWeight, point.Weight);
            greatestWeight = Math.Max(greatestWeight, point.Weight);
            RoundedInterval weight = point.Weight;
            var u = ((RoundedInterval)point.Numerator.X).TightDivide(weight);
            var v = ((RoundedInterval)point.Numerator.Y).TightDivide(weight);
            var lifted = origin + axisU * u + axisV * v;
            radius = Math.Max(radius, (lifted - center).ScaledLength().High);
            capGap = Math.Max(capGap, (lifted - rimPoint).ScaledLength().High);
            outsideU = Math.Max(outsideU, Outside(u, domain.UStart, domain.UEnd));
            outsideV = Math.Max(outsideV, Outside(v, domain.VStart, domain.VEnd));
        }
        var clockGap = 0d;
        var rimKnots = AnnularRimKnots(rim);
        for (var index = 0; index < rimKnots.Length; index++)
            clockGap = Math.Max(clockGap, ((RoundedInterval)rimKnots[index]).TightSubtract(uv.Knots[index]).Magnitude);
        // Corresponding quadratic Bézier cells have the same positive basis after an affine map
        // of each knot interval. That map moves the parameter by at most its worst knot difference.
        // The rational derivative has norm bounded by 2p * (maxWeight / minWeight) * diameter / span.
        var speed = ((RoundedInterval)radius).TightMultiply(8).TightMultiply(greatestWeight)
            .TightDivide(smallestWeight).TightDivide(AnnularMinimumSpan(uv.Knots.AsSpan()));
        if (!(((RoundedInterval)capGap).TightAdd(speed.TightMultiply(clockGap))
            .TightAdd(axisU.ScaledLength().TightMultiply(outsideU))
            .TightAdd(axisV.ScaledLength().TightMultiply(outsideV)).High <= reach))
            throw UnsupportedAnnularCylinder();
        return trim with { ParameterCurve = uv };

        static double Outside(RoundedInterval coordinate, double low, double high) => Math.Max(
            ((RoundedInterval)low).TightSubtract(coordinate.Low).High,
            ((RoundedInterval)coordinate.High).TightSubtract(high).High);
    }

    private static double AnnularMinimumSpan(ReadOnlySpan<double> knots)
    {
        var minimum = double.PositiveInfinity;
        for (var index = 1; index < knots.Length; index++)
            if (knots[index] > knots[index - 1])
                minimum = Math.Min(minimum, ((RoundedInterval)knots[index]).TightSubtract(knots[index - 1]).Low);
        if (!(minimum > 0 && double.IsFinite(minimum)))
            throw UnsupportedAnnularCylinder();
        return minimum;
    }

    private static NotSupportedException UnsupportedAnnularCylinder() =>
        new("Native hollow-cylinder output requires two coaxial complete walls, two straight seams and two planar annular caps.");
}
