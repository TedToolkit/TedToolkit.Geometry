// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded annular-sector topology in solidcore primitive/primitive_creation/p1/primitives.rs.

using System.Buffers;
using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedAnnularSector(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (!HasAnnularSectorSize(record))
            throw UnsupportedAnnularSector();
        record = record.CreateCanonicalPart().Record;
        var plan = PrepareAnnularSector(record);
        var file = WriteCylindricalBoundaries(record, preserveBoundaries, plan, out var restored);
        _ = PrepareAnnularSector(restored);
        if (!HasSameCylindricalBoundaryIdentity(record, restored, plan))
            throw UnsupportedAnnularSector();
        return file;
    }

    private static SolidCoreNativeBrepFile WriteCylindricalBoundaries(BrepRecord record, bool preserveBoundaries,
        AnnularSectorPlan plan, out BrepRecord restored, bool preserveNativeLineBasis = false)
    {
        var buffer = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(buffer))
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
                var output = plan.Faces[index];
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
                    WritePlane(json, output.Plane!);
                json.WriteStartArray("domain");
                Pair(json, output.Domain.UStart, output.Domain.UEnd);
                Pair(json, output.Domain.VStart, output.Domain.VEnd);
                json.WriteEndArray();
                WriteLoop(json, output.Loop);
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var index = 0; index < record.Edges.Length; index++)
                WriteEdge(json, record.Edges[index], plan.EdgeZones[index], record.Edges[index].CurveLabel,
                    nativeLineBodyZone: preserveNativeLineBasis ? plan.BodyZone : 0);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var index = 0; index < record.Vertices.Length; index++)
                WriteVertex(json, record.Vertices[index], plan.VertexZones[index]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        using var payload = JsonDocument.Parse(buffer.WrittenMemory);
        var ordered = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(ordered))
            WritePointValueInNativeOrder(json, payload.RootElement);
        return ReadNativeOutput(ordered.WrittenMemory, out restored);
    }

    private static bool HasSameCylindricalBoundaryIdentity(BrepRecord record, BrepRecord restored, AnnularSectorPlan plan)
    {
        if (record.Faces.Length != restored.Faces.Length || record.Edges.Length != restored.Edges.Length)
            return false;
        for (var index = 0; index < record.Edges.Length; index++)
        {
            var source = record.Edges[index];
            var target = restored.Edges[index];
            if ((source.Start, source.End, source.StartVertex, source.EndVertex, source.CurveLabel) !=
                (target.Start, target.End, target.StartVertex, target.EndVertex, target.CurveLabel) ||
                !source.Uses!.Value.AsSpan().SequenceEqual(target.Uses!.Value.AsSpan()))
                return false;
        }
        for (var index = 0; index < record.Faces.Length; index++)
            if (record.Faces[index].SurfaceLabel != restored.Faces[index].SurfaceLabel ||
                plan.Faces[index].Domain != restored.Faces[index].ModeledDomain)
                return false;
        return true;
    }

    private sealed record AnnularSectorPlan(SectorFace[] Faces, double BodyZone, double[] EdgeZones, double[] VertexZones);
    private sealed record SectorFace(FaceDomainRecord Domain, LoopRecord Loop, PlanarSurfaceRecord? Plane = null);
    private sealed record SectorWall(SectorFace Face, int BottomRim, int TopRim, int StartLine, int EndLine, int Quarters, double Height);
    private sealed record SectorRationalNet(double[] Knots, double[] Weights, RoundedVector3d[] Points);

    private static bool HasAnnularSectorSize(BrepRecord record) =>
        record is { Faces.Length: 6, Loops.Length: 6, Edges.Length: 12, Vertices.Length: 8 } &&
        record.Shells is [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 6 }];

    private static AnnularSectorPlan PrepareAnnularSector(BrepRecord record)
    {
        if (!HasAnnularSectorSize(record) || record.Regions is not
            [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] },
            ] || material.IsReversed == exterior.IsReversed ||
            record.Shells[0].Faces.Any(side => !(side.IsReversed ^ material.IsReversed)) ||
            record.Faces.Any(face => face is not { Loops.Length: 1, FirstSideIsReversed: false, ProceduralBlend: null,
                ScrewSweep: null, NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null }) ||
            record.Loops.Any(loop => loop is not { Vertex: null, Trims.Length: 4 } ||
                loop.Trims.Any(trim => trim is not { Edge: not null, SingularVertex: null, ParameterInterval: null })) ||
            record.Edges.Any(edge => edge is not { StartVertex: int start, EndVertex: int end, Uses: [{ } a, { } b],
                MassAttribute: null, IsRayTraversalReversed: false } || start == end || a.Face == b.Face || a.IsUpper == b.IsUpper) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedAnnularSector();
        var walls = Enumerable.Range(0, record.Faces.Length)
            .Where(index => record.Faces[index].SurfaceLabel is CylinderSurfaceRecord)
            .OrderByDescending(index => ((CylinderSurfaceRecord)record.Faces[index].SurfaceLabel!).Radius).ToArray();
        if (walls is not [var outside, var inside] ||
            record.Faces[outside].SurfaceLabel is not CylinderSurfaceRecord outerLabel ||
            record.Faces[inside].SurfaceLabel is not CylinderSurfaceRecord innerLabel ||
            outerLabel.Frame != innerLabel.Frame)
            throw UnsupportedAnnularSector();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var reach = Math.Min(bodyZone / 128, 1e-9);
        var maxZone = Math.Max(bodyZone, Math.Max(edgeZones.Max(), vertexZones.Max()));
        var margin = ((Interval)maxZone).TightMultiply(4).High;
        var frame = ReadFrame(outerLabel.Frame);
        if (!(reach > 0 && innerLabel.Radius > margin &&
            ((Interval)outerLabel.Radius).TightSubtract(innerLabel.Radius).Low > margin) ||
            !HasNativeCylinderFrame(frame) || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            !body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full).IsValid ||
            body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            throw UnsupportedAnnularSector();
        var outer = ReadSectorWall(record, body, outside, outerLabel, frame, reach, transposed: false);
        var inner = ReadSectorWall(record, body, inside, innerLabel, frame, reach, transposed: true);
        if (outer.Quarters != inner.Quarters || outer.Height != inner.Height || !(outer.Height > margin))
            throw UnsupportedAnnularSector();

        var faces = new SectorFace[record.Faces.Length];
        faces[outside] = outer.Face;
        faces[inside] = inner.Face;
        var startRay = frame.XAxis;
        var endRay = outer.Quarters == 1 ? frame.YAxis : frame.XAxis.Scale(-1);
        var assigned = new HashSet<(bool Cap, int End)>();
        for (var index = 0; index < faces.Length; index++)
        {
            if (index == outside || index == inside)
                continue;
            var face = record.Faces[index];
            if (face.SurfaceLabel is not null)
                throw UnsupportedAnnularSector();
            var loop = record.Loops[face.Loops[0]];
            var edges = loop.Trims.Select(trim => trim.Edge!.Value).ToHashSet();
            var physical = body.GetFace(new(index));
            var height = outer.Height;
            if (edges.Contains(outer.BottomRim) && edges.Contains(inner.BottomRim) ||
                edges.Contains(outer.TopRim) && edges.Contains(inner.TopRim))
            {
                var lower = edges.Contains(outer.BottomRim);
                var station = lower ? 0 : height;
                var rims = lower ? (outer.BottomRim, inner.BottomRim) : (outer.TopRim, inner.TopRim);
                if (!assigned.Add((true, lower ? 0 : 1)))
                    throw UnsupportedAnnularSector();
                var plane = ReadCylinderCap(face, physical, frame, station, reach, out var domain);
                faces[index] = ReadSectorPlanarFace(record, body, loop, plane, domain,
                    lower ? frame.ZAxis.Scale(-1) : frame.ZAxis, [rims.Item1, rims.Item2],
                    [RadialRail(startRay, station), RadialRail(endRay, station)], reach);
            }
            else
            {
                var atStart = edges.Contains(outer.StartLine) && edges.Contains(inner.StartLine);
                if ((!atStart && !(edges.Contains(outer.EndLine) && edges.Contains(inner.EndLine))) ||
                    !assigned.Add((false, atStart ? 0 : 1)) ||
                    face is not { Plane: { } plane, ModeledDomain: { } domain, Surface: null })
                    throw UnsupportedAnnularSector();
                var direction = atStart ? startRay : endRay;
                var outward = atStart ? frame.YAxis.Scale(-1) : frame.ZAxis.Cross(endRay);
                // Each rectangle has two axial rails and two complete radial rails on its
                // positive ray. In a half turn these rays are opposite, and the original
                // proved inner radius exceeds the rail allowance, so the rectangles stay disjoint.
                faces[index] = ReadSectorPlanarFace(record, body, loop, plane, domain, outward, [],
                [
                    RadialRail(direction, 0), RadialRail(direction, height),
                    (Site(direction, innerLabel.Radius, 0), Site(direction, innerLabel.Radius, height)),
                    (Site(direction, outerLabel.Radius, 0), Site(direction, outerLabel.Radius, height)),
                ], reach);
            }
        }
        if (assigned.Count != 4)
            throw UnsupportedAnnularSector();
        return new(faces, bodyZone, edgeZones, vertexZones);

        (Point3d, Point3d) RadialRail(Vector3d direction, double station) =>
            (Site(direction, innerLabel.Radius, station), Site(direction, outerLabel.Radius, station));

        Point3d Site(Vector3d direction, double radius, double station) =>
            frame.Origin.Along(frame.ZAxis, station).Along(direction, radius);
    }

    private static SectorWall ReadSectorWall(BrepRecord record, Brep body, int index, CylinderSurfaceRecord label,
        Frame3d frame, double reach, bool transposed, double? nativeLineZone = null)
    {
        var face = record.Faces[index];
        if (face is not { Plane: null, Surface: not null })
            throw UnsupportedAnnularSector();
        var held = body.GetFace(new(index)).NurbsForm;
        var wall = transposed ? held.SwapUV() : held;
        var quarters = wall.ControlPointCountU == 3 ? 1 : 2;
        var angle = quarters * (Math.PI / 2);
        var turn = angle * label.Radius;
        var height = wall.DomainV.End;
        var chart = new FaceDomainRecord(0, 0, turn, height);
        var authoredChart = transposed ? SwapAnnularDomain(chart) : chart;
        if (!(height > 0 && double.IsFinite(height)) || wall is not { DegreeU: 2, DegreeV: 1, ControlPointCountV: 2 } ||
            wall.ControlPointCountU != quarters * 2 + 1 || wall.DomainU != (0, turn) || wall.DomainV.Start != 0 ||
            face.ModeledDomain is { } declared && declared != authoredChart ||
            !wall.KnotsV.SequenceEqual([0d, 0d, height, height]) ||
            !HasSectorArcKnots(wall.KnotsU, new(0, turn), quarters) ||
            !wall.LiesOnAnalyticSupport(new CylinderSurface3d(frame, label.Radius)))
            throw UnsupportedAnnularSector();
        var reference = new CircularArc3d(new Circle3d(frame, label.Radius), 0, angle).ToBSplineCurve()
            .Reparameterize(new(0, turn));
        var stock = BSplineSurface.CreateParameterizedExtrusion(reference, frame.ZAxis, new(0, height));
        var phaseAllowance = ((Interval)frame.Origin.MaximumMagnitude).TightAdd(label.Radius).TightAdd(height)
            .TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32))).High;
        if (!(phaseAllowance > 0 && phaseAllowance <= reach) || !wall.Weights.SequenceEqual(stock.Weights))
            throw UnsupportedAnnularSector();
        for (var point = 0; point < stock.ControlPoints.Length; point++)
            if (!WithinNativeCylinderReach(wall.ControlPoints[point], stock.ControlPoints[point], phaseAllowance))
                throw UnsupportedAnnularSector();

        var loop = record.Loops[face.Loops[0]];
        Coordinate2[] corners = [new(0, 0), new(turn, 0), new(turn, height), new(0, height)];
        var stride = transposed ? -1 : 1;
        var sideEdges = new int[4];
        var rotation = -1;
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        var (uSpeed, vSpeed, uWindow, vWindow) = AnnularWallDerivativeBounds(wall, frame.Origin);
        for (var position = 0; position < loop.Trims.Length; position++)
        {
            var trim = loop.Trims[position];
            var edgeIndex = trim.Edge!.Value;
            var edge = record.Edges[edgeIndex];
            var (a, b) = ReadCylinderLinearUv(trim.ParameterCurve, edge.Start, edge.End);
            var from = transposed ? new Coordinate2(a.Y, a.X) : a;
            var to = transposed ? new Coordinate2(b.Y, b.X) : b;
            if (position == 0)
                rotation = Array.FindIndex(corners, corner => Debit(trim.IsReversed ? to : from, corner) <= reach);
            if (rotation < 0)
                throw UnsupportedAnnularSector();
            var start = (rotation + 4 + stride * position) % 4;
            var end = (start + 4 + stride) % 4;
            var side = stride > 0 ? start : end;
            var expectedFrom = corners[trim.IsReversed ? end : start];
            var expectedTo = corners[trim.IsReversed ? start : end];
            var debit = Math.Max(Debit(from, expectedFrom), Debit(to, expectedTo));
            if (!(debit <= reach))
                throw UnsupportedAnnularSector();
            var space = body.GetEdge(new(edgeIndex)).Curve;
            var rim = side % 2 == 0;
            double gap;
            if (rim)
            {
                var center = frame.ToWorld(new Point3d(0, 0, expectedFrom.Y));
                var circle = new CircleRecord(Write(center), Write(frame.XAxis), Write(frame.YAxis), label.Radius);
                var rail = wall.CreateIsoCurveAtV(expectedFrom.Y);
                if (expectedFrom.X >= expectedTo.X || edge.CurveLabel is not null && edge.CurveLabel != circle ||
                    edge.CurveLabel is not null && HomogeneousBSplineCurve.ClassifyNativeConicForm(space,
                        ReadFrame(new(circle.Center, circle.XAxis, circle.YAxis)), label.Radius, label.Radius) !=
                        HomogeneousBSplineCurve.ConicFormAgreement.Matched)
                    throw UnsupportedAnnularSector();
                gap = SectorClockCover(ReadSectorNet(space, new(edge.Start, edge.End), quarters),
                    ReadSectorNet(rail, new(0, turn), quarters), center);
            }
            else
            {
                var rail = wall.CreateIsoCurveAtU(expectedFrom.X);
                if (!TryReadCylindricalBoundaryLine(edge, nativeLineZone, out _, out _) ||
                    !space.TryBoundCorrespondenceGap(new(edge.Start, edge.End), rail, new(0, height),
                    out gap, reverseSecond: expectedFrom.Y > expectedTo.Y))
                    throw UnsupportedAnnularSector();
            }
            if (!(((Interval)gap).TightAdd(debit).High <= reach))
                throw UnsupportedAnnularSector();
            sideEdges[side] = edgeIndex;
            trims.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [a, b], [edge.Start, edge.Start, edge.End, edge.End]) });
        }
        if (sideEdges.Distinct().Count() != sideEdges.Length)
            throw UnsupportedAnnularSector();
        return new(new(authoredChart, loop with { Trims = trims.MoveToImmutable() }),
            sideEdges[0], sideEdges[2], sideEdges[3], sideEdges[1], quarters, height);

        double Debit(Coordinate2 point, Coordinate2 expected)
        {
            var du = ((Interval)point.X).TightSubtract(expected.X).Magnitude;
            var dv = ((Interval)point.Y).TightSubtract(expected.Y).Magnitude;
            return du <= uWindow && dv <= vWindow
                ? ((Interval)du).TightMultiply(uSpeed).TightAdd(((Interval)dv).TightMultiply(vSpeed)).High
                : double.PositiveInfinity;
        }
    }

    private static SectorFace ReadSectorPlanarFace(BrepRecord record, Brep body, LoopRecord loop,
        PlanarSurfaceRecord planeRecord, FaceDomainRecord domain, Vector3d outward, ReadOnlySpan<int> rims,
        (Point3d From, Point3d To)[] rails, double reach, double? nativeLineZone = null)
    {
        var plane = SurfaceConverter.ReadPlane(planeRecord);
        var origin = new RoundedVector3d(plane.Origin);
        var uAxis = new RoundedVector3d(plane.AxisU);
        var vAxis = new RoundedVector3d(plane.AxisV);
        if (!HasNativeSquareAxes(plane) || !(uAxis.Cross(vAxis).Dot(new(outward)).Low > 0))
            throw UnsupportedAnnularSector();

        var matched = new bool[rails.Length];
        var rimCount = 0;
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(loop.Trims.Length);
        foreach (var trim in loop.Trims)
        {
            var index = trim.Edge!.Value;
            var edge = record.Edges[index];
            if (rims.Contains(index))
            {
                rimCount++;
                trims.Add(trim with { ParameterCurve = ReadCapArc(trim.ParameterCurve, body.GetEdge(new(index))) });
                continue;
            }

            if (!TryReadCylindricalBoundaryLine(edge, nativeLineZone, out var from, out var to))
                throw UnsupportedAnnularSector();
            var rail = Array.FindIndex(rails, expected =>
                WithinNativeCylinderReach(from, expected.From, reach) && WithinNativeCylinderReach(to, expected.To, reach) ||
                WithinNativeCylinderReach(from, expected.To, reach) && WithinNativeCylinderReach(to, expected.From, reach));
            if (rail < 0 || matched[rail] ||
                !WithinNativeCylinderReach(from, Read(record.Vertices[edge.StartVertex!.Value].Point), reach) ||
                !WithinNativeCylinderReach(to, Read(record.Vertices[edge.EndVertex!.Value].Point), reach))
                throw UnsupportedAnnularSector();
            matched[rail] = true;
            var (a, b) = ReadCylinderLinearUv(trim.ParameterCurve, edge.Start, edge.End);
            if (!(LineGap(a, from) <= reach && LineGap(b, to) <= reach))
                throw UnsupportedAnnularSector();
            trims.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [a, b], [edge.Start, edge.Start, edge.End, edge.End]) });
        }
        if (matched.Contains(false) || rimCount != rims.Length)
            throw UnsupportedAnnularSector();
        return new(domain, loop with { Trims = trims.MoveToImmutable() }, planeRecord);

        RoundedVector3d Lift(Interval u, Interval v) => origin + uAxis * u + vAxis * v;

        Interval ChartDebit(Interval u, Interval v) => uAxis.ScaledLength().TightMultiply(Outside(u, domain.UStart, domain.UEnd))
            .TightAdd(vAxis.ScaledLength().TightMultiply(Outside(v, domain.VStart, domain.VEnd)));

        double LineGap(Coordinate2 uv, Point3d point) =>
            (Lift(uv.X, uv.Y) - new RoundedVector3d(point)).ScaledLength().TightAdd(ChartDebit(uv.X, uv.Y)).High;

        HomogeneousSplineCurve2dRecord ReadCapArc(CurveRecord input, BrepEdge edge)
        {
            var uv = input switch
            {
                HomogeneousSplineCurve2dRecord { Degree: 2, Controls.Length: 3 or 5 } stored => stored,
                SplineCurveRecord { Degree: 2, Controls.Length: 3 or 5 } stored when stored.Weights.Length == stored.Controls.Length &&
                    stored.Controls.All(point => point.Z == 0) => new HomogeneousSplineCurve2dRecord(2,
                        [.. stored.Controls.Select((point, i) => new HomogeneousCoordinate2(
                            new(point.X * stored.Weights[i], point.Y * stored.Weights[i]), stored.Weights[i]))], stored.Knots),
                _ => throw UnsupportedAnnularSector(),
            };
            var quarters = (uv.Controls.Length - 1) / 2;
            if (!HasSectorArcKnots(uv.Knots.AsSpan(), edge.Interval, quarters))
                throw UnsupportedAnnularSector();
            var rim = ReadSectorNet(edge.Curve, edge.Interval, quarters);
            var points = new RoundedVector3d[uv.Controls.Length];
            var weights = new double[uv.Controls.Length];
            var debit = 0d;
            for (var index = 0; index < uv.Controls.Length; index++)
            {
                var point = uv.Controls[index];
                if (!(point.Weight > 0 && double.IsFinite(point.Weight)) ||
                    !double.IsFinite(point.Numerator.X) || !double.IsFinite(point.Numerator.Y))
                    throw UnsupportedAnnularSector();
                weights[index] = point.Weight;
                var u = ((Interval)point.Numerator.X).TightDivide(point.Weight);
                var v = ((Interval)point.Numerator.Y).TightDivide(point.Weight);
                if (input is SplineCurveRecord cartesian)
                {
                    // Include the actual input Cartesian controls and the native weighted encoding.
                    u = new(Math.Min(u.Low, cartesian.Controls[index].X), Math.Max(u.High, cartesian.Controls[index].X));
                    v = new(Math.Min(v.Low, cartesian.Controls[index].Y), Math.Max(v.High, cartesian.Controls[index].Y));
                }
                points[index] = Lift(u, v);
                debit = Math.Max(debit, ChartDebit(u, v).High);
            }
            var target = new SectorRationalNet(uv.Knots.ToArray(), weights, points);
            if (!(((Interval)SectorClockCover(rim, target, plane.Origin)).TightAdd(debit).High <= reach))
                throw UnsupportedAnnularSector();
            return uv;
        }

        static double Outside(Interval range, double low, double high) => Math.Max(0, Math.Max(
            ((Interval)low).TightSubtract(range.Low).High, ((Interval)range.High).TightSubtract(high).High));
    }

    private static SectorRationalNet ReadSectorNet(ICurve3d curve, ParameterInterval clock, int quarters)
    {
        var expected = 2 * quarters + 1;
        if (!clock.HasSameBounds(curve.DomainStart, curve.DomainEnd) || !(curve switch
            {
                BSplineCurve { Degree: 2 } spline => spline.ControlPoints.Length == expected && spline.Weights.Length == expected,
                HomogeneousBSplineCurve { Degree: 2 } spline => spline.ControlPoints.Length == expected,
                _ => false,
            }))
            throw UnsupportedAnnularSector();
        var knots = AnnularRimKnots(curve);
        if (!HasSectorArcKnots(knots, clock, quarters))
            throw UnsupportedAnnularSector();
        var points = new RoundedVector3d[expected];
        var weights = new double[expected];
        for (var index = 0; index < expected; index++)
        {
            (points[index], weights[index]) = ReadAnnularRimControl(curve, index);
            if (!(weights[index] > 0 && double.IsFinite(weights[index])) || !points[index].IsFinite)
                throw UnsupportedAnnularSector();
        }
        return new(knots.ToArray(), weights, points);
    }

    private static double SectorClockCover(SectorRationalNet first, SectorRationalNet second, Point3d center)
    {
        if (!first.Weights.AsSpan().SequenceEqual(second.Weights))
            return double.PositiveInfinity;
        var gap = 0d;
        for (var index = 0; index < first.Points.Length; index++)
            gap = Math.Max(gap, (first.Points[index] - second.Points[index]).ScaledLength().High);
        if (first.Knots.AsSpan().SequenceEqual(second.Knots) || first.Knots.Length == 6)
            return gap;

        // The two Bézier cells match under a piecewise-affine knot map. The real UV guide
        // is global affine. Its largest displacement from that map is at the shared knot.
        // The positive rational derivative is bounded by 2p times the weight ratio and diameter per span.
        var normalized = ((Interval)first.Knots[3]).TightDivide(first.Knots[^1]);
        var drift = normalized.TightMultiply(second.Knots[^1]).TightSubtract(second.Knots[3]).Magnitude;
        var localCenter = new RoundedVector3d(center);
        var radius = second.Points.Max(point => (point - localCenter).ScaledLength().High);
        var speed = ((Interval)radius).TightMultiply(8).TightMultiply(second.Weights.Max())
            .TightDivide(second.Weights.Min()).TightDivide(AnnularMinimumSpan(second.Knots));
        return ((Interval)gap).TightAdd(speed.TightMultiply(drift)).High;
    }

    private static bool HasSectorArcKnots(ReadOnlySpan<double> knots, ParameterInterval clock, int quarters)
    {
        var end = clock.Max;
        if (!(clock.Min == 0 && end > 0 && double.IsFinite(end)))
            return false;
        if (quarters == 1)
            return knots.SequenceEqual([0d, 0d, 0d, end, end, end]);
        return quarters == 2 && knots is [0, 0, 0, var m, var mm, var a, var b, var c] &&
            m == mm && m > 0 && m < end && a == end && b == end && c == end &&
            Math.BitIncrement(Math.Abs(Math.FusedMultiplyAdd(end, .5, -m))) <=
                ((Interval)end).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(4))).Low;
    }

    private static bool TryReadCylindricalBoundaryLine(EdgeRecord edge, double? nativeLineZone, out Point3d from, out Point3d to)
    {
        if (edge is { Curve: SegmentRecord line, CurveLabel: null, Start: 0, End: 1 })
        {
            from = Read(line.Start);
            to = Read(line.End);
            return true;
        }
        if (nativeLineZone is { } zone && edge is
            { Curve: SplineCurveRecord { Degree: 1, Controls: [var first, var last], Weights.IsDefaultOrEmpty: true },
                CurveLabel: null, NativeCarrier: { Kind: NativeEdgeCarrierKind.BareLine } native } &&
            native.TryRead(edge, out var basis) && basis is not null && NativeBareLineFits(edge, basis, zone))
        {
            from = Read(first);
            to = Read(last);
            return true;
        }
        from = to = default;
        return false;
    }

    private static NotSupportedException UnsupportedAnnularSector() =>
        new("Native annular sector output requires quarter- or half-turn coaxial walls, four planar closures, and certified authored boundary clocks.");
}
