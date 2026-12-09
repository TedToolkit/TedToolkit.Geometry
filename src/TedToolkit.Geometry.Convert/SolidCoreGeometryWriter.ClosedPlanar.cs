// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts closed shell orientation and region ownership in solidcore-convert/src/brep/record.rs.

using System.Buffers;
using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedPlanarBody(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var separated = HasSeparatedPlanarOwnership(record);
        var hasVoid = !separated && record.Regions.Length == 3;
        var shellCount = hasVoid || separated ? 2 : 1;
        var triangular = !hasVoid && !separated && HasClosedTrianglePrismSize(record);
        var pyramidal = !hasVoid && !separated && HasClosedSquarePyramidSize(record);
        var straightCell = triangular || pyramidal;
        if (!straightCell && (!HasClosedPlanarSize(record, shellCount) ||
            record.Shells.Any(shell => shell is not { Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 6 })) ||
            !separated && !HasClosedPlanarOwnership(record, hasVoid) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedClosedPlanarBody();
        // Native shell uses carry boundary orientation. The plane record has no independent primary face side.
        if (triangular && record.Faces.Any(face => face.FirstSideIsReversed))
            throw new NotSupportedException("Native triangular prism output requires natural primary face sides.");
        if (pyramidal && record.Faces.Any(face => face.FirstSideIsReversed))
            throw new NotSupportedException("Native square pyramid output requires natural primary face sides.");

        foreach (var face in record.Faces)
        {
            if (face.Plane is not (PlaneSurfaceRecord or PlaneThroughPointsRecord) || face.ModeledDomain is null ||
                face.Loops is not [var loop] || record.Loops[loop].Vertex is not null ||
                (straightCell ? record.Loops[loop].Trims.Length is not (3 or 4) : record.Loops[loop].Trims.Length != 4) ||
                face.Surface is not null || face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
                face.ScrewSweep is not null || face.NativeScrewSweepProvenance is not null || face.Draft is not null ||
                face.MassAttribute is not null)
                throw UnsupportedClosedPlanarBody();
        }

        record = CanonicalizeClosedPlanar(MaterializeClosedLineDirections(record), hasVoid);
        var sameSize = triangular ? HasClosedTrianglePrismSize(record) : pyramidal ? HasClosedSquarePyramidSize(record) :
            HasClosedPlanarSize(record, shellCount);
        if (!sameSize ||
            record.Edges.Any(edge => edge.Uses is not [{ LoopIndex: 0 }, { LoopIndex: 0 }]))
            throw UnsupportedClosedPlanarBody();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        for (var index = 0; index < record.Faces.Length; index++)
            if (body.GetFace(new(index)).Plane is not { } plane || !HasNativeSquareAxes(plane))
                throw new NotSupportedException("Native closed planar output requires orthogonal plane axes.");

        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var bodyBand = Band(bodyZone);
        if (triangular)
            CheckClosedTrianglePrism(record, body, bodyZone, edgeZones);
        if (pyramidal)
            CheckClosedSquarePyramid(record, body, bodyZone, edgeZones);
        if (hasVoid || separated)
        {
            foreach (var face in record.Faces)
                CheckRectangularBoundary(record, record.Loops[face.Loops[0]], face.ModeledDomain!.Value, sheet: false);
            var zone = Math.Max(bodyZone, Math.Max(edgeZones.Max(), vertexZones.Max()));
            if (hasVoid && !HasStrictlyNestedPlanarVoid(record, body, zone))
                throw new NotSupportedException("Native planar output requires a strictly enclosed rectangular void.");
            if (separated && !HasStrictlySeparatedPlanarCells(record, body, zone))
                throw new NotSupportedException("Native planar compound output requires two outward rectangular solids with strictly separated bounds.");
        }
        if (!body.IsManifoldSolid || !body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new ArgumentException("The planar solid does not pass full B-rep validation.", nameof(record));

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", bodyBand);
            WriteClosedOwnership(json, record, separated);

            json.WriteStartArray("faces");
            foreach (var face in record.Faces)
            {
                var domain = face.ModeledDomain!.Value;
                var loop = record.Loops[face.Loops[0]];
                if (!hasVoid && !separated && !straightCell)
                    CheckRectangularBoundary(record, loop, domain, sheet: false);
                json.WriteStartObject();
                json.WritePropertyName("surface");
                WritePlane(json, face.Plane!);
                json.WriteStartArray("domain");
                Pair(json, domain.UStart, domain.UEnd);
                Pair(json, domain.VStart, domain.VEnd);
                json.WriteEndArray();
                WriteLoop(json, loop);
                json.WriteEndObject();
            }
            json.WriteEndArray();

            json.WriteStartArray("edges");
            for (var i = 0; i < record.Edges.Length; i++)
                WriteEdge(json, record.Edges[i], edgeZones[i]);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var i = 0; i < record.Vertices.Length; i++)
                WriteVertex(json, record.Vertices[i], vertexZones[i]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        var output = bytes.WrittenMemory;
        if (hasVoid || separated || straightCell)
        {
            // The native binary encoder sorts every object while retaining the number kinds.
            using var payload = JsonDocument.Parse(output);
            var orderedBytes = new ArrayBufferWriter<byte>();
            using (var ordered = new Utf8JsonWriter(orderedBytes))
                WritePointValueInNativeOrder(ordered, payload.RootElement);
            output = orderedBytes.WrittenMemory;
        }

        var file = ReadNativeOutput(output, out var restored);
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        if (!rebuilt.IsManifoldSolid || !rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new NotSupportedException("The native planar solid does not pass full B-rep validation.");
        if (straightCell)
        {
            var (restoredBodyZone, restoredEdgeZones, _) = ReadClosedZones(restored, rebuilt.Tolerance);
            if (triangular)
                CheckClosedTrianglePrism(restored, rebuilt, restoredBodyZone, restoredEdgeZones);
            else
                CheckClosedSquarePyramid(restored, rebuilt, restoredBodyZone, restoredEdgeZones);
        }
        return file;
    }

    private static bool HasClosedPlanarSize(BrepRecord record, int shells) =>
        record.Shells.Length == shells && record.Faces.Length == 6 * shells && record.Loops.Length == 6 * shells &&
        record.Edges.Length == 12 * shells && record.Vertices.Length == 8 * shells;

    internal static bool HasSeparatedPlanarOwnership(BrepRecord record)
    {
        if (record.Regions is not
            [
                { IsExterior: true, IsVoid: false, Shells: [var aExterior, var bExterior] },
                { IsExterior: false, IsVoid: false, Shells: [var aMaterial] },
                { IsExterior: false, IsVoid: false, Shells: [var bMaterial] },
            ] || aExterior.Shell == bExterior.Shell)
            return false;

        if (aExterior.Shell != aMaterial.Shell)
            (aExterior, bExterior) = (bExterior, aExterior);
        return aExterior.Shell == aMaterial.Shell && bExterior.Shell == bMaterial.Shell &&
            aExterior.IsReversed != aMaterial.IsReversed && bExterior.IsReversed != bMaterial.IsReversed;
    }

    private static bool HasClosedPlanarOwnership(BrepRecord record, bool hasVoid)
    {
        if (!hasVoid)
            return record.Regions is
                [
                    { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                    { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] },
                ] && exterior.IsReversed != material.IsReversed;

        return record.Regions is
            [
                { IsExterior: true, IsVoid: false, Shells: [var outerExterior] },
                { IsExterior: false, IsVoid: false, Shells: [var outerMaterial, var innerMaterial] },
                { IsExterior: false, IsVoid: true, Shells: [var innerVoid] },
            ] &&
            outerExterior.Shell == outerMaterial.Shell && innerMaterial.Shell == innerVoid.Shell &&
            outerMaterial.Shell != innerMaterial.Shell && outerExterior.IsReversed != outerMaterial.IsReversed &&
            innerMaterial.IsReversed != innerVoid.IsReversed;
    }

    private static BrepRecord CanonicalizeClosedPlanar(BrepRecord record, bool hasVoid)
    {
        if (!hasVoid)
            return record.CreateCanonicalPart().Record;

        // The first managed use of the cavity shell is its material side. The native walk
        // orders edges from the opposite side, even though it stores the same physical faces.
        var canonical = FlipInnerShellWalk(record).CreateCanonicalPart().Record;
        return FlipInnerShellWalk(canonical);

        static BrepRecord FlipInnerShellWalk(BrepRecord source)
        {
            var index = source.Regions[1].Shells[1].Shell;
            var shell = source.Shells[index];
            var turned = shell with { Faces = [.. shell.Faces.Select(face => face with { IsReversed = !face.IsReversed })] };
            return source with { Shells = source.Shells.SetItem(index, turned) };
        }
    }

    private static bool HasStrictlyNestedPlanarVoid(BrepRecord record, Brep body, double zone)
    {
        var outerUse = record.Regions[1].Shells[0];
        var voidUse = record.Regions[2].Shells[0];
        var outer = ReadIsolatedClosedPlanarCell(record, outerUse);
        var inner = ReadIsolatedClosedPlanarCell(record, voidUse);
        if (outer is null || inner is null)
            return false;

        // Enclose the actual affine rectangles, including their authored charts. A strict
        // signed margin on all corners separates each entire inner face from every outer wall.
        var corners = ReadClosedPlanarCorners(record, body, voidUse);
        var clearance = ((RoundedInterval)zone).TightMultiply(2).High;
        foreach (var use in record.Shells[outerUse.Shell].Faces)
        {
            var plane = body.GetFace(new(use.Face)).Plane!;
            var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            if (!(use.IsReversed ^ outerUse.IsReversed))
                normal *= -1;
            var origin = new RoundedVector3d(plane.Origin);
            var margin = normal.ScaledLength().TightMultiply(clearance);
            if (!margin.IsFinite || margin.Low <= 0)
                return false;
            foreach (var corner in corners)
            {
                var signed = (corner - origin).Dot(normal);
                if (!signed.IsFinite || signed.High >= -margin.High)
                    return false;
            }
        }

        // The paired closed boundaries cannot cross. Establish which side of the isolated
        // outer shell contains the separated cavity before publishing it as a void region.
        var witness = inner.GetVertex(new(0)).Point;
        return outer.ClassifyPoint(witness, includeBoundary: false, tolerance: clearance, bodyTolerance: clearance)
            .Region == new BrepRegionId(1);
    }

    private static bool HasStrictlySeparatedPlanarCells(BrepRecord record, Brep body, double zone)
    {
        var a = record.Regions[1].Shells[0];
        var b = record.Regions[2].Shells[0];
        var boundsA = ReadOccupiedBounds(a);
        var boundsB = ReadOccupiedBounds(b);
        var margin = ((RoundedInterval)zone).TightMultiply(2);
        if (!boundsA.IsFinite || !boundsB.IsFinite || !margin.IsFinite || margin.Low <= 0 ||
            !(Separates(boundsA.X, boundsB.X) || Separates(boundsA.Y, boundsB.Y) || Separates(boundsA.Z, boundsB.Z)))
            return false;

        // Each bounded shell owns a positive volume. The corner and endpoint hull contains its
        // complete affine rectangles and held edges, including any admitted chart-to-edge discrepancy.
        return ReadIsolatedClosedPlanarCell(record, a) is not null && ReadIsolatedClosedPlanarCell(record, b) is not null;

        bool Separates(RoundedInterval first, RoundedInterval second)
        {
            var gap = first.Low <= second.Low ? ((RoundedInterval)second.Low).TightSubtract(first.High) :
                ((RoundedInterval)first.Low).TightSubtract(second.High);
            return gap.IsFinite && gap.Low > margin.High;
        }

        RoundedVector3d ReadOccupiedBounds(ShellUseRecord shell)
        {
            var corners = ReadClosedPlanarCorners(record, body, shell);
            var hull = corners[0];
            foreach (var corner in corners)
                Include(corner);
            foreach (var face in record.Shells[shell.Shell].Faces)
            foreach (var trim in record.Loops[record.Faces[face.Face].Loops[0]].Trims)
            {
                // Closed-planar admission already proved that each full affine segment starts and
                // ends exactly at its two stored vertices. The hull also covers the whole segment.
                var edge = record.Edges[trim.Edge!.Value];
                IncludeVertex(edge.StartVertex!.Value);
                IncludeVertex(edge.EndVertex!.Value);
            }
            return hull;

            void IncludeVertex(int index)
            {
                var point = record.Vertices[index].Point;
                Include(new(point.X, point.Y, point.Z));
            }

            void Include(RoundedVector3d point) =>
                hull = new(hull.X.Hull(point.X), hull.Y.Hull(point.Y), hull.Z.Hull(point.Z));
        }
    }

    private static Brep? ReadIsolatedClosedPlanarCell(BrepRecord source, ShellUseRecord inside)
    {
        var isolated = BrepConverter.ToKernel(source.CopyShellAsMaterial(inside), validateTopology: true);
        return isolated.IsManifoldSolid && (isolated.Faces.Length, isolated.Edges.Length, isolated.Vertices.Length) == (6, 12, 8) &&
            isolated.GetCertifiedVolumeSign() == BrepVolumeSign.Positive ? isolated : null;
    }

    private static List<RoundedVector3d> ReadClosedPlanarCorners(BrepRecord record, Brep body, ShellUseRecord shell)
    {
        var corners = new List<RoundedVector3d>(24);
        foreach (var use in record.Shells[shell.Shell].Faces)
        {
            var face = body.GetFace(new(use.Face));
            var domain = record.Faces[use.Face].ModeledDomain!.Value;
            var plane = face.Plane!;
            var origin = new RoundedVector3d(plane.Origin);
            var u = new RoundedVector3d(plane.AxisU);
            var v = new RoundedVector3d(plane.AxisV);
            corners.Add(origin + u * domain.UStart + v * domain.VStart);
            corners.Add(origin + u * domain.UStart + v * domain.VEnd);
            corners.Add(origin + u * domain.UEnd + v * domain.VStart);
            corners.Add(origin + u * domain.UEnd + v * domain.VEnd);
        }
        return corners;
    }

    private static BrepRecord MaterializeClosedLineDirections(BrepRecord record)
    {
        var edges = record.Edges.ToBuilder();
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = edges[i];
            if (edge.Curve is not SegmentRecord line || edge.CurveLabel is not null || edge.MassAttribute is not null ||
                edge.Start != 0 || edge.End != 1 || edge.StartVertex is not int start || edge.EndVertex is not int end ||
                start == end || record.Vertices[start].Point != line.Start || record.Vertices[end].Point != line.End)
                throw UnsupportedClosedPlanarBody();

            // The ray flag encodes the intended line traversal. Native has only the actual curve and its directed interval.
            if (edge.IsRayTraversalReversed)
                edges[i] = edge with
                {
                    Curve = new SegmentRecord(line.End, line.Start),
                    StartVertex = end,
                    EndVertex = start,
                    IsRayTraversalReversed = false,
                    Uses = null,
                };
        }

        return record with
        {
            Edges = edges.MoveToImmutable(),
            Loops = [.. record.Loops.Select(loop => loop with { Trims = [.. loop.Trims.Select(NormalizeTrim)] })],
        };

        TrimRecord NormalizeTrim(TrimRecord trim)
        {
            if (trim.Edge is not int edge || trim.ParameterInterval is { } interval && (interval.Start != 0 || interval.End != 1))
                throw UnsupportedClosedPlanarBody();
            var (start, end) = trim.ParameterCurve switch
            {
                SegmentRecord { Start.Z: 0, End.Z: 0 } line => (new Coordinate2(line.Start.X, line.Start.Y), new Coordinate2(line.End.X, line.End.Y)),
                SplineCurve2dRecord { Degree: 1, Controls: [var first, var last], Knots: [0, 0, 1, 1] } => (first, last),
                _ => throw UnsupportedClosedPlanarBody(),
            };
            var reverse = record.Edges[edge].IsRayTraversalReversed;
            return trim with
            {
                IsReversed = trim.IsReversed ^ reverse,
                ParameterCurve = new SplineCurve2dRecord(1, reverse ? [end, start] : [start, end], [0, 0, 1, 1]),
                ParameterInterval = null,
            };
        }
    }

    private static (double Body, double[] Edges, double[] Vertices) ReadClosedZones(BrepRecord record, double body)
    {
        var edges = record.Edges.Select(edge => Math.Max(edge.Tolerance, body)).ToArray();
        var vertices = record.Vertices.Select(vertex => Math.Max(vertex.Tolerance, body)).ToArray();
        foreach (var face in record.Faces)
        {
            foreach (var trim in record.Loops[face.Loops[0]].Trims)
            {
                if (trim.SingularVertex is { } vertex)
                {
                    vertices[vertex] = Math.Max(vertices[vertex], face.Tolerance);
                    continue;
                }
                var edge = trim.Edge!.Value;
                edges[edge] = Math.Max(edges[edge], face.Tolerance);
                var start = record.Edges[edge].StartVertex!.Value;
                var end = record.Edges[edge].EndVertex!.Value;
                vertices[start] = Math.Max(vertices[start], face.Tolerance);
                vertices[end] = Math.Max(vertices[end], face.Tolerance);
            }
        }
        return (body > 0 ? body : Math.Min(edges.Min(), vertices.Min()), edges, vertices);
    }

    private static void WriteClosedOwnership(Utf8JsonWriter json, BrepRecord record, bool separated = false)
    {
        json.WriteStartArray("regions");
        foreach (var region in record.Regions)
        {
            json.WriteStartObject();
            json.WriteStartArray("shells");
            foreach (var use in region.Shells)
                json.WriteNumberValue(use.Shell);
            json.WriteEndArray();
            json.WriteBoolean("void", region.IsVoid);
            json.WriteEndObject();
        }
        json.WriteEndArray();
        json.WriteStartArray("shells");
        for (var shell = 0; shell < record.Shells.Length; shell++)
        {
            var owner = separated && record.Regions[1].Shells[0].Shell != shell ? 2 : 1;
            var material = record.Regions[owner].Shells.Single(use => use.Shell == shell);
            json.WriteStartObject();
            json.WriteString("kind", "faces");
            json.WriteStartArray("faces");
            foreach (var face in record.Shells[shell].Faces)
            {
                json.WriteStartObject();
                json.WriteNumber("face", face.Face);
                // Native orients the shell from material into the exterior or the cavity.
                json.WriteBoolean("forward", face.IsReversed ^ material.IsReversed);
                json.WriteEndObject();
            }
            json.WriteEndArray();
            json.WriteStartArray("wires");
            json.WriteEndArray();
            json.WriteEndObject();
        }
        json.WriteEndArray();
    }

    private static bool HasNativeSquareAxes(PlanarSurface3d plane)
    {
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        // Use the strict native plane_axes_square limit for both plane tags without changing the authored axes.
        var limit = (RoundedInterval)CertifiedGeometry.Gamma(3) * u.Length() * v.Length();
        return limit.IsFinite && limit.Low > 0 && u.Dot(v).Magnitude <= limit.Low;
    }

    private static void WritePlane(Utf8JsonWriter json, PlanarSurfaceRecord plane)
    {
        json.WriteStartObject();
        if (plane is PlaneSurfaceRecord affine)
        {
            json.WriteString("kind", "plane");
            json.WritePropertyName("origin");
            Point(json, affine.Origin);
            json.WritePropertyName("u_axis");
            Point(json, affine.AxisU);
            json.WritePropertyName("v_axis");
            Point(json, affine.AxisV);
        }
        else
        {
            var points = (PlaneThroughPointsRecord)plane;
            json.WriteString("kind", "plane_through");
            json.WritePropertyName("origin");
            Point(json, points.Origin);
            json.WritePropertyName("u_point");
            Point(json, points.PointU);
            json.WritePropertyName("v_point");
            Point(json, points.PointV);
        }
        json.WriteEndObject();
    }

    private static NotSupportedException UnsupportedClosedPlanarBody() =>
        new("Native closed planar output requires one rectangular outer shell and supports one strictly enclosed rectangular void.");
}
