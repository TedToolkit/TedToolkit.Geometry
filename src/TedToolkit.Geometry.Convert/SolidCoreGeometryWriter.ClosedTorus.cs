// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the native torus chart, paired seam uses and canonical order in solidcore-convert/src/brep/record.rs.

using System.Buffers;
using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedTorus(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (record is not { Faces.Length: 1, Loops.Length: 1, Edges.Length: 2, Vertices.Length: 1 } ||
            record.Shells is not [{ Vertex: null, WireEdges.IsEmpty: true, Faces: [{ Face: 0 } side] }] ||
            record.Regions is not [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] }
            ] || exterior.IsReversed == material.IsReversed || side.IsReversed == material.IsReversed ||
            record.Vertices[0].MassAttribute is not null)
            throw UnsupportedClosedTorus();

        record = record.CreateCanonicalPart().Record;
        var chart = new FaceDomainRecord(0, 0, 1, 1);
        if (record.Faces[0] is not { Loops: [0], FirstSideIsReversed: false, Plane: null, Surface: { } form,
                SurfaceLabel: TorusSurfaceRecord torus, ProceduralBlend: null, ScrewSweep: null,
                NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null } face ||
            face.ModeledDomain is { } modeled && modeled != chart ||
            !(torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0 &&
              double.IsFinite(torus.MajorRadius) && torus.TubeStartRadians == 0))
            throw UnsupportedClosedTorus();
        var (loop, alongU) = ReadNativeTorusLoop(record.Loops[0]);
        var edges = new[] { ReadNativeTorusEdge(record.Edges[0], loop, 0), ReadNativeTorusEdge(record.Edges[1], loop, 1) };
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var band = Band(bodyZone);
        var frame = ReadFrame(torus.Frame);
        var primitive = new BrepPrimitiveTemplate.Torus(frame, torus.MajorRadius, torus.MinorRadius);
        if (!HasNativeCylinderFrame(frame))
            throw UnsupportedClosedTorus();
        var reach = NativeTorusReach(frame, torus, bodyZone);
        CheckClosedTorus(body.WithTolerance(bodyZone), primitive, edges, alongU, reach);

        var bytes = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(bytes))
        {
            json.WriteStartObject();
            json.WriteStartObject("solid");
            json.WriteNumber("version", 5);
            FloatProperty(json, "tolerance", band);
            WriteClosedOwnership(json, record);
            json.WriteStartArray("faces");
            json.WriteStartObject();
            json.WriteStartObject("surface");
            json.WriteString("kind", "torus");
            WriteNativeFrame(json, torus.Frame);
            FloatProperty(json, "major_radius", torus.MajorRadius);
            FloatProperty(json, "minor_radius", torus.MinorRadius);
            json.WriteEndObject();
            json.WritePropertyName("nurbs");
            WriteSurface(json, form);
            json.WriteStartArray("domain");
            Pair(json, 0, 1);
            Pair(json, 0, 1);
            json.WriteEndArray();
            WriteLoop(json, loop);
            json.WriteEndObject();
            json.WriteEndArray();
            json.WriteStartArray("edges");
            for (var i = 0; i < edges.Length; i++)
                WriteEdge(json, edges[i], edgeZones[i], edges[i].CurveLabel as CircleRecord);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            WriteVertex(json, record.Vertices[0], vertexZones[0]);
            json.WriteEndArray();
            json.WriteEndObject();
            WriteMetadataAndRuntime(json, preserveBoundaries);
            json.WriteEndObject();
        }

        var orderedBytes = new ArrayBufferWriter<byte>();
        using (var payload = JsonDocument.Parse(bytes.WrittenMemory))
        using (var ordered = new Utf8JsonWriter(orderedBytes))
            WritePointValueInNativeOrder(ordered, payload.RootElement);
        var file = ReadNativeOutput(orderedBytes.WrittenMemory, out var restored);
        if (restored is not { Faces.Length: 1, Loops.Length: 1, Edges.Length: 2, Vertices.Length: 1 } ||
            restored.Faces[0].SurfaceLabel != torus || restored.Faces[0].ModeledDomain != chart)
            throw UnsupportedClosedTorus();
        var (restoredLoop, restoredAlongU) = ReadNativeTorusLoop(restored.Loops[0]);
        if (restoredAlongU != alongU || !SameNativeTorusTrims(loop, restoredLoop))
            throw UnsupportedClosedTorus();
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = ReadNativeTorusEdge(restored.Edges[i], restoredLoop, i);
            if (edge.CurveLabel != edges[i].CurveLabel ||
                !restored.Edges[i].Uses!.Value.SequenceEqual(edges[i].Uses!.Value))
                throw UnsupportedClosedTorus();
        }
        CheckClosedTorus(BrepConverter.ToKernel(restored, validateTopology: true), primitive, edges, alongU, reach);
        return file;
    }

    private static double NativeTorusReach(Frame3d frame, TorusSurfaceRecord torus, double bodyZone)
    {
        var extent = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(torus.MajorRadius).TightAdd(torus.MinorRadius);
        var reach = extent.TightMultiply(CertifiedGeometry.Gamma(128)).High;
        var throat = ((RoundedInterval)torus.MajorRadius).TightSubtract(torus.MinorRadius).Low;
        if (!(reach > 0 && reach <= bodyZone / 128 && reach <= Math.Min(throat, torus.MinorRadius) * 1e-8))
            throw UnsupportedClosedTorus();
        return reach;
    }

    private static void CheckClosedTorus(Brep body, BrepPrimitiveTemplate.Torus primitive, EdgeRecord[] edges, int alongU, double reach)
    {
        var surface = body.GetFace(new(0)).NurbsForm;
        var canonical = SurfaceOfRevolution3d.CreateTorus(primitive.Frame, primitive.MajorRadius, primitive.MinorRadius).ToBSplineSurface();
        if (surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 9 } ||
            !surface.KnotsU.SequenceEqual(canonical.KnotsU) || !surface.KnotsV.SequenceEqual(canonical.KnotsV) ||
            !surface.LiesOnAnalyticSupport(new TorusSurface3d(primitive.Frame, primitive.MajorRadius, primitive.MinorRadius)) ||
            !(BoundNativeSphereNet(surface.ControlPoints, surface.Weights, canonical.ControlPoints, canonical.Weights) <= reach))
            throw UnsupportedClosedTorus();

        CheckNativeTorusSeam(body.GetEdge(new(alongU)).Curve, edges[alongU].CurveLabel as CircleRecord,
            surface.CreateIsoCurveAtV(0), surface.CreateIsoCurveAtV(1), body.GetVertex(new(0)).Point, reach);
        var alongV = 1 - alongU;
        CheckNativeTorusSeam(body.GetEdge(new(alongV)).Curve, edges[alongV].CurveLabel as CircleRecord,
            surface.CreateIsoCurveAtU(0), surface.CreateIsoCurveAtU(1), body.GetVertex(new(0)).Point, reach);
        if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            !body.CheckBrep(BrepValidationLevel.Full).IsValid || !body.TryCertifyOutwardPrimitive(primitive, out _))
            throw UnsupportedClosedTorus();
    }

    private static void CheckNativeTorusSeam(ICurve3d curve, CircleRecord? circle, BSplineCurve first, BSplineCurve second,
        Point3d vertex, double reach)
    {
        var spline = curve as BSplineCurve;
        var projectionError = 0d;
        if (curve is HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: 9 } homogeneous &&
            homogeneous.TryToBSplineCurve(out var converted))
        {
            spline = converted;
            for (var i = 0; i < spline.ControlPoints.Length; i++)
            {
                var h = homogeneous.ControlPoints[i];
                var p = spline.ControlPoints[i];
                var error = new RoundedVector3d(((RoundedInterval)h.Numerator.X).TightDivide(h.Weight).TightSubtract(p.X),
                    ((RoundedInterval)h.Numerator.Y).TightDivide(h.Weight).TightSubtract(p.Y),
                    ((RoundedInterval)h.Numerator.Z).TightDivide(h.Weight).TightSubtract(p.Z));
                projectionError = Math.Max(projectionError, error.ScaledLength().High);
            }
        }
        if (spline is not { Degree: 2 } || spline.ControlPoints.Length != 9 ||
            !spline.Knots.SequenceEqual(first.Knots) || !spline.Knots.SequenceEqual(second.Knots) ||
            !WithinNativeCylinderReach(curve.Evaluate(0), vertex, reach) || !WithinNativeCylinderReach(curve.Evaluate(1), vertex, reach))
            throw UnsupportedClosedTorus();

        // The clamped linear guides use the original seam parameter, so common-knot net bounds
        // prove the full lifts on both periodic sides. Include the exact homogeneous projection debit.
        foreach (var iso in new[] { first, second })
        {
            var bound = BoundNativeSphereNet(spline.ControlPoints, spline.Weights, iso.ControlPoints, iso.Weights);
            if (!double.IsFinite(bound) || !(((RoundedInterval)projectionError).TightAdd(bound).High <= reach))
                throw UnsupportedClosedTorus();
        }
        if (circle is not null)
        {
            var frame = ReadFrame(new(circle.Center, circle.XAxis, circle.YAxis));
            if (!HasNativeCylinderFrame(frame) ||
                HomogeneousBSplineCurve.ClassifyNativeConicForm(curve, frame, circle.Radius, circle.Radius) !=
                    HomogeneousBSplineCurve.ConicFormAgreement.Matched)
                throw UnsupportedClosedTorus();
        }
    }

    private static (LoopRecord Loop, int AlongU) ReadNativeTorusLoop(LoopRecord loop)
    {
        if (loop is not { Vertex: null, Trims.Length: 4 })
            throw UnsupportedClosedTorus();
        ReadOnlySpan<Coordinate2> corners = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        Span<int> edgeAtSide = stackalloc int[4];
        var rotation = -1;
        for (var i = 0; i < loop.Trims.Length; i++)
        {
            var trim = loop.Trims[i];
            if (trim.Edge is not int edge || edge is not (0 or 1) || trim.SingularVertex is not null ||
                trim.ParameterInterval is not (null or { Start: 0, End: 1 }))
                throw UnsupportedClosedTorus();
            var (a, b) = ReadNativeTorusUv(trim.ParameterCurve);
            var (from, to) = trim.IsReversed ? (b, a) : (a, b);
            if (i == 0)
                rotation = corners.IndexOf(from);
            var side = (rotation + i) % corners.Length;
            if (rotation < 0 || from != corners[side] || to != corners[(side + 1) % corners.Length] ||
                trim.IsReversed != (side >= 2))
                throw UnsupportedClosedTorus();
            edgeAtSide[side] = edge;
            trims.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [a, b], [0, 0, 1, 1]), ParameterInterval = null });
        }
        if (edgeAtSide[0] == edgeAtSide[1] || edgeAtSide[0] != edgeAtSide[2] || edgeAtSide[1] != edgeAtSide[3])
            throw UnsupportedClosedTorus();
        return (new(trims.MoveToImmutable()), edgeAtSide[0]);
    }

    private static (Coordinate2 Start, Coordinate2 End) ReadNativeTorusUv(CurveRecord curve) => curve switch
    {
        SegmentRecord { Start.Z: 0, End.Z: 0 } line => (new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y)),
        SplineCurve2dRecord { Degree: 1, Knots: [0, 0, 1, 1], Controls: [var a, var b] } => (a, b),
        SplineCurveRecord { Degree: 1, Knots: [0, 0, 1, 1], Weights.IsDefaultOrEmpty: true,
            Controls: [{ Z: 0 } a, { Z: 0 } b] } => (new(a.X, a.Y), new(b.X, b.Y)),
        _ => throw UnsupportedClosedTorus(),
    };

    private static EdgeRecord ReadNativeTorusEdge(EdgeRecord edge, LoopRecord loop, int index)
    {
        if (edge is not { Start: 0, End: 1, StartVertex: 0, EndVertex: 0, IsRayTraversalReversed: false,
                MassAttribute: null, CurveLabel: null or CircleRecord } || edge.Uses is not { } source || source.Length != 2)
            throw UnsupportedClosedTorus();
        var uses = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(2);
        for (var i = 0; i < loop.Trims.Length; i++)
        {
            var trim = loop.Trims[i];
            if (trim.Edge != index)
                continue;
            var use = new EdgeUseReferenceRecord(0, 0, i, trim.IsReversed);
            if (!source.Contains(use))
                throw UnsupportedClosedTorus();
            uses.Add(use);
        }
        // The material-facing native shell has outward UV order, and the first occurrence starts each two-use radial cycle.
        return edge with { Uses = uses.MoveToImmutable() };
    }

    private static bool SameNativeTorusTrims(LoopRecord expected, LoopRecord actual) =>
        expected.Trims.Zip(actual.Trims).All(pair => pair.First.Edge == pair.Second.Edge && pair.First.IsReversed == pair.Second.IsReversed &&
            ReadNativeTorusUv(pair.First.ParameterCurve) == ReadNativeTorusUv(pair.Second.ParameterCurve));

    private static NotSupportedException UnsupportedClosedTorus() =>
        new("Native torus output requires one full ring torus chart on the unit rectangle with two certified periodic seams.");
}
