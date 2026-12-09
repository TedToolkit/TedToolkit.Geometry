// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spherical face, edge-only loop and meridian clock in solidcore-convert/src/brep/record.rs.

using System.Buffers;
using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedSphere(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (record is not { Faces.Length: 1, Loops.Length: 1, Edges.Length: 1, Vertices.Length: 2 } ||
            record.Shells is not [{ Vertex: null, WireEdges.IsEmpty: true, Faces: [{ Face: 0 } side] }] ||
            record.Regions is not [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] }
            ] || exterior.IsReversed == material.IsReversed || side.IsReversed == material.IsReversed ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedClosedSphere();

        record = record.CreateCanonicalPart().Record;
        var chart = new FaceDomainRecord(0, 0, 1, 1);
        if (record.Faces[0] is not { Loops: [0], Plane: null, FirstSideIsReversed: false, Surface: { } form,
                SurfaceLabel: SphereSurfaceRecord sphere, ProceduralBlend: null, ScrewSweep: null,
                NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null } face ||
            face.ModeledDomain is { } modeled && modeled != chart ||
            record.Loops[0] is not { Vertex: null, Trims.Length: 4 } loop ||
            record.Edges[0] is not { Start: 0, End: 1, StartVertex: int lower, EndVertex: int upper,
                IsRayTraversalReversed: false, MassAttribute: null, CurveLabel: null or CircleRecord,
                Uses: [{ Face: 0, LoopIndex: 0 }, { Face: 0, LoopIndex: 0 }] } meridian || lower == upper)
            throw UnsupportedClosedSphere();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var edgeZone = Math.Max(body.Tolerance, Math.Max(face.Tolerance, meridian.Tolerance));
        var vertexZones = record.Vertices.Select(vertex => Math.Max(body.Tolerance, Math.Max(face.Tolerance, vertex.Tolerance))).ToArray();
        var bodyZone = body.Tolerance > 0 ? body.Tolerance : Math.Min(edgeZone, vertexZones.Min());
        var band = Band(bodyZone);
        var frame = ReadFrame(sphere.Frame);
        var primitive = new BrepPrimitiveTemplate.Sphere(frame, sphere.Radius);
        if (!HasNativeCylinderFrame(frame) || !(sphere.Radius > 0 && double.IsFinite(sphere.Radius)))
            throw UnsupportedClosedSphere();
        var reach = ReadNativeSphereReach(frame, sphere.Radius, bodyZone);
        var surface = body.GetFace(new(0)).NurbsForm;
        CheckNativeSphereChart(surface, frame, sphere.Radius, reach, Read(record.Vertices[lower].Point), Read(record.Vertices[upper].Point));
        var circle = meridian.CurveLabel as CircleRecord;
        CheckNativeSphereMeridian(body.GetEdge(new(0)).Curve, surface, circle, reach);
        var (wireLoop, nativeUses) = ReadNativeSphereLoop(loop, meridian, lower, upper);
        if (!CheckClosedSphereBody(body.WithTolerance(bodyZone), primitive))
            throw new ArgumentException("The sphere does not pass full and outward B-rep validation.", nameof(record));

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
            json.WriteString("kind", "sphere");
            WriteNativeFrame(json, sphere.Frame);
            FloatProperty(json, "radius", sphere.Radius);
            json.WriteEndObject();
            json.WritePropertyName("nurbs");
            WriteSurface(json, form);
            json.WriteStartArray("domain");
            Pair(json, 0, 1);
            Pair(json, 0, 1);
            json.WriteEndArray();
            WriteLoop(json, wireLoop);
            json.WriteEndObject();
            json.WriteEndArray();
            json.WriteStartArray("edges");
            WriteEdge(json, meridian with { Uses = nativeUses }, edgeZone, circle);
            json.WriteEndArray();
            json.WriteStartArray("vertices");
            for (var i = 0; i < record.Vertices.Length; i++)
                WriteVertex(json, record.Vertices[i], vertexZones[i]);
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
        if (restored.Faces[0].SurfaceLabel != sphere || restored.Faces[0].ModeledDomain != chart ||
            restored.Edges[0].CurveLabel != circle || restored.Edges[0] is not { Start: 0, End: 1 } ||
            restored.Loops[0] is not { Vertex: null, Trims.Length: 4 } restoredLoop ||
            restored.Edges[0] is not { StartVertex: int restoredLower, EndVertex: int restoredUpper } restoredEdge)
            throw UnsupportedClosedSphere();
        var (rebuiltLoop, rebuiltUses) = ReadNativeSphereLoop(restoredLoop, restoredEdge, restoredLower, restoredUpper);
        if (!rebuiltUses.SequenceEqual(nativeUses) || !HasSameNativeSphereGuides(wireLoop, rebuiltLoop))
            throw UnsupportedClosedSphere();
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        var rebuiltSurface = rebuilt.GetFace(new(0)).NurbsForm;
        CheckNativeSphereChart(rebuiltSurface, frame, sphere.Radius, reach,
            Read(restored.Vertices[restoredLower].Point), Read(restored.Vertices[restoredUpper].Point));
        CheckNativeSphereMeridian(rebuilt.GetEdge(new(0)).Curve, rebuiltSurface, circle, reach);
        if (!CheckClosedSphereBody(rebuilt, primitive))
            throw new NotSupportedException("The native sphere does not retain its full outward boundary.");
        return file;
    }

    private static bool CheckClosedSphereBody(Brep body, BrepPrimitiveTemplate.Sphere primitive) =>
        body.IsManifoldSolid && body.GetMaterialCensus() == (1, 0) &&
        body.CheckBrep(BrepValidationLevel.Full).IsValid && body.TryCertifyOutwardPrimitive(primitive, out _);

    private static double ReadNativeSphereReach(Frame3d frame, double radius, double bodyZone)
    {
        var size = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(radius);
        var reach = size.TightMultiply(CertifiedGeometry.Gamma(128)).High;
        if (!(reach > 0 && reach <= Math.Min(radius * 1e-8, bodyZone / 128)))
            throw UnsupportedClosedSphere();
        return reach;
    }

    private static void CheckNativeSphereChart(BSplineSurface surface, Frame3d frame, double radius, double reach,
        Point3d lower, Point3d upper)
    {
        var canonical = SurfaceOfRevolution3d.CreateSphere(frame, radius).ToBSplineSurface();
        if (surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 5 } ||
            !surface.KnotsU.SequenceEqual(canonical.KnotsU) || !surface.KnotsV.SequenceEqual(canonical.KnotsV) ||
            !surface.LiesOnAnalyticSupport(new SphereSurface3d(frame, radius)) ||
            !(BoundNativeSphereNet(surface.ControlPoints, surface.Weights, canonical.ControlPoints, canonical.Weights) <= reach) ||
            !surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 0, out var lowerCollapsed) || !lowerCollapsed ||
            !surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 1, out var upperCollapsed, fixedSide: SplineKnotSide.Left) || !upperCollapsed)
            throw UnsupportedClosedSphere();

        // Both fixed V values are clamped. Each positive-weight pole isocurve stays in its control hull.
        for (var u = 0; u < surface.ControlPointCountU; u++)
        {
            var start = u * surface.ControlPointCountV;
            if (!WithinNativeCylinderReach(surface.ControlPoints[start], lower, reach) ||
                !WithinNativeCylinderReach(surface.ControlPoints[start + surface.ControlPointCountV - 1], upper, reach))
                throw UnsupportedClosedSphere();
        }
    }

    private static void CheckNativeSphereMeridian(ICurve3d curve, BSplineSurface surface, CircleRecord? circle, double reach)
    {
        var spline = curve as BSplineCurve;
        var projectionError = 0d;
        if (curve is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var converted))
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
        if (spline is not { Degree: 2 } || spline.ControlPoints.Length != 5 || !spline.Knots.SequenceEqual(surface.KnotsV))
            throw UnsupportedClosedSphere();

        foreach (var u in new[] { 0d, 1d })
        {
            var iso = surface.CreateIsoCurveAtU(u);
            var bound = BoundNativeSphereNet(spline.ControlPoints, spline.Weights, iso.ControlPoints, iso.Weights);
            if (!(((RoundedInterval)projectionError).TightAdd(bound).High <= reach))
                throw UnsupportedClosedSphere();
        }
        if (circle is not null)
        {
            var labelFrame = ReadFrame(new(circle.Center, circle.XAxis, circle.YAxis));
            if (!HasNativeCylinderFrame(labelFrame) ||
                HomogeneousBSplineCurve.ClassifyNativeConicForm(curve, labelFrame, circle.Radius, circle.Radius) !=
                    HomogeneousBSplineCurve.ConicFormAgreement.Matched)
                throw UnsupportedClosedSphere();
        }
    }

    private static double BoundNativeSphereNet(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        ReadOnlySpan<Point3d> references, ReadOnlySpan<double> referenceWeights)
    {
        if (weights.Length != points.Length || points.Length != references.Length || references.Length != referenceWeights.Length)
            return double.PositiveInfinity;
        var controlError = 0d;
        var weightError = 0d;
        var extent = 0d;
        var minWeight = double.PositiveInfinity;
        for (var i = 0; i < points.Length; i++)
        {
            controlError = Math.Max(controlError, (new RoundedVector3d(points[i]) - new RoundedVector3d(references[i])).ScaledLength().High);
            extent = Math.Max(extent, (new RoundedVector3d(references[i]) - new RoundedVector3d(references[0])).ScaledLength().High);
            weightError = Math.Max(weightError, ((RoundedInterval)weights[i]).TightSubtract(referenceWeights[i]).Magnitude);
            minWeight = Math.Min(minWeight, Math.Min(weights[i], referenceWeights[i]));
        }
        if (!(minWeight > 0 && double.IsFinite(minWeight)))
            return double.PositiveInfinity;

        // With one nonnegative basis, the reference position is in its control hull. A weight
        // difference moves it by at most the difference times the hull diameter over the minimum weight.
        var debit = ((RoundedInterval)weightError).TightMultiply(2).TightMultiply(extent).TightDivide(minWeight);
        return ((RoundedInterval)controlError).TightAdd(debit).High;
    }

    private static (LoopRecord Loop, ImmutableArray<EdgeUseReferenceRecord> Uses) ReadNativeSphereLoop(
        LoopRecord loop, EdgeRecord meridian, int lower, int upper)
    {
        ReadOnlySpan<Coordinate2> corners = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(2);
        var uses = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(2);
        var rotation = -1;
        for (var i = 0; i < loop.Trims.Length; i++)
        {
            var trim = loop.Trims[i];
            if (trim.ParameterInterval is not (null or { Start: 0, End: 1 }))
                throw UnsupportedClosedSphere();
            var (a, b) = ReadNativeSphereLinearUv(trim.ParameterCurve);
            var (from, to) = trim.IsReversed ? (b, a) : (a, b);
            if (i == 0)
                rotation = corners.IndexOf(from);
            var side = (rotation + i) % corners.Length;
            if (rotation < 0 || from != corners[side] || to != corners[(side + 1) % corners.Length])
                throw UnsupportedClosedSphere();
            if ((side & 1) == 0)
            {
                if (trim.Edge is not null || trim.SingularVertex != (side == 0 ? lower : upper))
                    throw UnsupportedClosedSphere();
                continue;
            }
            if (trim.Edge != 0 || trim.SingularVertex is not null || a.Y != 0 || b.Y != 1 ||
                meridian.Uses is not { } radial || !radial.Contains(new EdgeUseReferenceRecord(0, 0, i, trim.IsReversed)))
                throw UnsupportedClosedSphere();
            uses.Add(new(0, 0, trims.Count, trim.IsReversed));
            trims.Add(trim with { ParameterCurve = new SplineCurve2dRecord(1, [a, b], [0, 0, 1, 1]), ParameterInterval = null });
        }
        // The native canonical radial starts at the first edge in the outward face walk.
        return (new(trims.MoveToImmutable()), uses.MoveToImmutable());
    }

    private static (Coordinate2 Start, Coordinate2 End) ReadNativeSphereLinearUv(CurveRecord curve) => curve switch
    {
        SegmentRecord { Start.Z: 0, End.Z: 0 } line => (new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y)),
        SplineCurve2dRecord { Degree: 1, Knots: [0, 0, 1, 1], Controls: [var a, var b] } => (a, b),
        SplineCurveRecord { Degree: 1, Knots: [0, 0, 1, 1], Weights.IsDefaultOrEmpty: true,
            Controls: [{ Z: 0 } a, { Z: 0 } b] } => (new(a.X, a.Y), new(b.X, b.Y)),
        _ => throw UnsupportedClosedSphere(),
    };

    private static bool HasSameNativeSphereGuides(LoopRecord first, LoopRecord second) =>
        first.Trims.Zip(second.Trims).All(pair => pair.First.IsReversed == pair.Second.IsReversed &&
            ReadNativeSphereLinearUv(pair.First.ParameterCurve) == ReadNativeSphereLinearUv(pair.Second.ParameterCurve));

    private static NotSupportedException UnsupportedClosedSphere() =>
        new("Native sphere output requires the full positive quadratic sphere chart, one meridian and two certified poles.");
}
