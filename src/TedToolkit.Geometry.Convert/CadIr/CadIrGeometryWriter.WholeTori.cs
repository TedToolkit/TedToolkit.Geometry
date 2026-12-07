// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/geometry.rs::surface for a whole ring torus.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private sealed record WholeTorus(Frame3d Frame, double Major, double Minor, EdgeRecord[] Edges, TrimRecord[] Trims)
    {
        internal JsonObject WriteSurface() => new()
        {
            ["kind"] = "torus", ["center"] = Coordinate(Write(Frame.Origin)), ["axis"] = Coordinate(Write(Frame.ZAxis)),
            ["ref_direction"] = Coordinate(Write(Frame.XAxis)), ["major_radius"] = Major, ["minor_radius"] = Minor,
        };
    }

    private static WholeTorus? ReadWholeTorus(BrepRecord record, int shell, double tolerance)
    {
        if (record.Faces is not [var face] || record.Vertices.Length != 1 || record.Edges.Length != 2 ||
            record.Shells[shell] is not { Faces: [{ Face: 0 }], WireEdges.IsEmpty: true, Vertex: null } ||
            face is not { SurfaceLabel: TorusSurfaceRecord label, Surface: { DegreeU: 2, DegreeV: 2 } form,
                Plane: null, ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loop] } ||
            (face.ModeledDomain is { } domain && domain != new FaceDomainRecord(0, 0, 1, 1)) ||
            !(label.MajorRadius > label.MinorRadius && label.MinorRadius > 0 && label.TubeStartRadians == 0) ||
            record.Loops[loop] is not { Vertex: null, Trims.Length: 4 })
            return null;

        try
        {
            var authored = ReadFrame(label.Frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wire))
                return null;

            var budget = Math.Min(tolerance / 8, 1e-9) / 4;
            var vertex = Read(record.Vertices[0].Point);
            if (!ProvesWholeTorusPrecision(vertex, wire, label, budget))
                return null;

            var source = SurfaceConverter.ReadSpline(form);
            var canonical = SurfaceOfRevolution3d.CreateTorus(authored, label.MajorRadius, label.MinorRadius).ToBSplineSurface();
            if (!SameSpline(source, canonical))
                return null;

            var wireForm = SurfaceOfRevolution3d.CreateTorus(wire, label.MajorRadius, label.MinorRadius).ToBSplineSurface();
            if (!ProvesPatchFrame(source, wireForm, budget) ||
                !TryReadWholeTorusTrims(record.Loops[loop].Trims, out var trims, out var alongU, out var alongV))
                return null;

            var uSeam = ReadWholeTorusSeam(record, alongU, source.CreateIsoCurveAtV(0), source.CreateIsoCurveAtV(1),
                wire, label, true, budget);
            var vSeam = ReadWholeTorusSeam(record, alongV, source.CreateIsoCurveAtU(0), source.CreateIsoCurveAtU(1),
                wire, label, false, budget);
            if (uSeam is null || vSeam is null)
                return null;

            EdgeRecord[] edges = alongU == 0 ? [uSeam, vSeam] : [vSeam, uSeam];
            return new(authored, label.MajorRadius, label.MinorRadius, edges, trims);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool ProvesWholeTorusPrecision(Point3d vertex, Frame3d frame, TorusSurfaceRecord torus, double budget)
    {
        var radius = ((RoundedInterval)torus.MajorRadius).TightAdd(torus.MinorRadius);
        // Reserve arithmetic error for both degree-two quarter nets and the angular seam evaluations.
        // The local envelope bounds the two tangent controls and their tensor products. Separate the
        // final world additions so placement does not inflate the local construction allowance.
        var local = radius.TightMultiply(8);
        var world = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(local);
        var roundoff = local.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(512)))
            .TightAdd(world.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(16)))).High;
        if (!(roundoff <= budget))
            return false;

        // Compare the shared vertex with the declared analytic corner in local differences. A
        // rounded world-space circle evaluation can hide the difference from the same stored vertex.
        var vertexOffset = new RoundedVector3d(vertex) - new RoundedVector3d(frame.Origin);
        var outerRadius = new RoundedVector3d(frame.XAxis) * radius;
        return (vertexOffset - outerRadius).ScaledLength().High <= budget;
    }

    private static EdgeRecord? ReadWholeTorusSeam(BrepRecord record, int edgeId, BSplineCurve expected, BSplineCurve opposite,
        Frame3d frame, TorusSurfaceRecord torus, bool alongU, double budget)
    {
        var edge = record.Edges[edgeId];
        if (edge is not { Curve: SplineCurveRecord spline, CurveLabel: null, StartVertex: 0, EndVertex: 0, Start: 0, End: 1 } ||
            BrepConverter.ReadCurve(spline) is not BSplineCurve actual || actual.Degree != expected.Degree ||
            !actual.Knots.SequenceEqual(expected.Knots) || !actual.ControlPoints.SequenceEqual(expected.ControlPoints) ||
            !actual.Weights.SequenceEqual(expected.Weights) ||
            !ProvesWholeTorusSeamCopy(expected, opposite, budget) ||
            !TryWritePatchCircle(TorusBoundarySection(frame, torus, 0, alongU), budget, out var recordCircle, out var circle) ||
            !PatchEdgeEndsMatch(record, edge, expected, new(0, 1), circle.Evaluate(0), circle.Evaluate(Math.Tau), budget))
            return null;

        return edge with { Curve = recordCircle, Start = 0, End = Math.Tau };
    }

    private static bool ProvesWholeTorusSeamCopy(BSplineCurve first, BSplineCurve second, double reach)
    {
        if (first.Degree != second.Degree || first.ControlPoints.Length != second.ControlPoints.Length ||
            !first.Knots.SequenceEqual(second.Knots) || !first.Weights.SequenceEqual(second.Weights))
            return false;

        // Equal positive weights and knots give a bound by the largest corresponding control gap.
        for (var i = 0; i < first.ControlPoints.Length; i++)
            if (!(BoundDistance(first.ControlPoints[i], second.ControlPoints[i]) <= reach))
                return false;
        return true;
    }

    private static bool TryReadWholeTorusTrims(ImmutableArray<TrimRecord> source, out TrimRecord[] trims, out int alongU, out int alongV)
    {
        // Each seam has a separate pcurve on each side of the full angular rectangle.
        // Keep the authored trim order and use the edge's intrinsic direction on both copies.
        trims = [];
        alongU = alongV = -1;
        Coordinate2 lowerLeft = new(0, 0), lowerRight = new(1, 0), upperLeft = new(0, 1), upperRight = new(1, 1);
        for (var bottom = 0; bottom < 4; bottom++)
        {
            if (!MatchesWholeTorusTrim(source[bottom], lowerLeft, lowerRight, reversed: false))
                continue;
            var right = (bottom + 1) % 4;
            var top = (bottom + 2) % 4;
            var left = (bottom + 3) % 4;
            if (!MatchesWholeTorusTrim(source[right], lowerRight, upperRight, reversed: false) ||
                !MatchesWholeTorusTrim(source[top], upperLeft, upperRight, reversed: true) ||
                !MatchesWholeTorusTrim(source[left], lowerLeft, upperLeft, reversed: true) ||
                source[bottom].Edge is not (0 or 1) || source[right].Edge is not (0 or 1) ||
                source[bottom].Edge != source[top].Edge || source[right].Edge != source[left].Edge ||
                source[bottom].Edge == source[right].Edge)
                return false;

            alongU = source[bottom].Edge!.Value;
            alongV = source[right].Edge!.Value;
            trims = new TrimRecord[4];
            trims[bottom] = AngularTrim(source[bottom], lowerLeft, lowerRight);
            trims[right] = AngularTrim(source[right], lowerRight, upperRight);
            trims[top] = AngularTrim(source[top], upperLeft, upperRight);
            trims[left] = AngularTrim(source[left], lowerLeft, upperLeft);
            return true;
        }
        return false;

        static TrimRecord AngularTrim(TrimRecord trim, Coordinate2 first, Coordinate2 last) => trim with
        {
            ParameterCurve = new SplineCurve2dRecord(1, [new(first.X * Math.Tau, first.Y * Math.Tau), new(last.X * Math.Tau, last.Y * Math.Tau)],
                LinearKnots(new(0, Math.Tau))),
        };
    }

    private static bool MatchesWholeTorusTrim(TrimRecord trim, Coordinate2 first, Coordinate2 last, bool reversed) =>
        trim is { SingularVertex: null, ParameterInterval: null } && trim.IsReversed == reversed &&
        (trim.ParameterCurve switch
        {
            SegmentRecord line => line.Start == new Coordinate3(first.X, first.Y, 0) && line.End == new Coordinate3(last.X, last.Y, 0),
            SplineCurve2dRecord { Degree: 1, Controls: [var start, var end] } line => start == first && end == last &&
                line.Knots.AsSpan().SequenceEqual(LinearKnots(new(0, 1)).AsSpan()),
            _ => false,
        });

    private static bool ReadsWholeTorus(BrepRecord record, string prefix, double tolerance, ImmutableArray<ImmutableArray<int>> regions,
        string? name, WholeTorus torus)
    {
        try
        {
            var trial = new DocumentWriter(tolerance);
            new BodyWriter(record, prefix, null, trial, null, torus).Append(regions, "solid", name);
            var read = CadIrGeometryReader.ReadBodies(trial.Serialize());
            if (!read.Failures.IsEmpty || read.Regions is not [var body] ||
                body.Record.Faces is not [{ SurfaceLabel: TorusSurfaceRecord, Loops: [var loop] }] ||
                body.Record.Edges.Length != 2 || body.Record.Vertices.Length != 1 || body.Record.Loops[loop].Trims.Length != 4)
                return false;

            // Strict solid read already proves a closed manifold and its radial cycles.
            body.Record.ValidateTopology(requireMatchingTrimParameters: true);
            return true;
        }
        catch (Exception error) when (error is JsonException or ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
