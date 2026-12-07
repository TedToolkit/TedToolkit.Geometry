// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the torus carrier and its tube phase in solidcore-cadir/src/write/geometry.rs.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private sealed record AnalyticPatch(Func<JsonObject> WriteSurface, Type LabelType, Dictionary<int, AnalyticPatchSide> Sides);

    private readonly record struct AnalyticPatchSide(EdgeRecord Edge, TrimRecord Trim);

    private static AnalyticPatch? ReadTorusPatch(BrepRecord record, double tolerance)
    {
        if (record.Faces is not [var face] ||
            face is not { SurfaceLabel: TorusSurfaceRecord label, Surface: { DegreeU: 2, DegreeV: 2 } source,
                Plane: null, ProceduralBlend: null, ScrewSweep: null, Loops: [var loop] } ||
            record.Edges.Length != 4 || record.Vertices.Length != 4 ||
            record.Loops[loop].Trims.Length != 4 ||
            !(label.MajorRadius > label.MinorRadius && label.MinorRadius > 0))
            return null;

        try
        {
            var spline = SurfaceConverter.ReadSpline(source);
            var domain = new Bounds2d(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);
            var modeled = new FaceDomainRecord(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y);
            if ((face.ModeledDomain is { } explicitDomain && explicitDomain != modeled) ||
                !IsTorusPatchRange(domain.U) || !IsTorusPatchRange(domain.V))
                return null;

            var u = new ParameterInterval(domain.Min.X * (Math.PI / 2), domain.Max.X * (Math.PI / 2));
            var v = new ParameterInterval(domain.Min.Y * (Math.PI / 2), domain.Max.Y * (Math.PI / 2));
            var tube = new ParameterInterval(v.Min + label.TubeStartRadians, v.Max + label.TubeStartRadians);
            if (!(tube.Min >= 0 && tube.Max <= Math.Tau))
                return null;

            var authored = ReadFrame(label.Frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wireFrame))
                return null;
            var torus = new TorusFaceLabel(authored, label.MajorRadius, label.MinorRadius, label.TubeStartRadians);
            var canonical = SurfaceSplineForm.Create(torus, new(u, v));
            // Each integer interval of the canonical spline chart is a quarter arc. Prove
            // the full tensor net before treating its four boundary splines as analytic circles.
            if (canonical.ModeledDomain != domain || !SameSpline(spline, canonical.Spline))
                return null;

            var reach = Math.Min(tolerance / 8, 1e-9);
            var wireForm = SurfaceSplineForm.Create(torus with { Frame = wireFrame }, new(u, v));
            // The wire carries the axis and reference rather than both authored in-plane axes.
            // With equal positive weights and knots, the rational basis bounds the entire
            // difference by the greatest corresponding Cartesian control displacement.
            if (wireForm.ModeledDomain != domain || !ProvesPatchFrame(spline, wireForm.Spline, reach / 2))
                return null;

            if (ReadPatchTrims(record.Loops[loop].Trims, domain) is not { } trims)
                return null;

            var sides = new Dictionary<int, AnalyticPatchSide>(4);
            for (var i = 0; i < 4; i++)
            {
                var (edgeId, trim) = trims[i];
                var alongU = (i & 1) == 0;
                var high = i is 1 or 2;
                var fixedU = high ? domain.Max.X : domain.Min.X;
                var fixedV = high ? domain.Max.Y : domain.Min.Y;
                var originalRange = alongU ? domain.U : domain.V;

                var expected = alongU ? spline.CreateIsoCurveAtV(fixedV) : spline.CreateIsoCurveAtU(fixedU);
                var writtenRange = alongU ? u : tube;
                var fixedAngle = alongU ? (high ? tube.Max : tube.Min) : (high ? u.Max : u.Min);
                var section = TorusBoundarySection(wireFrame, label, fixedAngle, alongU);
                if (!TryWritePatchCircle(section, reach / 2, out var circleRecord, out var circle))
                    return null;
                var edge = record.Edges[edgeId];
                if (!MatchesPatchEdge(edge, expected, originalRange) ||
                    !PatchEdgeEndsMatch(record, edge, expected, originalRange, circle.Evaluate(writtenRange.Min),
                        circle.Evaluate(writtenRange.Max), reach))
                    return null;

                var start = alongU ? new Coordinate2(u.Min, fixedAngle) : new(fixedAngle, tube.Min);
                var end = alongU ? new Coordinate2(u.Max, fixedAngle) : new(fixedAngle, tube.Max);
                var angularTrim = trim with { ParameterCurve = new SplineCurve2dRecord(1, [start, end], LinearKnots(writtenRange)) };
                var angularEdge = edge with
                {
                    Curve = circleRecord,
                    Start = writtenRange.Min, End = writtenRange.Max,
                };
                if (!sides.TryAdd(edgeId, new(angularEdge, angularTrim)))
                    return null;
            }
            return new(() => new JsonObject
            {
                ["kind"] = "torus", ["center"] = Coordinate(Write(authored.Origin)), ["axis"] = Coordinate(Write(authored.ZAxis)),
                ["ref_direction"] = Coordinate(Write(authored.XAxis)), ["major_radius"] = label.MajorRadius,
                ["minor_radius"] = label.MinorRadius,
            }, typeof(TorusSurfaceRecord), sides);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool IsSingleQuarter(ParameterInterval range) =>
        range.Min is >= 0 and <= 2 && range.Min == Math.Truncate(range.Min) && range.Max == range.Min + 1;

    // Keep the same chart window as a single quarter. Two neighboring quarters still give
    // one directed circular arc per boundary without winding or moving the original seam.
    private static bool IsTorusPatchRange(ParameterInterval range) => IsSingleQuarter(range) ||
        range.Min is 0 or 1 && range.Max == range.Min + 2;

    private static bool TryReadWireFrame(Point3d origin, Vector3d axis, Vector3d reference, out Frame3d frame)
    {
        // Match ReadDirection and ReadAxialFrame on the exact fields written to CADIR.
        const double frameTolerance = 1e-12;
        frame = default;
        return Math.Abs(axis.Length - 1) <= frameTolerance && Math.Abs(reference.Length - 1) <= frameTolerance &&
            Math.Abs(reference.Dot(axis)) <= frameTolerance &&
            Frame3d.TryReadOrthonormalAxes(origin, reference, axis.Cross(reference), out frame);
    }

    private static bool ProvesPatchFrame(BSplineSurface authored, BSplineSurface wire, double reach)
    {
        if (authored.DegreeU != wire.DegreeU || authored.DegreeV != wire.DegreeV ||
            !authored.KnotsU.SequenceEqual(wire.KnotsU) || !authored.KnotsV.SequenceEqual(wire.KnotsV) ||
            !authored.Weights.SequenceEqual(wire.Weights) || authored.ControlPoints.Length != wire.ControlPoints.Length)
            return false;
        for (var i = 0; i < authored.ControlPoints.Length; i++)
            if (!(BoundDistance(authored.ControlPoints[i], wire.ControlPoints[i]) <= reach))
                return false;
        return true;
    }

    private readonly record struct PatchCircleSection(Point3d Center, Vector3d X, Vector3d Y, double Radius);

    private static PatchCircleSection TorusBoundarySection(Frame3d frame, TorusSurfaceRecord torus, double angle, bool alongU)
    {
        var (sine, cosine) = Math.SinCos(angle);
        if (alongU)
            return new(frame.Origin.Along(frame.ZAxis, torus.MinorRadius * sine), frame.XAxis, frame.YAxis,
                torus.MajorRadius + torus.MinorRadius * cosine);

        var radial = frame.XAxis.Scale(cosine).Add(frame.YAxis.Scale(sine));
        return new(frame.Origin.Along(radial, torus.MajorRadius), radial, frame.ZAxis, torus.MinorRadius);
    }

    private static bool TryWritePatchCircle(PatchCircleSection section, double reach, out CircleRecord record, out Circle3d circle)
    {
        record = new(Write(section.Center), Write(section.X), Write(section.Y), section.Radius);
        circle = default;
        // WriteCurve first constructs the circle frame from the two record axes and then writes its
        // axis and reference. Test the frame the reader actually reconstructs from those fields.
        var written = ReadFrame(record.Center, record.XAxis, record.YAxis);
        if (!TryReadWireFrame(written.Origin, written.ZAxis, written.XAxis, out var wire))
            return false;

        var radius = (RoundedInterval)section.Radius;
        var x = ((new RoundedVector3d(section.X) - new RoundedVector3d(wire.XAxis)) * radius).ScaledLength();
        var y = ((new RoundedVector3d(section.Y) - new RoundedVector3d(wire.YAxis)) * radius).ScaledLength();
        var center = (RoundedInterval)BoundDistance(section.Center, wire.Origin);
        // The two coefficient bounds apply at every angle because sine and cosine have magnitude at most one.
        if (!(center.TightAdd(x).TightAdd(y).High <= reach))
            return false;
        circle = new(wire, section.Radius);
        return true;
    }

    private static double BoundDistance(Point3d first, Point3d second) =>
        (new RoundedVector3d(first) - new RoundedVector3d(second)).ScaledLength().High;

    private static bool MatchesPatchEdge(EdgeRecord edge, BSplineCurve expected, ParameterInterval original) =>
        edge is { Curve: SplineCurveRecord authored, CurveLabel: null, StartVertex: int first, EndVertex: int last } &&
        first != last && edge.Start == original.Min && edge.End == original.Max &&
        BrepConverter.ReadCurve(authored) is BSplineCurve actual &&
        actual.Degree == expected.Degree && actual.Knots.SequenceEqual(expected.Knots) &&
        actual.ControlPoints.SequenceEqual(expected.ControlPoints) && actual.Weights.SequenceEqual(expected.Weights);

    private static bool PatchEdgeEndsMatch(BrepRecord record, EdgeRecord edge, BSplineCurve expected,
        ParameterInterval original, Point3d writtenStart, Point3d writtenEnd, double reach) =>
        NearPatchVertex(record, edge.StartVertex!.Value, expected.Evaluate(original.Min), writtenStart, reach) &&
        NearPatchVertex(record, edge.EndVertex!.Value, expected.Evaluate(original.Max), writtenEnd, reach);

    private static bool NearPatchVertex(BrepRecord record, int vertex, Point3d expected, Point3d written, double reach)
    {
        var point = Read(record.Vertices[vertex].Point);
        return BoundDistance(expected, point) <= reach && BoundDistance(written, point) <= reach;
    }

    private static (int Edge, TrimRecord Trim)[]? ReadPatchTrims(ImmutableArray<TrimRecord> trims, Bounds2d domain)
    {
        // Match the four natural sides from a known corner, while retaining each authored use for writing.
        Point2d lowerRight = new(domain.Max.X, domain.Min.Y);
        Point2d upperLeft = new(domain.Min.X, domain.Max.Y);
        for (var bottom = 0; bottom < trims.Length; bottom++)
        {
            if (!MatchesPatchTrim(trims[bottom], domain.Min, lowerRight, domain.U, false))
                continue;
            var right = trims[(bottom + 1) % 4];
            var top = trims[(bottom + 2) % 4];
            var left = trims[(bottom + 3) % 4];
            if (trims[bottom].Edge is int lowerEdge && right.Edge is int rightEdge && top.Edge is int upperEdge && left.Edge is int leftEdge &&
                MatchesPatchTrim(right, lowerRight, domain.Max, domain.V, false) &&
                MatchesPatchTrim(top, upperLeft, domain.Max, domain.U, true) &&
                MatchesPatchTrim(left, domain.Min, upperLeft, domain.V, true))
                return [(lowerEdge, trims[bottom]), (rightEdge, right), (upperEdge, top), (leftEdge, left)];
            return null;
        }
        return null;
    }

    private static bool MatchesPatchTrim(TrimRecord trim, Point2d first, Point2d last, ParameterInterval range, bool reverse) =>
        trim.IsReversed == reverse && trim.ParameterInterval is null &&
        trim.ParameterCurve is SplineCurve2dRecord { Degree: 1, Controls: [var a, var b] } line &&
        a == new Coordinate2(first.X, first.Y) && b == new Coordinate2(last.X, last.Y) &&
        line.Knots.AsSpan().SequenceEqual(LinearKnots(range).AsSpan());

    private static ImmutableArray<double> LinearKnots(ParameterInterval range) => [range.Min, range.Min, range.Max, range.Max];

    private static bool ReadsAnalyticPatch(BrepRecord record, string prefix, double[]? screwBounds, double tolerance,
        ImmutableArray<ImmutableArray<int>> regions, string? name, AnalyticPatch patch)
    {
        try
        {
            var trial = new DocumentWriter(tolerance);
            new BodyWriter(record, prefix, screwBounds, trial, patch).Append(regions, "sheet", name);
            var read = CadIrGeometryReader.ReadBodies(trial.Serialize());
            if (!read.Failures.IsEmpty || read.Regions is not [var body] ||
                body.Record.Faces is not [{ Loops: [var loop] } face] || face.SurfaceLabel?.GetType() != patch.LabelType ||
                body.Record.Edges.Length != 4 || body.Record.Vertices.Length != 4 || body.Record.Loops[loop].Trims.Length != 4)
                return false;
            body.Record.ValidateTopology(requireMatchingTrimParameters: true);
            return true;
        }
        catch (Exception error) when (error is JsonException or ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
