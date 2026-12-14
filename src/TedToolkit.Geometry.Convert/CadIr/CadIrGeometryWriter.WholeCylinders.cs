// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/geometry.rs::surface for a capped cylindrical primitive.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private sealed record WholeCylinder(int Face, Frame3d Frame, double Radius, double Height, int LowerRim, int UpperRim,
        TrimRecord?[] Trims)
    {
        internal ImmutableArray<NamedCylinderEnd> NamedEnds { get; init; } = [];

        internal JsonObject WriteSurface() => new()
        {
            ["kind"] = "cylinder", ["origin"] = Coordinate(Write(Frame.Origin)), ["axis"] = Coordinate(Write(Frame.ZAxis)),
            ["ref_direction"] = Coordinate(Write(Frame.XAxis)), ["radius"] = Radius,
        };
    }

    private static WholeCylinder? ReadWholeCylinder(BrepRecord record, int shell, double tolerance) =>
        record is { Faces.Length: 3, Edges.Length: 3, Vertices.Length: 2, Loops.Length: 3 }
            ? ReadWholeCylinderShell(record, shell, tolerance) : null;

    private static WholeCylinder? ReadWholeCylinderShell(BrepRecord record, int shell, double tolerance)
    {
        if (record.Shells[shell] is not { Faces: [_, _, _], WireEdges.IsEmpty: true, Vertex: null })
            return null;
        var walls = record.Shells[shell].Faces.Where(use => record.Faces[use.Face].SurfaceLabel is CylinderSurfaceRecord).ToArray();
        if (walls is not [var wall] ||
            record.Faces[wall.Face] is not { SurfaceLabel: CylinderSurfaceRecord label, Surface: { DegreeU: 2, DegreeV: 1 } form,
                Plane: null, ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loopId] } face ||
            record.Loops[loopId] is not { Vertex: null, Trims: [var bottom, var right, var top, var left] } ||
            bottom.Edge is not int lowerRim || top.Edge is not int upperRim || right.Edge is not int seam ||
            left.Edge != seam || lowerRim == upperRim || lowerRim == seam || upperRim == seam)
            return null;

        try
        {
            var authored = ReadFrame(label.Frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wire))
                return null;

            var source = SurfaceConverter.ReadSpline(form);
            var (u0, u1) = source.DomainU;
            var (v0, v1) = source.DomainV;
            if (u0 != 0 || v0 != 0 || face.ModeledDomain is { } domain && domain != new FaceDomainRecord(u0, v0, u1, v1))
                return null;

            var budget = Math.Min(Math.Min(tolerance, ReadBodyTolerance(record)) / 8, 1e-9) / 4;
            if (!ProvesWholeCylinderPrecision(wire, label.Radius, v1, budget) ||
                !HasCylinderCaps(record, shell, wall.Face, lowerRim, upperRim, wire, v1, budget))
                return null;
            var canonical = SurfaceOfRevolution3d.CreateBoundedCylinder(authored, label.Radius, v1).ToBSplineSurface();
            if (!SameSpline(source, canonical))
                return null;
            var wireNet = SurfaceOfRevolution3d.CreateBoundedCylinder(wire, label.Radius, v1).ToBSplineSurface();
            if (!ProvesPatchFrame(source, wireNet, budget))
                return null;

            var lower = record.Edges[lowerRim];
            var upper = record.Edges[upperRim];
            var meridian = record.Edges[seam];
            ParameterInterval orbit = new(u0, u1);
            if (!MatchesWholeCylinderRim(lower, source.CreateIsoCurveAtV(v0), orbit, out var low) ||
                !MatchesWholeCylinderRim(upper, source.CreateIsoCurveAtV(v1), orbit, out var high) || low == high ||
                meridian is not { Curve: SegmentRecord segment, CurveLabel: null, Start: 0, End: 1 } ||
                meridian.StartVertex != low || meridian.EndVertex != high ||
                segment.Start != record.Vertices[low].Point || segment.End != record.Vertices[high].Point ||
                !ProvesWholeCylinderVertex(Read(segment.Start), wire, label.Radius, v0, budget) ||
                !ProvesWholeCylinderVertex(Read(segment.End), wire, label.Radius, v1, budget))
                return null;

            if (!MatchesWholeCylinderTrim(bottom, new(u0, v0), new(u1, v0), orbit, reversed: false) ||
                !MatchesWholeCylinderTrim(top, new(u0, v1), new(u1, v1), orbit, reversed: true) ||
                !MatchesWholeCylinderTrim(right, new(u1, v0), new(u1, v1), new(0, 1), reversed: false) ||
                !MatchesWholeCylinderTrim(left, new(u0, v0), new(u0, v1), new(0, 1), reversed: true))
                return null;

            // The spline rims keep their intrinsic speed and the original cap pcurves. Their wall
            // isoparameters follow a nonlinear angle, so only the two affine meridian links are written.
            return new(wall.Face, authored, label.Radius, v1, lowerRim, upperRim,
                [null, AngularMeridian(right, Math.Tau, v0, v1), null, AngularMeridian(left, 0, v0, v1)]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool HasCylinderCaps(BrepRecord record, int shell, int wall, int lower, int upper, Frame3d frame,
        double height, double budget)
    {
        var rims = new HashSet<int>();
        foreach (var use in record.Shells[shell].Faces)
        {
            if (use.Face == wall)
                continue;
            var face = record.Faces[use.Face];
            if (face is not { ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loopId] } ||
                record.Loops[loopId] is not { Vertex: null, Trims: [{ Edge: int rim, SingularVertex: null }] } ||
                (rim != lower && rim != upper) || !rims.Add(rim) ||
                !ProvesWholeCylinderCap(face, frame, rim == lower ? 0 : height, budget))
                return false;
        }
        return rims.Count == 2;
    }

    private static bool ProvesWholeCylinderCap(FaceRecord face, Frame3d frame, double height, double budget)
    {
        var axis = new RoundedVector3d(frame.ZAxis);
        var origin = new RoundedVector3d(frame.Origin);
        var axialOffset = axis * (RoundedInterval)height;
        if (face.Plane is { } planeRecord && face.ModeledDomain is { } domain)
        {
            var plane = SurfaceConverter.ReadPlane(planeRecord);
            var start = new RoundedVector3d(plane.Origin) - origin - axialOffset;
            var u = new RoundedVector3d(plane.AxisU);
            var v = new RoundedVector3d(plane.AxisV);
            return NearCorner(domain.UStart, domain.VStart) && NearCorner(domain.UStart, domain.VEnd) &&
                NearCorner(domain.UEnd, domain.VStart) && NearCorner(domain.UEnd, domain.VEnd);

            bool NearCorner(double a, double b) => NearPlane(start + u * (RoundedInterval)a + v * (RoundedInterval)b);
        }
        if (face.Surface is not { DegreeU: 1, DegreeV: 1 } form)
            return false;
        var spline = SurfaceConverter.ReadSpline(form);
        // Positive spline bases keep the support inside its controls' axial enclosure.
        foreach (var weight in spline.Weights)
            if (!(weight > 0))
                return false;
        foreach (var point in spline.ControlPoints)
            if (!NearPlane(new RoundedVector3d(point) - origin - axialOffset))
                return false;
        return true;

        bool NearPlane(RoundedVector3d offset)
        {
            var axial = offset.Dot(axis);
            return axial.Low >= -budget && axial.High <= budget;
        }
    }

    private static bool ProvesWholeCylinderPrecision(Frame3d frame, double radius, double height, double budget)
    {
        // Reserve construction, normalization and evaluation roundoff on the local quarter net and
        // angular chart. Bound the world additions separately, so a far-away origin cannot hide a gap.
        var local = ((RoundedInterval)radius).TightAdd(height).TightMultiply(8);
        var world = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(local);
        var roundoff = local.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(512)))
            .TightAdd(world.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(16)))).High;
        return roundoff <= budget;
    }

    private static bool ProvesWholeCylinderVertex(Point3d vertex, Frame3d frame, double radius, double height, double budget)
    {
        // Comparing differences bounds the represented meridian even when rounded world positions agree.
        var offset = new RoundedVector3d(vertex) - new RoundedVector3d(frame.Origin);
        var location = new RoundedVector3d(frame.XAxis) * (RoundedInterval)radius +
            new RoundedVector3d(frame.ZAxis) * (RoundedInterval)height;
        return (offset - location).ScaledLength().High <= budget;
    }

    private static bool MatchesWholeCylinderRim(EdgeRecord edge, BSplineCurve expected, ParameterInterval orbit, out int vertex)
    {
        vertex = edge.StartVertex.GetValueOrDefault();
        return edge is { Curve: SplineCurveRecord spline, CurveLabel: null, StartVertex: not null } &&
            edge.EndVertex == vertex && edge.Start == orbit.Min && edge.End == orbit.Max &&
            BrepConverter.ReadCurve(spline) is BSplineCurve actual && actual.Degree == expected.Degree &&
            actual.Knots.SequenceEqual(expected.Knots) && actual.ControlPoints.SequenceEqual(expected.ControlPoints) &&
            actual.Weights.SequenceEqual(expected.Weights);
    }

    private static bool MatchesWholeCylinderTrim(TrimRecord trim, Point2d start, Point2d end, ParameterInterval parameter, bool reversed)
    {
        if (trim is not { SingularVertex: null, ParameterInterval: null } || trim.IsReversed != reversed)
            return false;
        Coordinate3 a = new(start.X, start.Y, 0), b = new(end.X, end.Y, 0);
        return trim.ParameterCurve switch
        {
            SegmentRecord line => parameter == new ParameterInterval(0, 1) && line.Start == a && line.End == b,
            SplineCurveRecord { Degree: 1, Controls: [var first, var last] } line => first == a && last == b &&
                line.Weights.All(weight => weight == 1) && line.Knots.AsSpan().SequenceEqual(LinearKnots(parameter).AsSpan()),
            _ => MatchesPatchTrim(trim, start, end, parameter, reversed),
        };
    }

    private static TrimRecord AngularMeridian(TrimRecord source, double u, double low, double high) => source with
    {
        ParameterCurve = new SplineCurve2dRecord(1, [new(u, low), new(u, high)], LinearKnots(new(0, 1))),
    };

    private static bool ReadsWholeCylinder(BrepRecord record, string prefix, double tolerance,
        ImmutableArray<ImmutableArray<int>> regions, string? name, WholeCylinder cylinder)
    {
        try
        {
            var trial = new DocumentWriter(tolerance);
            new BodyWriter(record, prefix, null, trial, null, wholeCylinders: [cylinder]).Append(regions, "solid", name);
            if (cylinder.NamedEnds.Any(end =>
                    !WritesCarrier(trial.Surfaces, FormattableString.Invariant($"{prefix}:surface#{end.Face}"), "plane") ||
                    !WritesCarrier(trial.Curves, FormattableString.Invariant($"{prefix}:curve#{end.Edge}"), "circle")))
                return false;
            var result = CadIrGeometryReader.ReadBodies(trial.Serialize());
            if (!result.Failures.IsEmpty || result.Regions is not [var body] ||
                body.Record.Faces.Length != 3 || body.Record.Edges.Length != 3 || body.Record.Vertices.Length != 2 ||
                body.Record.Faces.Where(face => face.SurfaceLabel is CylinderSurfaceRecord).ToArray() is not [{ Loops: [var loop] }] ||
                body.Record.Loops[loop].Trims.Length != 4)
                return false;
            body.Record.ValidateTopology(requireMatchingTrimParameters: true);
            return true;
        }
        catch (Exception error) when (error is JsonException or ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        static bool WritesCarrier(JsonArray rows, string id, string kind) =>
            rows.Any(row => row!["id"]!.GetValue<string>() == id && row["geometry"]!["kind"]!.GetValue<string>() == kind);
    }
}
