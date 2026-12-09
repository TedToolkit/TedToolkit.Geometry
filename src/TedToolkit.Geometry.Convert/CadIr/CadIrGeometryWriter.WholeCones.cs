// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore-cadir/src/write/geometry.rs::surface for complete capped cones and frustums.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private sealed record WholeCone(int Face, Frame3d Frame, double Radius, double HalfAngle, TrimRecord?[] Trims, bool HasApex)
    {
        internal JsonObject WriteSurface() => new()
        {
            ["kind"] = "cone", ["origin"] = Coordinate(Write(Frame.Origin)), ["axis"] = Coordinate(Write(Frame.ZAxis)),
            ["ref_direction"] = Coordinate(Write(Frame.XAxis)), ["radius"] = Radius, ["ratio"] = 1, ["half_angle"] = HalfAngle,
        };
    }

    private static WholeCone? ReadWholeCone(BrepRecord record, int shell, double tolerance)
    {
        if (record.Faces.Length == 3)
            return ReadWholeFrustum(record, shell, tolerance);
        if (record.Faces.Length != 2 || record.Edges.Length != 2 || record.Vertices.Length != 2 || record.Loops.Length != 2 ||
            record.Shells[shell] is not { Faces: [var first, var second], WireEdges.IsEmpty: true, Vertex: null })
            return null;
        var (wall, cap) = record.Faces[first.Face].SurfaceLabel is ConeSurfaceRecord ? (first, second) : (second, first);
        if (record.Faces[wall.Face] is not { SurfaceLabel: ConeSurfaceRecord label, Surface: { DegreeU: 2, DegreeV: 1 } form,
                Plane: null, ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loop] } face ||
            record.Faces[cap.Face] is not { SurfaceLabel: null, ProceduralBlend: null, ScrewSweep: null, Draft: null,
                Loops: [var capLoop] } baseFace ||
            record.Loops[loop] is not { Vertex: null, Trims: [var bottom, var right, var top, var left] } ||
            bottom.Edge is not int rim || right.Edge is not int seam || rim == seam || left.Edge != seam ||
            top is not { Edge: null, SingularVertex: int apex, IsReversed: false, ParameterInterval: null, ParameterCurve: SegmentRecord tip } ||
            record.Loops[capLoop] is not { Vertex: null, Trims: [{ Edge: int capRim, SingularVertex: null }] } || capRim != rim)
            return null;

        try
        {
            var authored = ReadFrame(label.Frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wire))
                return null;
            var source = SurfaceConverter.ReadSpline(form);
            var (u0, u1) = source.DomainU;
            var (v0, height) = source.DomainV;
            var radius = label.RadiusAtOrigin;
            if (u0 != 0 || v0 != 0 || !(radius > 0 && label.HalfAngleRadians < 0) ||
                label.HalfAngleRadians != Math.Atan2(-radius, height) ||
                face.ModeledDomain is { } domain && domain != new FaceDomainRecord(u0, v0, u1, height))
                return null;

            var budget = Math.Min(Math.Min(tolerance, ReadBodyTolerance(record)) / 8, 1e-9) / 4;
            // The cone's local controls lie inside the corresponding cylinder's construction bound.
            if (!ProvesWholeCylinderPrecision(wire, radius, height, budget) ||
                !ProvesWholeCylinderCap(baseFace, wire, 0, budget))
                return null;
            var slope = Math.Tan(label.HalfAngleRadians);
            var tipRadius = ((RoundedInterval)radius).TightAdd(((RoundedInterval)slope).TightMultiply(height));
            if (!(tipRadius.Magnitude <= budget))
                return null;

            var canonical = SurfaceOfRevolution3d.CreateCone(authored, radius, 0, height).ToBSplineSurface();
            var wireNet = SurfaceOfRevolution3d.CreateCone(wire, radius, 0, height).ToBSplineSurface();
            if (!SameSpline(source, canonical) || !ProvesPatchFrame(source, wireNet, budget))
                return null;

            var meridian = record.Edges[seam];
            ParameterInterval orbit = new(u0, u1);
            if (!MatchesWholeCylinderRim(record.Edges[rim], source.CreateIsoCurveAtV(v0), orbit, out var baseVertex) ||
                baseVertex == apex ||
                meridian is not { Curve: SegmentRecord segment, CurveLabel: null, Start: 0, End: 1 } ||
                meridian.StartVertex != baseVertex || meridian.EndVertex != apex ||
                segment.Start != record.Vertices[baseVertex].Point || segment.End != record.Vertices[apex].Point ||
                !ProvesWholeCylinderVertex(Read(segment.Start), wire, radius, v0, budget) ||
                !ProvesWholeCylinderVertex(Read(segment.End), wire, 0, height, budget))
                return null;

            if (!MatchesWholeCylinderTrim(bottom, new(u0, v0), new(u1, v0), orbit, reversed: false) ||
                !MatchesWholeCylinderTrim(right, new(u1, v0), new(u1, height), new(0, 1), reversed: false) ||
                tip.Start != new Coordinate3(u1, height, 0) || tip.End != new Coordinate3(u0, height, 0) ||
                !MatchesWholeCylinderTrim(left, new(u0, v0), new(u0, height), new(0, 1), reversed: true))
                return null;

            // Keep the rim in its spline time for both incident faces. The nonlinear wall
            // trim is implicit, and each instance of the linear meridian has its own angular side.
            return new(wall.Face, authored, radius, label.HalfAngleRadians,
                [null, AngularMeridian(right, Math.Tau, v0, height), null, AngularMeridian(left, 0, v0, height)], HasApex: true);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static WholeCone? ReadWholeFrustum(BrepRecord record, int shell, double tolerance)
    {
        if (record.Edges.Length != 3 || record.Vertices.Length != 2 || record.Loops.Length != 3 ||
            record.Shells[shell] is not { Faces: [_, _, _], WireEdges.IsEmpty: true, Vertex: null })
            return null;
        var walls = record.Shells[shell].Faces.Where(use => record.Faces[use.Face].SurfaceLabel is ConeSurfaceRecord).ToArray();
        if (walls is not [var wall] ||
            record.Faces[wall.Face] is not { SurfaceLabel: ConeSurfaceRecord label, Surface: { DegreeU: 2, DegreeV: 1 } form,
                Plane: null, ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loop] } face ||
            record.Loops[loop] is not { Vertex: null, Trims: [var bottom, var right, var top, var left] } ||
            bottom.Edge is not int lowerRim || top.Edge is not int upperRim || right.Edge is not int seam ||
            left.Edge != seam || lowerRim == upperRim || lowerRim == seam || upperRim == seam ||
            record.Shells[shell].Faces.Any(use => use.Face != wall.Face && record.Faces[use.Face].SurfaceLabel is not null))
            return null;

        try
        {
            var authored = ReadFrame(label.Frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wire))
                return null;
            var source = SurfaceConverter.ReadSpline(form);
            var (u0, u1) = source.DomainU;
            var (v0, height) = source.DomainV;
            var radius = label.RadiusAtOrigin;
            var slope = Math.Tan(label.HalfAngleRadians);
            if (u0 != 0 || v0 != 0 || u1 != 1 || !(radius > 0) || source.ControlPoints.Length != 18 ||
                face.ModeledDomain is { } domain && domain != new FaceDomainRecord(u0, v0, u1, height))
                return null;

            var budget = Math.Min(Math.Min(tolerance, ReadBodyTolerance(record)) / 8, 1e-9) / 4;
            var wireTopRadius = ((RoundedInterval)radius).TightAdd(((RoundedInterval)slope).TightMultiply(height));
            var upper = source.CreateIsoCurveAtV(height);
            if (!(wireTopRadius.Low > 0) || upper.ControlPoints.Length != 9 ||
                ReadAuthoredTopRadius() is not { } topRadius ||
                !ProvesWholeCylinderPrecision(wire, Math.Max(radius, topRadius), height, budget) ||
                !HasCylinderCaps(record, shell, wall.Face, lowerRim, upperRim, wire, height, budget))
                return null;

            var wireNet = SurfaceOfRevolution3d.CreateCone(wire, radius, topRadius, height).ToBSplineSurface();
            if (!ProvesPatchFrame(source, wireNet, budget))
                return null;

            ParameterInterval orbit = new(u0, u1);
            var meridian = record.Edges[seam];
            if (!MatchesWholeCylinderRim(record.Edges[lowerRim], source.CreateIsoCurveAtV(v0), orbit, out var low) ||
                !MatchesWholeCylinderRim(record.Edges[upperRim], upper, orbit, out var high) || low == high ||
                meridian is not { Curve: SegmentRecord segment, CurveLabel: null, Start: 0, End: 1 } ||
                meridian.StartVertex != low || meridian.EndVertex != high ||
                segment.Start != record.Vertices[low].Point || segment.End != record.Vertices[high].Point ||
                !ProvesWholeCylinderVertex(Read(segment.Start), wire, radius, v0, budget) ||
                !ProvesWholeCylinderVertex(Read(segment.End), wire, topRadius, height, budget))
                return null;

            if (!MatchesWholeCylinderTrim(bottom, new(u0, v0), new(u1, v0), orbit, reversed: false) ||
                !MatchesWholeCylinderTrim(top, new(u0, height), new(u1, height), orbit, reversed: true) ||
                !MatchesWholeCylinderTrim(right, new(u1, v0), new(u1, height), new(0, 1), reversed: false) ||
                !MatchesWholeCylinderTrim(left, new(u0, v0), new(u0, height), new(0, 1), reversed: true))
                return null;

            // The rational rim clock requires an implicit angular wall pcurve. The two affine
            // meridian occurrences retain their distinct angular sides and the spatial edge clock.
            return new(wall.Face, authored, radius, label.HalfAngleRadians,
                [null, AngularMeridian(right, Math.Tau, v0, height), null, AngularMeridian(left, 0, v0, height)], HasApex: false);

            double? ReadAuthoredTopRadius()
            {
                // The opposite quarter controls give a diameter estimate. The tangent from the
                // signed wire angle gives a second estimate and can round differently near cancellation.
                var diameter = upper.ControlPoints[0].OffsetFrom(upper.ControlPoints[4]).Length;
                var estimated = diameter / 2;
                var fromAngle = Math.FusedMultiplyAdd(slope, height, radius);
                // A candidate is accepted only if it exactly regenerates the authored net and
                // its analytic wire radius stays inside the independently bounded reach.
                return FindNearby(estimated) ?? (fromAngle == estimated ? null : FindNearby(fromAngle));
            }

            double? FindNearby(double estimate)
            {
                if (Matches(estimate))
                    return estimate;
                var below = estimate;
                var above = estimate;
                for (var i = 0; i < 2; i++)
                {
                    below = Math.BitDecrement(below);
                    above = Math.BitIncrement(above);
                    if (Matches(below))
                        return below;
                    if (Matches(above))
                        return above;
                }
                return null;
            }

            bool Matches(double candidate) =>
                candidate > 0 && double.IsFinite(candidate) && candidate != radius &&
                label.HalfAngleRadians == Math.Atan2(candidate - radius, height) &&
                wireTopRadius.TightSubtract(candidate).Magnitude <= budget &&
                SameSpline(source, SurfaceOfRevolution3d.CreateCone(authored, radius, candidate, height).ToBSplineSurface());
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool ReadsWholeCone(BrepRecord record, string prefix, double tolerance,
        ImmutableArray<ImmutableArray<int>> regions, string? name, WholeCone cone)
    {
        try
        {
            var trial = new DocumentWriter(tolerance);
            new BodyWriter(record, prefix, null, trial, null, wholeCone: cone).Append(regions, "solid", name);
            var result = CadIrGeometryReader.ReadBodies(trial.Serialize());
            var faceAndEdgeCount = cone.HasApex ? 2 : 3;
            if (!result.Failures.IsEmpty || result.Regions is not [var body] ||
                body.Record.Faces.Length != faceAndEdgeCount || body.Record.Edges.Length != faceAndEdgeCount || body.Record.Vertices.Length != 2 ||
                body.Record.Faces.Where(face => face.SurfaceLabel is ConeSurfaceRecord).ToArray() is not [{ Loops: [var loop] }])
                return false;
            var trims = body.Record.Loops[loop].Trims;
            if (trims.Length != 4 || trims.Count(trim => trim.SingularVertex.HasValue) != (cone.HasApex ? 1 : 0))
                return false;
            body.Record.ValidateTopology(requireMatchingTrimParameters: true);
            if (cone.HasApex)
                return true;
            // The analytic trial must also retain the exact cap-to-meridian junctions on both rims.
            var decoded = BrepConverter.ToKernel(body.Record);
            return decoded.IsManifoldSolid && decoded.CheckBrep(BrepValidationLevel.Full).IsValid;
        }
        catch (Exception error) when (error is JsonException or ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }
    }
}
