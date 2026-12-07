// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cylinder and cone carriers and their axial parameters in solidcore-cadir/src/write/geometry.rs.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private static AnalyticPatch? ReadCircularRuledPatch(BrepRecord record, double tolerance)
    {
        if (record.Faces is not [var face] ||
            face is not { Surface: { DegreeU: 2, DegreeV: 1 } source,
                Plane: null, ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loop] } ||
            record.Edges.Length != 4 || record.Vertices.Length != 4 || record.Loops[loop].Trims.Length != 4)
            return null;

        var (frame, radiusAtOrigin, halfAngle) = face.SurfaceLabel switch
        {
            ConeSurfaceRecord cone when Math.Abs(cone.HalfAngleRadians) is > 0 and < Math.PI / 2 =>
                (cone.Frame, cone.RadiusAtOrigin, (double?)cone.HalfAngleRadians),
            CylinderSurfaceRecord cylinder => (cylinder.Frame, cylinder.Radius, (double?)null),
            _ => default,
        };
        if (!(radiusAtOrigin > 0))
            return null;

        try
        {
            var spline = SurfaceConverter.ReadSpline(source);
            var domain = new Bounds2d(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);
            var modeled = new FaceDomainRecord(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y);
            if ((face.ModeledDomain is { } explicitDomain && explicitDomain != modeled) || !IsCircularRuledPatchRange(domain.U))
                return null;

            var u = new ParameterInterval(domain.Min.X * (Math.PI / 2), domain.Max.X * (Math.PI / 2));
            var slope = halfAngle is { } angle ? Math.Tan(angle) : 0;
            var lowerRadius = radiusAtOrigin + domain.Min.Y * slope;
            var upperRadius = radiusAtOrigin + domain.Max.Y * slope;
            if (!(lowerRadius > tolerance && upperRadius > tolerance && double.IsFinite(lowerRadius) && double.IsFinite(upperRadius)))
                return null;

            var authored = ReadFrame(frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wireFrame))
                return null;
            var canonical = SurfaceSplineForm.Create(MakeLabel(authored), new(u, domain.V));
            if (canonical.ModeledDomain != domain || !SameSpline(spline, canonical.Spline))
                return null;

            var reach = Math.Min(tolerance / 8, 1e-9);
            var wireForm = SurfaceSplineForm.Create(MakeLabel(wireFrame), new(u, domain.V));
            if (wireForm.ModeledDomain != domain || !ProvesPatchFrame(spline, wireForm.Spline, reach / 2) ||
                ReadPatchTrims(record.Loops[loop].Trims, domain) is not { } trims)
                return null;

            var sides = new Dictionary<int, AnalyticPatchSide>(4);
            for (var i = 0; i < trims.Length; i++)
            {
                var (edgeId, trim) = trims[i];
                var edge = record.Edges[edgeId];
                var high = i is 1 or 2;
                if ((i & 1) == 0)
                {
                    var v = high ? domain.Max.Y : domain.Min.Y;
                    var radius = high ? upperRadius : lowerRadius;
                    var expected = spline.CreateIsoCurveAtV(v);
                    var section = new PatchCircleSection(wireFrame.Origin.Along(wireFrame.ZAxis, v), wireFrame.XAxis,
                        wireFrame.YAxis, radius);
                    if (!MatchesPatchEdge(edge, expected, domain.U) ||
                        !TryWritePatchCircle(section, reach / 2, out var carrier, out var circle) ||
                        !ProvesCircularRim(expected, circle, u, reach) ||
                        !PatchEdgeEndsMatch(record, edge, expected, domain.U, circle.Evaluate(u.Min), circle.Evaluate(u.Max), reach) ||
                        !sides.TryAdd(edgeId, new(edge with { Curve = carrier, Start = u.Min, End = u.Max },
                            trim with { ParameterCurve = new SplineCurve2dRecord(1, [new(u.Min, v), new(u.Max, v)], LinearKnots(u)) })))
                        return null;
                }
                else
                {
                    var modeledU = high ? domain.Max.X : domain.Min.X;
                    var fixedU = high ? u.Max : u.Min;
                    var expected = spline.CreateIsoCurveAtU(modeledU);
                    var wire = wireForm.Spline.CreateIsoCurveAtU(modeledU);
                    if (!MatchesPatchEdge(edge, expected, domain.V) ||
                        !TryWriteCircularRuling(wire, reach / 2, out var carrier, out var start, out var end) ||
                        !PatchEdgeEndsMatch(record, edge, expected, domain.V, start, end, reach) ||
                        !sides.TryAdd(edgeId, new(edge with { Curve = carrier, Start = 0, End = 1 }, trim with
                        {
                            // The wire line parameter is distance. Its UV points still carry axial height.
                            ParameterCurve = new SplineCurve2dRecord(1, [new(fixedU, domain.Min.Y), new(fixedU, domain.Max.Y)],
                                LinearKnots(new(0, 1))),
                        })))
                        return null;
                }
            }

            return new(WriteSurface, halfAngle.HasValue ? typeof(ConeSurfaceRecord) : typeof(CylinderSurfaceRecord), sides);

            IBrepFaceLabel MakeLabel(Frame3d placement) => halfAngle is { } semiAngle
                ? new ConeFaceLabel(placement, radiusAtOrigin, semiAngle)
                : new CylinderFaceLabel(placement, radiusAtOrigin);

            JsonObject WriteSurface()
            {
                var geometry = new JsonObject
                {
                    ["kind"] = halfAngle.HasValue ? "cone" : "cylinder", ["origin"] = Coordinate(Write(authored.Origin)),
                    ["axis"] = Coordinate(Write(authored.ZAxis)), ["ref_direction"] = Coordinate(Write(authored.XAxis)),
                    ["radius"] = radiusAtOrigin,
                };
                if (halfAngle is { } semiAngle)
                {
                    geometry["ratio"] = 1;
                    geometry["half_angle"] = semiAngle;
                }
                return geometry;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool IsCircularRuledPatchRange(ParameterInterval range) => IsSingleQuarter(range) ||
        range.Min is 0 or 1 && range.Max == range.Min + 2;

    private static bool ProvesCircularRim(BSplineCurve authored, Circle3d written, ParameterInterval angular, double reach)
    {
        // Both conics use the same rational quarter-arc basis. Check all controls, including
        // the join between quarters, for differences from the encoded circle placement.
        var (form, interval) = ConicSplineForm.Create(written, angular.Min, angular.Max);
        if (interval.Min != authored.DomainStart || interval.Max != authored.DomainEnd ||
            !form.TryToBSplineCurve(out var spline) || authored.Degree != spline.Degree ||
            !authored.Knots.SequenceEqual(spline.Knots) || !authored.Weights.SequenceEqual(spline.Weights) ||
            authored.ControlPoints.Length != spline.ControlPoints.Length)
            return false;

        for (var i = 0; i < authored.ControlPoints.Length; i++)
            if (!(BoundDistance(authored.ControlPoints[i], spline.ControlPoints[i]) <= reach))
                return false;
        return true;
    }

    private static bool TryWriteCircularRuling(BSplineCurve wire, double reach, out SegmentRecord carrier,
        out Point3d start, out Point3d end)
    {
        carrier = null!;
        start = end = default;
        if (wire is not { Degree: 1, IsClamped: true } || wire.ControlPoints is not [var first, var last] ||
            !(wire.Weights.IsEmpty || (wire.Weights.Length == 2 && wire.Weights[0] == wire.Weights[1])))
            return false;

        var offset = last.OffsetFrom(first);
        var length = offset.Length;
        if (!(length > 0 && double.IsFinite(length)))
            return false;

        // WriteCurve(SegmentRecord) divides each component by the length. The reader keeps
        // that direction and rebuilds the line's endpoints using the distance-valued range.
        var direction = new Vector3d(offset.X / length, offset.Y / length, offset.Z / length);
        end = first.Along(direction, length);
        if (!(Math.Abs(direction.Length - 1) <= 1e-12 && end.IsFinite && end != first && BoundDistance(last, end) <= reach))
            return false;

        start = first;
        carrier = new(Write(first), Write(last));
        return true;
    }
}
