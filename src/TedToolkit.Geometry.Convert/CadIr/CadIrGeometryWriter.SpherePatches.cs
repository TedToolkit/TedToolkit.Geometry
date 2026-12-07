// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the solved sphere and its longitude and latitude in solidcore-cadir/src/write/geometry.rs.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private static AnalyticPatch? ReadSpherePatch(BrepRecord record, double tolerance)
    {
        if (record.Faces is not [var face] ||
            face is not { SurfaceLabel: SphereSurfaceRecord label, Surface: { DegreeU: 2, DegreeV: 2 } source,
                ModeledDomain: { } modeled, Plane: null, ProceduralBlend: null, ScrewSweep: null, Draft: null, Loops: [var loop] } ||
            record.Edges.Length != 4 || record.Vertices.Length != 4 || record.Loops[loop].Trims.Length != 4 ||
            !(label.Radius > 0 && double.IsFinite(label.Radius)))
            return null;

        try
        {
            var spline = SurfaceConverter.ReadSpline(source);
            var domain = new Bounds2d(modeled.UStart, modeled.VStart, modeled.UEnd, modeled.VEnd);
            var latitudeQuarter = spline.DomainV;
            var north = latitudeQuarter == (0d, 1d) && 0 <= domain.Min.Y && domain.Max.Y < 1;
            var south = latitudeQuarter == (-1d, 0d) && -1 < domain.Min.Y && domain.Max.Y <= 0;
            if (!IsSphereLongitudeRange(domain.U) || domain.Min.X != spline.DomainU.Start || domain.Max.X != spline.DomainU.End ||
                !(north || south) || !(domain.Min.Y < domain.Max.Y))
                return null;

            const double quarterTurn = Math.PI / 2;
            var u = new ParameterInterval(domain.Min.X * quarterTurn, domain.Max.X * quarterTurn);
            // Unlike the meridian edge's wrapped circle parameter, the sphere's latitude remains signed.
            var v = new ParameterInterval(ConicSplineForm.AngleAtParameter(domain.Min.Y),
                domain.Max.Y == 0 ? 0 : ConicSplineForm.AngleAtParameter(domain.Max.Y));
            var nearerPole = north ? v.Max : v.Min;
            if (!(v.Min < v.Max && (north ? 0 <= v.Min && v.Max < quarterTurn : -quarterTurn < v.Min && v.Max <= 0) &&
                label.Radius * Math.Cos(nearerPole) > tolerance))
                return null;

            var authored = ReadFrame(label.Frame);
            if (!TryReadWireFrame(authored.Origin, authored.ZAxis, authored.XAxis, out var wireFrame))
                return null;
            var sphere = new SphereFaceLabel(authored, label.Radius);
            var meridianQuarter = new Bounds2d(u.Min, latitudeQuarter.Start * quarterTurn, u.Max, latitudeQuarter.End * quarterTurn);
            if (!SameSpline(spline, SurfaceSplineForm.Create(sphere, meridianQuarter).Spline))
                return null;

            var reach = Math.Min(tolerance / 8, 1e-9);
            var wire = SurfaceSplineForm.Create(sphere with { Frame = wireFrame }, meridianQuarter).Spline;
            if (!ProvesPatchFrame(spline, wire, reach / 2) || ReadPatchTrims(record.Loops[loop].Trims, domain) is not { } trims)
                return null;

            var sides = new Dictionary<int, AnalyticPatchSide>(4);
            for (var i = 0; i < trims.Length; i++)
            {
                var (edgeId, trim) = trims[i];
                var alongU = (i & 1) == 0;
                var high = i is 1 or 2;
                var originalRange = alongU ? domain.U : domain.V;
                var fixedParameter = alongU ? (high ? domain.Max.Y : domain.Min.Y) : (high ? domain.Max.X : domain.Min.X);
                var angular = alongU ? u : v;
                var fixedAngle = alongU ? (high ? v.Max : v.Min) : (high ? u.Max : u.Min);
                var expected = alongU ? spline.CreateIsoCurveAtV(fixedParameter, originalRange) :
                    spline.CreateIsoCurveAtU(fixedParameter, originalRange);
                var edge = record.Edges[edgeId];
                var section = SphereBoundarySection(wireFrame, label.Radius, fixedAngle, alongU);
                if (!MatchesPatchEdge(edge, expected, originalRange) ||
                    !TryWritePatchCircle(section, reach / 2, out var carrier, out var circle) ||
                    !ProvesSphereBoundary(expected, originalRange, circle, angular, reach) ||
                    !PatchEdgeEndsMatch(record, edge, expected, originalRange, circle.Evaluate(angular.Min), circle.Evaluate(angular.Max), reach))
                    return null;

                var start = alongU ? new Coordinate2(u.Min, fixedAngle) : new(fixedAngle, v.Min);
                var end = alongU ? new Coordinate2(u.Max, fixedAngle) : new(fixedAngle, v.Max);
                var angularEdge = edge with { Curve = carrier, Start = angular.Min, End = angular.Max };
                var angularTrim = trim with { ParameterCurve = new SplineCurve2dRecord(1, [start, end], LinearKnots(angular)) };
                if (!sides.TryAdd(edgeId, new(angularEdge, angularTrim)))
                    return null;
            }

            return new(() => new JsonObject
            {
                ["kind"] = "sphere", ["center"] = Coordinate(Write(authored.Origin)), ["axis"] = Coordinate(Write(authored.ZAxis)),
                ["ref_direction"] = Coordinate(Write(authored.XAxis)), ["radius"] = label.Radius,
            }, typeof(SphereSurfaceRecord), sides);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool IsSphereLongitudeRange(ParameterInterval range) => IsSingleQuarter(range) ||
        range.Min is 0 or 1 && range.Max == range.Min + 2;

    private static PatchCircleSection SphereBoundarySection(Frame3d frame, double radius, double angle, bool alongU)
    {
        var (sine, cosine) = Math.SinCos(angle);
        if (alongU)
            return new(frame.Origin.Along(frame.ZAxis, radius * sine), frame.XAxis, frame.YAxis, radius * cosine);

        var radial = frame.XAxis.Scale(cosine).Add(frame.YAxis.Scale(sine));
        return new(frame.Origin, radial, frame.ZAxis, radius);
    }

    private static bool ProvesSphereBoundary(BSplineCurve authored, ParameterInterval original, Circle3d written,
        ParameterInterval angular, double reach)
    {
        // A latitude section can have all its weights scaled by the meridian evaluation.
        // Compare the rational Bézier spans geometrically over the complete paired intervals.
        var (circle, modeled) = ConicSplineForm.Create(written, angular.Min, angular.Max);
        if (!circle.TryToBSplineCurve(out var spline))
            return false;
        if (original.Length != 2)
            return ProvesSpan(spline, original, modeled);
        if (!original.HasSameBounds(modeled))
            return false;

        // Split at the shared longitude knot to use the tight single-span bound on both quarters.
        var join = original.Min + 1;
        ParameterInterval first = new(original.Min, join);
        ParameterInterval last = new(join, original.Max);
        return ProvesSpan(spline, first, first) && ProvesSpan(spline, last, last);

        bool ProvesSpan(BSplineCurve encoded, ParameterInterval source, ParameterInterval target) =>
            authored.TryBoundCorrespondenceGap(source, encoded, target, out var bound) && bound <= reach;
    }
}
