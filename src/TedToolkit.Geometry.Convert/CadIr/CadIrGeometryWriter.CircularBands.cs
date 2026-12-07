// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic carriers in solidcore-cadir/src/write/geometry.rs.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private readonly record struct CircularBand(JsonObject Geometry, TrimRecord Lower, TrimRecord Upper);

    private static CircularBand? TryDescribeCircularBand(BrepRecord record, FaceRecord face, double tolerance)
    {
        if (face.Surface is not { } form || face.Loops.Length != 1 ||
            face.ProceduralBlend is not null || face.ScrewSweep is not null)
            return null;
        var label = face.SurfaceLabel switch
        {
            CylinderSurfaceRecord cylinder => (IBrepFaceLabel)new CylinderFaceLabel(ReadFrame(cylinder.Frame), cylinder.Radius),
            ConeSurfaceRecord cone => new ConeFaceLabel(ReadFrame(cone.Frame), cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => null,
        };
        if (label is null)
            return null;
        var trims = record.Loops[face.Loops[0]].Trims;
        if (trims.Length != 4 || trims.Any(trim => !trim.Edge.HasValue))
            return null;

        var seam = trims[0].Edge == trims[2].Edge ? 0 : 1;
        if (trims[seam].Edge != trims[(seam + 2) % 4].Edge ||
            trims[seam].IsReversed == trims[(seam + 2) % 4].IsReversed ||
            record.Loops.Sum(loop => loop.Trims.Count(trim => trim.Edge == trims[seam].Edge)) != 2)
            return null;

        var (frame, radius, slope) = label switch
        {
            CylinderFaceLabel cylinder => (cylinder.Frame, cylinder.Radius, 0d),
            ConeFaceLabel cone => (cone.Frame, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)),
            _ => throw new InvalidOperationException(),
        };
        var firstIndex = (seam + 1) % 4;
        var secondIndex = (seam + 3) % 4;
        var allowed = Math.Max(tolerance, face.Tolerance);
        if (ReadCircularRim(record, trims[firstIndex].Edge!.Value, frame, allowed) is not { } first ||
            ReadCircularRim(record, trims[secondIndex].Edge!.Value, frame, allowed) is not { } second ||
            first.Height == second.Height)
            return null;
        var (lower, upper) = first.Height < second.Height ? (first, second) : (second, first);
        if (first.Height > second.Height)
            (firstIndex, secondIndex) = (secondIndex, firstIndex);
        var lowerRadius = radius + slope * lower.Height;
        var upperRadius = radius + slope * upper.Height;
        if (Math.Abs(lowerRadius - lower.Radius) > allowed || Math.Abs(upperRadius - upper.Radius) > allowed)
            return null;

        var canonical = SurfaceSplineForm.Create(label, new(0, lower.Height, Math.Tau, upper.Height), allowed);
        var domain = canonical.ModeledDomain;
        var model = new FaceDomainRecord(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y);
        if ((face.ModeledDomain is { } modeled && modeled != model) || !SameSpline(SurfaceConverter.ReadSpline(form), canonical.Spline))
            return null;
        var lowStart = domain.Min;
        var lowEnd = new Point2d(domain.Max.X, domain.Min.Y);
        var highStart = domain.Max;
        var highEnd = new Point2d(domain.Min.X, domain.Max.Y);
        var slack = TrimRoundoff(allowed, Math.Max(2 * Math.Max(lowerRadius, upperRadius), double.Hypot(1, slope)));
        if (!MatchesIso(trims[firstIndex], lowStart, lowEnd, slack) ||
            !MatchesIso(trims[(firstIndex + 1) % 4], lowEnd, highStart, slack) ||
            !MatchesIso(trims[secondIndex], highStart, highEnd, slack) ||
            !MatchesIso(trims[(secondIndex + 1) % 4], highEnd, lowStart, slack))
            return null;

        var geometry = new JsonObject
        {
            ["origin"] = Coordinate(Write(frame.Origin)), ["axis"] = Coordinate(Write(frame.ZAxis)),
            ["ref_direction"] = Coordinate(Write(frame.XAxis)), ["radius"] = radius,
        };
        if (label is ConeFaceLabel conical)
        {
            geometry["kind"] = "cone";
            geometry["ratio"] = 1;
            geometry["half_angle"] = conical.HalfAngleRadians;
        }
        else
            geometry["kind"] = "cylinder";
        return new(geometry, trims[firstIndex], trims[secondIndex]);
    }
}
