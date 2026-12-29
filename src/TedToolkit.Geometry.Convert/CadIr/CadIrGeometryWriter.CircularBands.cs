// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic carriers in solidcore-cadir/src/write/geometry.rs.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private readonly record struct CircularBand(JsonObject Geometry, TrimRecord Lower, TrimRecord Upper);

    private static CircularBand? TryDescribeCircularBand(BrepRecord record, FaceRecord face, double tolerance, bool stored = false)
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

        var support = SurfaceConverter.ReadSpline(form);
        var heights = new ParameterInterval(lower.Height, upper.Height);
        if (stored)
        {
            // STEP computes a conservative extent around the projected rims.
            // Recreate the exact net on that original knot interval. The rims
            // themselves may differ from its ends only by trim roundoff.
            var reach = TrimRoundoff(allowed, double.Hypot(1, slope));
            if (!(Math.Abs(support.DomainV.Start - lower.Height) <= reach &&
                  Math.Abs(support.DomainV.End - upper.Height) <= reach))
                return null;
            heights = new(support.DomainV.Start, support.DomainV.End);
        }
        var canonical = SurfaceSplineForm.Create(label, new(0, heights.Min, Math.Tau, heights.Max), allowed);
        var domain = canonical.ModeledDomain;
        var model = new FaceDomainRecord(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y);
        if ((face.ModeledDomain is { } modeled && modeled != model) || !SameSpline(support, canonical.Spline))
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

    // solidcore-cadir/src/write.rs::carrier and named_interval. The record's
    // clock is in spline quarters. The wire carries complete circles in
    // radians with no UV on the analytic wall. Neither rim can be promoted
    // independently: retain the original chart if either proof fails.
    private static CircularBand? ReadStoredConeBand(BrepRecord record, double tolerance)
    {
        if (record.Faces is not [{ SurfaceLabel: ConeSurfaceRecord authored } wall] ||
            record.Edges.Length != 3 || record.Vertices.Length != 2 || record.Loops.Length != 1)
            return null;

        var edges = record.Edges.ToBuilder();
        var count = 0;
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = edges[i];
            if (edge.CurveLabel is not CircleRecord circle)
                continue;
            if (edge.StartVertex is not int vertex || edge.EndVertex != vertex ||
                edge.Curve is not HomogeneousSplineCurveRecord { Degree: 2, Controls.Length: 9 } ||
                edge.End - edge.Start != 4 || edge.Start != Math.Truncate(edge.Start))
                return null;

            var frame = ReadFrame(circle.Center, circle.XAxis, circle.YAxis);
            if (frame.ZAxis.Dot(ReadFrame(authored.Frame).ZAxis) <= 0)
                return null;
            var local = frame.ToLocal(Read(record.Vertices[vertex].Point));
            var angle = Math.Atan2(local.Y, local.X);
            // This temporary view is for the full band and isotrim checks only.
            // The real writer receives the original carrier and proves its sweep.
            edges[i] = edge with { Curve = circle, CurveLabel = null, Start = angle, End = angle + Math.Tau };
            count++;
        }
        return count == 2 ? TryDescribeCircularBand(record with { Edges = edges.ToImmutable() }, wall, tolerance, stored: true) : null;
    }

    private static bool ReadsStoredConeBand(BrepRecord record, string prefix, double tolerance,
        ImmutableArray<ImmutableArray<int>> regions, string? name, CircularBand band)
    {
        try
        {
            var trial = new DocumentWriter(tolerance);
            // JSON nodes have one owner. Keep the final surface detached while probing.
            var probe = band with { Geometry = (JsonObject)band.Geometry.DeepClone() };
            new BodyWriter(record, prefix, null, trial, null, storedBand: probe).Append(regions, "sheet", name);
            // TryWriteNamedCircle proves the homogeneous sweep, both end
            // points and the full radial and plane enclosures on each rim.
            if (trial.Curves.Count != 2 || trial.Curves.Any(row => row!["geometry"]!["kind"]!.GetValue<string>() != "circle"))
                return false;
            var read = CadIrGeometryReader.ReadBodies(trial.Serialize());
            if (!read.Failures.IsEmpty || read.Regions is not [var region] ||
                region.Record.Faces is not [{ SurfaceLabel: ConeSurfaceRecord cone, Loops: [var loop] }] ||
                cone.HalfAngleRadians != ((ConeSurfaceRecord)record.Faces[0].SurfaceLabel!).HalfAngleRadians ||
                region.Record.Vertices.Length != 2 || region.Record.Edges.Length != 3 ||
                region.Record.Loops[loop].Trims.Length != 4)
                return false;
            region.Record.ValidateTopology(requireMatchingTrimParameters: true);
            return true;
        }
        catch (Exception error) when (error is JsonException or ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }
    }
}
