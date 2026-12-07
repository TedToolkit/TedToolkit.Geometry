// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic carriers in solidcore-cadir/src/write/geometry.rs.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private readonly record struct CirclePoleCap(JsonObject Geometry, int Rim, bool ReversesRim, int Pole);

    private static CirclePoleCap? TryDescribeCirclePoleCap(BrepRecord record, FaceRecord face, double tolerance)
    {
        if (face.SurfaceLabel is not (SphereSurfaceRecord or ConeSurfaceRecord) || face.Surface is not { } form ||
            face.Loops.Length != 1 || face.ProceduralBlend is not null || face.ScrewSweep is not null)
            return null;
        var trims = record.Loops[face.Loops[0]].Trims;
        if (trims.Length != 4)
            return null;
        for (var i = 0; i < trims.Length; i++)
        {
            if (trims[i].SingularVertex is not int pole)
                continue;
            var firstSide = trims[(i + 1) % 4];
            var rim = trims[(i + 2) % 4];
            var secondSide = trims[(i + 3) % 4];
            if (rim.Edge is not int rimId || firstSide.Edge is not int meridian || meridian == rimId ||
                secondSide.Edge != meridian || firstSide.IsReversed == secondSide.IsReversed ||
                record.Loops.Sum(loop => loop.Trims.Count(trim => trim.Edge == meridian)) != 2)
                return null;
            return DescribeCap(record, face, form, trims[i], firstSide, rim, secondSide,
                pole, rimId, Math.Max(tolerance, face.Tolerance));
        }
        return null;
    }

    private static CirclePoleCap? DescribeCap(BrepRecord record, FaceRecord face, SplineSurfaceRecord form,
        TrimRecord poleTrim, TrimRecord firstSide, TrimRecord rim, TrimRecord secondSide, int poleId, int rimId, double tolerance)
    {
        var frame = face.SurfaceLabel switch
        {
            SphereSurfaceRecord sphere => ReadFrame(sphere.Frame),
            ConeSurfaceRecord cone => ReadFrame(cone.Frame),
            _ => throw new InvalidOperationException(),
        };
        if (ReadCircularRim(record, rimId, frame, tolerance) is not { } rimLocation)
            return null;
        var localPole = frame.ToLocal(Read(record.Vertices[poleId].Point));
        var (radius, height) = rimLocation;
        var geometry = new JsonObject { ["axis"] = Coordinate(Write(frame.ZAxis)), ["ref_direction"] = Coordinate(Write(frame.XAxis)) };
        IBrepFaceLabel label;
        double rimV, poleV, poleHeight, radiusAtRim, speed;
        if (face.SurfaceLabel is SphereSurfaceRecord sphereLabel)
        {
            var r = sphereLabel.Radius;
            label = new SphereFaceLabel(frame, r);
            poleHeight = Math.CopySign(r, localPole.Z);
            poleV = Math.CopySign(Math.PI / 2, localPole.Z);
            rimV = Math.Atan2(height, radius);
            radiusAtRim = r * Math.Cos(rimV);
            speed = 2 * r;
            geometry["kind"] = "sphere";
            geometry["center"] = Coordinate(Write(frame.Origin));
            geometry["radius"] = r;
        }
        else
        {
            var coneLabel = (ConeSurfaceRecord)face.SurfaceLabel!;
            var slope = Math.Tan(coneLabel.HalfAngleRadians);
            if (slope == 0)
                return null;
            label = new ConeFaceLabel(frame, coneLabel.RadiusAtOrigin, coneLabel.HalfAngleRadians);
            poleV = poleHeight = -coneLabel.RadiusAtOrigin / slope;
            rimV = height;
            radiusAtRim = coneLabel.RadiusAtOrigin + slope * rimV;
            speed = Math.Max(2 * radius, double.Hypot(1, slope));
            geometry["kind"] = "cone";
            geometry["origin"] = Coordinate(Write(frame.Origin));
            geometry["radius"] = coneLabel.RadiusAtOrigin;
            geometry["ratio"] = 1;
            geometry["half_angle"] = coneLabel.HalfAngleRadians;
        }
        if (!double.IsFinite(poleV) || poleV == rimV ||
            Math.Abs(radiusAtRim - radius) > tolerance ||
            Read(record.Vertices[poleId].Point).OffsetFrom(frame.Origin.Along(frame.ZAxis, poleHeight)).Length > tolerance)
            return null;

        var canonical = SurfaceSplineForm.Create(label, new(0, Math.Min(poleV, rimV), Math.Tau, Math.Max(poleV, rimV)), tolerance);
        var spline = SurfaceConverter.ReadSpline(form);
        var domain = canonical.ModeledDomain;
        var model = new FaceDomainRecord(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y);
        if ((face.ModeledDomain is { } modeled && modeled != model) || !SameSpline(spline, canonical.Spline))
            return null;

        var poleAtLowV = poleV < rimV;
        var rimStart = new Point2d(poleAtLowV ? domain.Max.X : domain.Min.X, poleAtLowV ? domain.Max.Y : domain.Min.Y);
        var rimEnd = new Point2d(poleAtLowV ? domain.Min.X : domain.Max.X, rimStart.Y);
        var poleAtStart = new Point2d(rimStart.X, poleAtLowV ? domain.Min.Y : domain.Max.Y);
        var poleAtEnd = new Point2d(rimEnd.X, poleAtStart.Y);
        var slack = TrimRoundoff(tolerance, speed);
        if (!MatchesIso(rim, rimStart, rimEnd, slack) || !MatchesIso(secondSide, rimEnd, poleAtEnd, slack) ||
            !MatchesIso(poleTrim, poleAtEnd, poleAtStart, slack) || !MatchesIso(firstSide, poleAtStart, rimStart, slack))
            return null;
        return new(geometry, rimId, rim.IsReversed, poleId);
    }

    private static (double Radius, double Height)? ReadCircularRim(BrepRecord record, int rim, Frame3d frame, double tolerance)
    {
        var edge = record.Edges[rim];
        var width = edge.End - edge.Start;
        if (edge.Curve is not CircleRecord input || edge.StartVertex is not int vertex || edge.EndVertex != vertex ||
            width < SurfaceSplineForm.WholeTurn || width > SurfaceSplineForm.MaximumSingleTurn)
            return null;
        var point = Read(record.Vertices[vertex].Point);
        var local = frame.ToLocal(point);
        var radius = double.Hypot(local.X, local.Y);
        var center = frame.Origin.Along(frame.ZAxis, local.Z);
        var circle = new Circle3d(ReadFrame(input.Center, input.XAxis, input.YAxis), input.Radius);
        if (!(local.X > 0 && radius > tolerance) || Math.Abs(local.Y) > tolerance ||
            center.OffsetFrom(circle.Frame.Origin).Length > tolerance || Math.Abs(circle.Radius - radius) > tolerance ||
            circle.Frame.ZAxis.Cross(frame.ZAxis).Length * circle.Radius > tolerance ||
            circle.Evaluate(edge.Start).OffsetFrom(point).Length > tolerance)
            return null;
        return (radius, local.Z);
    }

    // A rational quarter turn has speed at most twice its radius per chart unit.
    private static double TrimRoundoff(double tolerance, double speed) => Math.Min(1e-10, tolerance / (8 * speed));

    private static bool MatchesIso(TrimRecord trim, Point2d start, Point2d end, double slack)
    {
        if (trim.ParameterInterval.HasValue)
            return false;
        // All controls must follow the same isoparameter, in order. Replacing a
        // curved UV trim by a single circular rim or a pole would change the cap.
        var fixedU = start.X == end.X;
        if (trim.IsReversed)
            (start, end) = (end, start);
        var axis = fixedU ? start.X : start.Y;
        var from = fixedU ? start.Y : start.X;
        var to = fixedU ? end.Y : end.X;
        var (degree, knots, controls) = trim.ParameterCurve switch
        {
            SplineCurve2dRecord spline => (spline.Degree, spline.Knots, spline.Controls.ToArray()),
            HomogeneousSplineCurve2dRecord spline when spline.Controls.All(point => point.Weight > 0) =>
                (spline.Degree, spline.Knots, spline.Controls.Select(point =>
                    new Coordinate2(point.Numerator.X / point.Weight, point.Numerator.Y / point.Weight)).ToArray()),
            _ => default,
        };
        if (degree < 1 || controls is null || knots[degree] != knots[0] || knots[controls.Length] != knots[^1])
            return false;
        for (var i = degree + 1; i < controls.Length; i++)
            if (knots[i] == knots[i - degree])
                return false;
        if (!Near(Along(controls[0]), from) || !Near(Along(controls[^1]), to))
            return false;
        var preceding = from;
        var lower = Math.Min(from, to) - slack;
        var upper = Math.Max(from, to) + slack;
        foreach (var control in controls)
        {
            var along = Along(control);
            if (!(lower <= along && along <= upper) || !Near(axis, fixedU ? control.X : control.Y) ||
                (!Near(preceding, along) && (to > from ? along < preceding : along > preceding)))
                return false;
            preceding = along;
        }
        return true;

        double Along(Coordinate2 point) => fixedU ? point.Y : point.X;
        bool Near(double value, double target) => Math.Abs(value - target) <= slack;
    }
}
