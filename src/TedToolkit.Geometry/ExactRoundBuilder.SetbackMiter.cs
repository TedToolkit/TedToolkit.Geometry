// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the round/round and round/side-face intersections in blend/fillet_geom/p4.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed record SetbackTrimTrace(BSplineCurve Curve, BSplineCurve2d FirstTrim, BSplineCurve2d SecondTrim);
internal sealed record SetbackMiter(BSplineSurface CircularChart, SetbackTrimTrace BetweenRounds, SetbackTrimTrace AlongWall);

public static partial class ExactRoundBuilder
{
    internal static bool TryReadMixedSetbackMiter(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> selected,
        int straightIndex, int circularIndex, SetbackPreparation prepared, double tolerance,
        [NotNullWhen(true)] out SetbackMiter? miter)
    {
        miter = null;
        if (selected.Length != prepared.Rounds.Length || (uint)straightIndex >= selected.Length || (uint)circularIndex >= selected.Length ||
            !TryReadMixedSetbackSection(body, corner, selected[straightIndex].Edge, selected[circularIndex].Edge,
                prepared.RoundLabels[straightIndex], prepared.RoundLabels[circularIndex],
                prepared.Faces, prepared.FaceIds, tolerance, out var section))
            return false;
        try
        {
            var straightChart = prepared.Rounds[straightIndex].Surface;
            var circularChart = prepared.Rounds[circularIndex].Surface;
            var wallChart = body.GetFace(section.Wall).Surface;
            // Continue the final rational span to cover the miter while
            // preserving the parameters on the original chart.
            var middle = double.Lerp(circularChart.DomainV.Start, circularChart.DomainV.End, .5);
            var rail = circularChart.CreateIsoCurveAtV(middle);
            var interval = rail.ExtendByDistance(section.ContinuationDistance + 8 * tolerance, CurveEnd.End).DomainEnd;
            circularChart = circularChart.ExtendToParameter(interval, SurfaceParameterAxis.U);
            if (!TryFitSetbackTrim(section.BetweenRounds, straightChart, circularChart, tolerance, out var between) ||
                !TryFitSetbackTrim(section.AlongWall, wallChart, circularChart, tolerance, out var onWall))
                return false;
            miter = new(circularChart, between, onWall);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadMixedSetbackSection(Brep body, BrepVertexId corner, BrepEdgeId straightId, BrepEdgeId circularId,
        IBrepFaceLabel? straightLabel, IBrepFaceLabel? circularLabel, ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<BrepFaceId> faceIds,
        double tolerance, out SetbackMiterSection section)
    {
        section = default;
        if (straightLabel is not CylinderFaceLabel straight || circularLabel is not TorusFaceLabel circular ||
            !TryReadSector(body, straightId, out var straightSector) ||
            !TryReadSector(body, circularId, out var circularSector) ||
            !TryCommonFace(straightSector, circularSector, out var sharedId))
            return false;

        var straightGuide = body.GetEdge(straightId);
        var circularGuide = body.GetEdge(circularId);
        var remote = straightGuide.StartVertex == corner ? straightGuide.EndVertex : straightGuide.StartVertex;
        if (!remote.HasValue || remote.Value == corner || !Touches(straightGuide, corner) ||
            !Touches(circularGuide, corner) || !Touches(circularGuide, remote.Value))
            return false;

        var wallId = straightSector.Other(sharedId);
        var sharedIndex = faceIds.IndexOf(sharedId);
        var wallIndex = faceIds.IndexOf(wallId);
        if (sharedIndex < 0 || wallIndex < 0 || faces[sharedIndex].Surface is not PlanarSurface3d shared ||
            faces[wallIndex].Surface is not PlanarSurface3d wall)
            return false;
        var r = straight.Radius;
        var s = circular.MinorRadius;
        var major = circular.MajorRadius;
        var along = straight.Frame.ZAxis;
        var far = body.GetVertex(remote.Value).Point;
        if (!(tolerance > 0 && double.IsFinite(tolerance) && r > tolerance && s - r > tolerance && major > tolerance) ||
            !shared.AxisU.Cross(shared.AxisV).TryNormalizeDirection(out var up) ||
            !wall.AxisU.Cross(wall.AxisV).TryNormalizeDirection(out var across))
            return false;

        var top = shared.Origin.OffsetFrom(circular.Frame.Origin);
        if (top.Dot(up) < 0)
            up = up.Scale(-1);
        if (wall.Origin.OffsetFrom(straight.Frame.Origin).Dot(across) < 0)
            across = across.Scale(-1);
        const double angularTolerance = 1e-10;
        if (Math.Abs(up.Dot(along)) > angularTolerance || Math.Abs(across.Dot(along)) > angularTolerance ||
            Math.Abs(up.Dot(across)) > angularTolerance || up.Cross(circular.Frame.ZAxis).Length > angularTolerance ||
            Math.Abs(top.Dot(up) - s) > tolerance ||
            Math.Abs(shared.Origin.OffsetFrom(straight.Frame.Origin).Dot(up) - r) > tolerance ||
            Math.Abs(wall.Origin.OffsetFrom(straight.Frame.Origin).Dot(across) - r) > tolerance)
            return false;

        var center = circular.Frame.Origin.Along(up, s);
        var radial = far.OffsetFrom(center);
        var xWall = radial.Dot(across);
        var yFar = radial.Dot(along);
        if (Math.Abs(radial.Dot(up)) > tolerance || Math.Abs(radial.Length - major - s) > tolerance ||
            Math.Abs(far.OffsetFrom(wall.Origin).Dot(across)) > tolerance || Math.Abs(yFar) <= tolerance)
            return false;
        // The toroidal radius grows at least as much as the straight round
        // moves toward the wall. A crossing on the rail persists up to the wall.
        var xRail = xWall - r;
        if (Math.Abs(xRail) + tolerance >= major)
            return false;

        var outer = major + s;
        var farAngle = Math.Asin(xWall / outer);
        // The radial growth dominates x - xRail along the round-to-round
        // trace. On the wall trace x stays fixed while the radius grows.
        var minimum = xRail / (xRail < 0 ? major : outer);
        var maximum = xWall / (xWall > 0 ? major + r : outer);
        var advancesTowardWall = circular.Frame.ZAxis.Cross(radial).Dot(across) > 0;
        var reach = advancesTowardWall ? Math.Asin(maximum) - farAngle : farAngle - Math.Asin(minimum);
        section = new(wallId, center, up, across, along, r, s, major, xWall, yFar, outer * reach);
        return true;
    }

    private readonly record struct SetbackMiterSection(BrepFaceId Wall, Point3d Center, Vector3d Up, Vector3d Across, Vector3d Along,
        double StraightRadius, double MinorRadius, double MajorRadius, double WallOffset, double RemoteOrdinate, double ContinuationDistance)
    {
        internal Point3d BetweenRounds(double t)
        {
            if (t == 1)
                return ReadSection(WallOffset, StraightRadius);
            // The round sheets are tangent at the common rail. Measuring
            // the section by angle keeps its speed finite at that end.
            var angle = Math.PI * t / 2;
            var sine = Math.Sin(angle / 2);
            return ReadSection(WallOffset - StraightRadius + StraightRadius * Math.Sin(angle), 2 * StraightRadius * sine * sine);
        }

        internal Point3d AlongWall(double t) => ReadSection(WallOffset, double.Lerp(StraightRadius, MinorRadius, t));

        private Point3d ReadSection(double x, double depth)
        {
            var radius = MajorRadius + Math.Sqrt(depth * (2 * MinorRadius - depth));
            var y = Math.CopySign(Math.Sqrt((radius - x) * (radius + x)), RemoteOrdinate);
            return Center.Along(Across, x).Along(Along, y).Along(Up, -depth);
        }
    }

    private readonly record struct SetbackMiterSample(Point3d Point, Point2d First, Point2d Second)
    {
        internal SetbackMiterSample Interpolate(SetbackMiterSample end, double t) =>
            new(Point.Along(end.Point.OffsetFrom(Point), t),
                new(double.Lerp(First.X, end.First.X, t), double.Lerp(First.Y, end.First.Y, t)),
                new(double.Lerp(Second.X, end.Second.X, t), double.Lerp(Second.Y, end.Second.Y, t)));

        internal static SetbackMiterSample CubicControl(SetbackMiterSample start, SetbackMiterSample end,
            SetbackMiterSample third, SetbackMiterSample twoThirds) =>
            new(start.Point.Along(third.Point.OffsetFrom(start.Point), 3)
                    .Along(twoThirds.Point.OffsetFrom(start.Point), -1.5).Along(end.Point.OffsetFrom(start.Point), 1d / 3),
                SurfaceIntersections.InterpolateCubicControls(start.First, end.First, third.First, twoThirds.First).First,
                SurfaceIntersections.InterpolateCubicControls(start.Second, end.Second, third.Second, twoThirds.Second).First);
    }

    private static bool TryFitSetbackTrim(Func<double, Point3d> section, ISurface3d first, ISurface3d second,
        double tolerance, [NotNullWhen(true)] out SetbackTrimTrace? trace, Func<double, SetbackMiterSample>? sampleSection = null)
    {
        trace = null;
        var fitLimit = tolerance / 8;
        var firstProjector = new SurfaceProjector(first);
        var secondProjector = new SurfaceProjector(second);
        if (!Read(0, null, out var start) || !Read(1, start, out var end))
            return false;

        List<double> breaks = [0];
        List<Point3d> spatial = [start.Point];
        List<Point2d> firstUv = [start.First];
        List<Point2d> secondUv = [start.Second];
        if (!Fit(0, 1, start, end, 0))
            return false;
        var knots = SurfaceIntersections.ClampedKnots(breaks, 3);
        trace = new(new(3, spatial.ToArray(), knots), new(3, firstUv.ToArray(), knots), new(3, secondUv.ToArray(), knots));
        return true;

        bool Read(double t, SetbackMiterSample? hint, out SetbackMiterSample sample)
        {
            if (sampleSection is not null)
            {
                sample = sampleSection(t);
                return true;
            }
            var point = section(t);
            sample = default;
            if (!firstProjector.TryProject(point, out var a, tolerance / 64, hint?.First) ||
                !secondProjector.TryProject(point, out var b, tolerance / 64, hint?.Second))
                return false;
            sample = new(point, a.Parameters, b.Parameters);
            return true;
        }

        bool Fit(double from, double to, SetbackMiterSample a, SetbackMiterSample b, int depth)
        {
            var length = to - from;
            if (!Read(from + length / 3, a, out var third) || !Read(from + 2 * length / 3, b, out var twoThirds))
                return false;
            // Solve the two cubic Bernstein equations at 1/3 and 2/3.
            var c = SetbackMiterSample.CubicControl(a, b, third, twoThirds);
            var d = SetbackMiterSample.CubicControl(b, a, twoThirds, third);
            if (Check(.2) && Check(.4) && Check(.5) && Check(.6) && Check(.8))
            {
                Append(c);
                Append(d);
                Append(b);
                breaks.Add(to);
                return true;
            }
            var middle = from + length / 2;
            return depth < 14 && Read(middle, a, out var mid) &&
                Fit(from, middle, a, mid, depth + 1) && Fit(middle, to, mid, b, depth + 1);

            bool Check(double t)
            {
                var ab = a.Interpolate(c, t);
                var bc = c.Interpolate(d, t);
                var cd = d.Interpolate(b, t);
                var sample = ab.Interpolate(bc, t).Interpolate(bc.Interpolate(cd, t), t);
                var point = section(from + length * t);
                return sample.Point.OffsetFrom(point).Length <= fitLimit &&
                    Matches(first, sample.First, point) && Matches(second, sample.Second, point);
            }
        }

        bool Matches(ISurface3d surface, Point2d uv, Point3d point) =>
            (surface is not BSplineSurface spline || uv.X >= spline.DomainU.Start && uv.X <= spline.DomainU.End &&
                uv.Y >= spline.DomainV.Start && uv.Y <= spline.DomainV.End) &&
            surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length <= fitLimit;

        void Append(SetbackMiterSample sample)
        {
            spatial.Add(sample.Point);
            firstUv.Add(sample.First);
            secondUv.Add(sample.Second);
        }
    }
}
