// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-blend/src/blend/blend_corner/section_mitre.rs::{section_pair, meet, leaving,
// section_mitre_curve} for a line and a circular arc on upright walls (#30357).

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed record ChannelBand(BSplineSurface Surface, IBrepFaceLabel Label, ParameterInterval Foot,
        Vector3d Along, double Length, double Turn);

    private sealed record ChannelRib(BSplineCurve Space, BSplineCurve Before, BSplineCurve After);

    // U follows the guide on the wall. All five rolls use the same rational quarter
    // circle in V, from the wall (0) to the plane (1). Extend U slightly on each side
    // so a mitre may leave the guide's footprint without leaving the support.
    private static ChannelBand ChannelRoll(Brep.ChannelRimStock stock, int index)
    {
        var z = stock.Frame.ZAxis;
        var r = stock.Radius;
        var origin = stock.Frame.Translate(z.Scale(stock.Height - r));
        var guide = stock.Segments[index];
        var corners = new List<Point3d>();
        var weights = new List<double>();
        var half = Math.Sqrt(.5);
        ParameterInterval foot;
        var along = default(Vector3d);
        var length = 0d;
        var turn = 0d;
        IBrepFaceLabel label;
        if (guide is ProfileArc arc)
        {
            var center = origin.ToWorld(new Point3d(arc.Center.X, arc.Center.Y, 0));
            label = new TorusFaceLabel(origin.Translate(center.OffsetFrom(origin.Origin)), arc.Radius + r, r, Math.PI);
            const double margin = .01;
            var start = arc.StartAngleRadians + margin;
            turn = 2 * margin - arc.SweepRadians;
            var midWeight = Math.Cos(turn / 2);
            for (var i = 0; i <= 2; i++)
            {
                var angle = start - i * turn / 2;
                var w = i == 1 ? midWeight : 1;
                var radial = origin.ToWorld(new Vector3d(Math.Cos(angle) / w, Math.Sin(angle) / w, 0));
                Section(center.Along(radial, arc.Radius), radial, w);
            }
            var u = ChannelArcParameter(margin, turn);
            foot = new(u, 1 - u);
        }
        else
        {
            var start = origin.ToWorld(new Point3d(guide.Start.X, guide.Start.Y, 0));
            var end = origin.ToWorld(new Point3d(guide.End.X, guide.End.Y, 0));
            if (!end.OffsetFrom(start).TryGetLengthAndDirection(out var span, out along))
                throw new ArithmeticException("A channel wall has zero length.");
            var inward = z.Cross(along);
            var margin = r * .025;
            length = span + 2 * margin;
            Section(start.Along(along, -margin), inward, 1);
            Section(end.Along(along, margin), inward, 1);
            label = new CylinderFaceLabel(MakeFrame(start.Along(inward, r), inward.Scale(-1), z), r);
            foot = new(margin / length, 1 - margin / length);
        }

        double[] quadratic = [0, 0, 0, 1, 1, 1];
        var surface = new BSplineSurface(turn == 0 ? 1 : 2, 2, corners.ToArray(),
            turn == 0 ? [0, 0, 1, 1] : quadratic, quadratic, weights.ToArray());
        return new(surface, label, foot, along, length, turn);

        void Section(Point3d first, Vector3d direction, double weight)
        {
            var middle = first.Along(z, r);
            corners.Add(first);
            corners.Add(middle);
            corners.Add(middle.Along(direction, r));
            weights.Add(weight);
            weights.Add(half * weight);
            weights.Add(weight);
        }
    }

    private static double ChannelArcParameter(double angle, double sweep)
    {
        var a = Math.Sin(angle / 2);
        return a / (a + Math.Sin((sweep - angle) / 2));
    }

    private static ChannelRib? ChannelMitre(Brep.ChannelRimStock stock, ChannelBand before, ChannelBand after,
        CancellationToken token)
    {
        var lineFirst = before.Turn == 0;
        var line = lineFirst ? before : after;
        var turn = lineFirst ? after : before;
        var circle = (TorusFaceLabel)turn.Label;
        var along = line.Along;
        var up = stock.Frame.ZAxis;
        var inward = up.Cross(along);
        var r = stock.Radius;
        var held = lineFirst ? line.Foot.Max : line.Foot.Min;
        var joint = line.Surface.Evaluate(held, 0);
        var center = circle.Frame.Origin;
        var radial = joint.OffsetFrom(center);
        var a = radial.Dot(along);
        var b = radial.Dot(inward);
        var radius = circle.MajorRadius - r;
        var agree = 1e-12 * (1 + joint.MaximumMagnitude + Math.Sqrt(2) * r);
        if (!(b > 0 && Math.Abs(radial.Length - radius) <= agree))
            return null;

        // At an exactly tangent join both supports carry the same isocurve.
        if (Math.Abs(a) <= agree)
        {
            var cross = before.Surface.CreateIsoCurveAtU(before.Foot.Max);
            var matching = after.Surface.CreateIsoCurveAtU(after.Foot.Min);
            for (var i = 0; i < cross.ControlPoints.Length; i++)
                if (!(cross.ControlPoints[i].OffsetFrom(matching.ControlPoints[i]).Length <= agree))
                    return null;
            return new(cross, ChannelAcross(before.Foot.Max), ChannelAcross(after.Foot.Min));
        }

        var initial = turn.Surface.Evaluate(0, 0).OffsetFrom(center);
        // At each section, meet the parallel offset of the line with the circle
        // of radius R+s on the branch through the wall corner. R^2-b^2 = a^2.
        // Factoring the difference avoids cancellation when the kink is tiny.
        var span = radius + b;
        var room = Math.Min(stock.Tolerance / 4, r * 1e-8);
        if (!(room > agree))
            return null;
        for (var count = 8; count <= 256; count *= 2)
        {
            var xyz = new Point3d[count + 1];
            var lineUv = new Point3d[count + 1];
            var arcUv = new Point3d[count + 1];
            var rates = new (Vector3d Space, Vector3d Line, Vector3d Arc)[2];
            for (var i = 0; i <= count; i++)
            {
                token.ThrowIfCancellationRequested();
                var v = (double)i / count;
                var t = 1 - v;
                var w = Math.Sqrt(2);
                var den = t * t + w * t * v + v * v;
                var s = r * v * v / den;
                var h = r * (w * v * t + v * v) / den;
                var q = Math.Sqrt(1 + 2 * s / span);
                var shift = a * (q - 1);
                var point = joint.Along(up, h).Along(inward, s).Along(along, shift);
                var direction = point.OffsetFrom(center).Subtract(up.Scale(h));
                var angle = Math.Atan2(up.Dot(direction.Cross(initial)), direction.Dot(initial));
                var u = held + shift / line.Length;
                var k = ChannelArcParameter(angle, turn.Turn);
                if (!(u > 0 && u < 1 && k > 0 && k < 1))
                    return null;
                var planePoint = line.Surface.Evaluate(u, v);
                var torusPoint = turn.Surface.Evaluate(k, v);
                if (!(point.OffsetFrom(planePoint).Length <= agree && point.OffsetFrom(torusPoint).Length <= agree))
                    return null;
                xyz[i] = point;
                lineUv[i] = new(u, v, 0);
                arcUv[i] = new(k, v, 0);
                if (i != 0 && i != count)
                    continue;

                // Differentiate the same section equations at both held ends.
                var ds = i == 0 ? 0 : w * r;
                var dh = i == 0 ? w * r : 0;
                var speed = a * ds / (span * q);
                var velocity = inward.Scale(ds).Add(up.Scale(dh)).Add(along.Scale(speed));
                var (_, du, dv) = turn.Surface.EvaluateWithDerivatives(k, v);
                var dk = velocity.Subtract(dv).Dot(du) / du.LengthSquared;
                if (!(dv.Add(du.Scale(dk)).Subtract(velocity).Length <= agree))
                    return null;
                rates[i / count] = (velocity, new(speed / line.Length, 1, 0), new(dk, 1, 0));
            }

            var space = Through(xyz, rates[0].Space, rates[1].Space);
            var onLine = Through(lineUv, rates[0].Line, rates[1].Line);
            var onArc = Through(arcUv, rates[0].Arc, rates[1].Arc);
            if (!Proved(onLine, line.Surface) || !Proved(onArc, turn.Surface))
                continue;
            return lineFirst ? new(space, onLine, onArc) : new(space, onArc, onLine);

            bool Proved(BSplineCurve trim, BSplineSurface surface)
            {
                foreach (var p in trim.ControlPoints)
                    if (!(p.X >= 0 && p.X <= 1 && p.Y >= 0 && p.Y <= 1))
                        return false;
                return CurveGapQueries.TryBoundLiftGapInDomain(space, trim, surface, surface.ActiveSurfaceBounds,
                    new(0, 1), room, token, out var lift, usePolynomialPieces: true) && lift <= room;
            }
        }
        return null;

        static BSplineCurve Through(Point3d[] stations, Vector3d start, Vector3d end) =>
            BSplineCurve.Interpolate(stations, 3, SplineInterpolationParameterization.Uniform, [start], [end]);
    }

    private static BSplineCurve ChannelAcross(double u) =>
        new LineSegment3d(new(u, 0, 0), new(u, 1, 0)).ToBSplineCurve();
}
