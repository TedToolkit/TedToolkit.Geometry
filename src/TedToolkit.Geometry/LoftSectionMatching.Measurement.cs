// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts centroid, length, and the fixed integration rule in solidcore/src/sweep/loft_sections.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    internal static Point2d ReadPlanarLoftCenter(PlanarProfileLoop loop, CancellationToken token)
    {
        _ = ReadLoftTrace(loop, ReadFullCircle(loop.Segments), out var center, out _, out _, token);
        return center;
    }

    private static LoftTracePiece[] ReadLoftTrace(PlanarProfileLoop loop, ProfileArc? circle, out Point2d center,
        out bool clockwise, out double scale, CancellationToken cancellationToken)
    {
        var trace = new LoftTracePiece[loop.Segments.Length];
        if (circle is not null)
        {
            center = circle.Center;
            clockwise = circle.SweepRadians < 0;
            scale = circle.Radius * Math.Sqrt(Math.PI);
            for (var i = 0; i < trace.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var arc = (ProfileArc)loop.Segments[i];
                trace[i] = new(arc, arc.Radius * Math.Abs(arc.SweepRadians), [i]);
            }
            return trace;
        }

        var origin = loop.Segments[0].Start;
        var signedArea = 0d;
        var momentX = 0d;
        var momentY = 0d;
        var meanX = 0d;
        var meanY = 0d;
        for (var i = 0; i < trace.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var segment = loop.Segments[i];
            var start = segment.Start.OffsetFrom(origin);
            var end = segment.End.OffsetFrom(origin);
            double length;
            if (segment is ProfileLine)
            {
                signedArea += start.Cross(end) / 2;
                var step = end - start;
                momentX += step.Y / 6 * (start.X * start.X + start.X * end.X + end.X * end.X);
                momentY -= step.X / 6 * (start.Y * start.Y + start.Y * end.Y + end.Y * end.Y);
                length = step.Length;
            }
            else
            {
                var value = IntegrateLoftSegment(segment, origin);
                signedArea += value.Area;
                momentX += value.MomentX;
                momentY += value.MomentY;
                length = value.Length;
            }
            if (!double.IsFinite(length) || !double.IsFinite(start.X) || !double.IsFinite(start.Y) ||
                !double.IsFinite(end.X) || !double.IsFinite(end.Y))
                throw new ArgumentException("The loft section contains an unmeasurable segment.");

            meanX += start.X / trace.Length;
            meanY += start.Y / trace.Length;
            trace[i] = new(segment, length, ImmutableArray.Create(i));
        }
        if (!double.IsFinite(signedArea) || !double.IsFinite(momentX) || !double.IsFinite(momentY))
            throw new ArgumentException("The loft section measures are outside the finite coordinate range.");

        var local = signedArea != 0 ? new Vector2d(momentX / signedArea, momentY / signedArea) : new(meanX, meanY);
        center = origin.Along(local, 1);
        clockwise = signedArea < 0;
        scale = Math.Sqrt(Math.Abs(signedArea));
        if (scale == 0)
            scale = trace.Sum(piece => piece.Length) / 4;
        return trace;
    }

    private static (double Length, double Area, double MomentX, double MomentY) IntegrateLoftSegment(
        PlanarProfileSegment segment, Point2d origin, ICurve3d? placed = null, double end = 1)
    {
        var curve = segment is ProfileArc ? null : placed ?? PlanarProfilePlacement.Lift(segment, Frame3d.Identity).Curve;
        var length = 0d;
        var area = 0d;
        var momentX = 0d;
        var momentY = 0d;
        const int pieces = 16;
        for (var i = 0; i < pieces; i++)
        {
            foreach (var rule in GaussLegendreRule.GetNodes(8))
            {
                var node = rule.MapTo(end * i / pieces, end * (i + 1) / pieces);
                Vector2d p;
                Vector2d d;
                if (segment is ProfileArc arc)
                {
                    var (sin, cos) = Math.SinCos(arc.StartAngleRadians + arc.SweepRadians * node.Location);
                    var speed = arc.Radius * arc.SweepRadians;
                    p = arc.Center.Along(new(cos, sin), arc.Radius).OffsetFrom(origin);
                    d = new(-sin * speed, cos * speed);
                }
                else
                {
                    var sample = curve!.EvaluateJet(node.Location, SplineKnotSide.Right);
                    p = new(sample.Position.X - origin.X, sample.Position.Y - origin.Y);
                    d = Vector2d.FromXY(sample.FirstDerivative);
                }
                length += node.Weight * d.Length;
                area += node.Weight * p.Cross(d) / 2;
                momentX += node.Weight * p.X * p.X * d.Y / 2;
                momentY -= node.Weight * p.Y * p.Y * d.X / 2;
            }
        }
        if (segment is ProfileArc circular)
            length = circular.Radius * Math.Abs(circular.SweepRadians) * end;
        return (length, area, momentX, momentY);
    }
}
