// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts knife_chamfer_distance_through and arc_candidates in SolidCore's fit_size.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryReadKnifeChamferPrism(KnifeChamferSite site, double tolerance, [NotNullWhen(true)] out PrismGeometry? prism,
        out KnifeEdgeChamferLimit limit)
    {
        prism = null;
        limit = default;
        if (!CanReadPrismTopology() || GetEdgeVertexBoxSize() is not { } size)
            return false;
        try
        {
            if (ReadPrismGeometry(site.Frame, size, size * 1e-10, default) is not { } shape ||
                !shape.Region.Holes.IsEmpty)
                return false;
            var height = site.Travel.Dot(site.Frame.ZAxis);
            var reach = Math.Max(tolerance, site.EdgeZone);
            if (Math.Abs(shape.Lower - Math.Min(0, height)) > reach || Math.Abs(shape.Upper - Math.Max(0, height)) > reach)
                return false;
            var maximum = ReadKnifeChamferProfileLimit(shape.Region.Outer, site.Radius, reach);
            if (!(maximum > 0 && double.IsFinite(maximum)))
                return false;
            limit = new(maximum, Math.Max(0, maximum - 1000 * site.EdgeZone));
            prism = shape;
            return true;
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            return false;
        }
    }

    private static double ReadKnifeChamferProfileLimit(PlanarProfileLoop loop, double radius, double tolerance)
    {
        var center = new Point2d(0, radius);
        var pivot = new Point2d(0, 2 * radius);
        var maximum = 0d;
        foreach (var segment in loop.Segments)
        {
            if (!Include(segment.Start) || !Include(segment.End))
                return 0;
            if (segment is ProfileLine line)
            {
                var span = line.End.OffsetFrom(line.Start);
                var position = Math.Clamp(center.OffsetFrom(line.Start).Dot(span) / span.LengthSquared, 0, 1);
                if (line.Evaluate(position).DistanceTo(center) < radius - tolerance)
                    return 0;
                continue;
            }

            var arc = (ProfileArc)segment;
            var nearest = center.OffsetFrom(arc.Center);
            var aim = pivot.OffsetFrom(arc.Center);
            var tangent = aim.Length > arc.Radius ? Math.Acos(arc.Radius / aim.Length) : 0;
            var angle = Math.Atan2(aim.Y, aim.X);
            // Cartesian extrema check the material-side domain. The nearest point checks the cylinder clearance.
            // The quotient is extremal at an endpoint or where the chord through the pivot is tangent to an arc.
            foreach (var direction in (ReadOnlySpan<double>)[0, Math.PI / 2, Math.PI, 3 * Math.PI / 2,
                Math.Atan2(nearest.Y, nearest.X), angle - tangent, angle + tangent])
                if (TryLocateKnifeArcAngle(arc, direction, out var parameter) && !Include(arc.Evaluate(parameter)))
                    return 0;
        }
        return maximum;

        bool Include(Point2d point)
        {
            if (point.X < -tolerance || point.Y < -tolerance || !(pivot.Y - point.Y > tolerance) ||
                point.DistanceTo(center) < radius - tolerance)
                return false;
            var quotient = Math.Max(0, point.X) / (pivot.Y - point.Y);
            maximum = Math.Max(maximum, radius * quotient * quotient);
            return true;
        }
    }

    private static bool TryClipKnifeProfile(PlanarProfileLoop loop, KnifeChord chord, double tolerance,
        [NotNullWhen(true)] out PlanarProfileLoop? retained)
    {
        retained = null;
        var pieces = new List<PlanarProfileSegment>();
        foreach (var segment in loop.Segments)
        {
            var cuts = new List<double>(4) { 0, 1 };
            if (segment is ProfileLine line)
            {
                var a = chord.SignedDistance(line.Start);
                var b = chord.SignedDistance(line.End);
                if ((a < 0 && b > 0) || (a > 0 && b < 0))
                    cuts.Add(a / (a - b));
            }
            else if (segment is ProfileArc arc)
            {
                var cosine = -chord.SignedDistance(arc.Center) / arc.Radius;
                if (Math.Abs(cosine) < 1)
                {
                    var normalAngle = Math.Atan2(chord.Normal.Y, chord.Normal.X);
                    var offset = Math.Acos(cosine);
                    AddRoot(normalAngle - offset);
                    AddRoot(normalAngle + offset);
                }

                void AddRoot(double angle)
                {
                    if (TryLocateKnifeArcAngle(arc, angle, out var fraction) && fraction > 0 && fraction < 1)
                        cuts.Add(fraction);
                }
            }
            cuts.Sort();
            for (var i = 1; i < cuts.Count; i++)
            {
                var min = cuts[i - 1];
                var max = cuts[i];
                if (min == max || chord.SignedDistance(segment.Evaluate(double.Lerp(min, max, .5))) <= 0)
                    continue;
                var piece = (min, max) == (0, 1) ? segment : segment is ProfileArc part
                    ? part with { StartAngleRadians = part.StartAngleRadians + part.SweepRadians * min,
                        SweepRadians = part.SweepRadians * (max - min) }
                    : new ProfileLine(segment.Evaluate(min), segment.Evaluate(max));
                pieces.Add(piece);
            }
        }
        var gap = -1;
        for (var i = 0; i < pieces.Count; i++)
        {
            var a = pieces[i].End;
            var b = pieces[(i + 1) % pieces.Count].Start;
            if (a.DistanceTo(b) <= tolerance)
                continue;
            if (gap >= 0 || Math.Abs(chord.SignedDistance(a)) > tolerance || Math.Abs(chord.SignedDistance(b)) > tolerance)
                return false;
            gap = i;
        }
        if (gap < 0)
            return false;
        pieces.Insert(gap + 1, new ProfileLine(pieces[gap].End, pieces[(gap + 1) % pieces.Count].Start));
        retained = new([.. pieces]);
        return true;
    }

    private static bool TryLocateKnifeArcAngle(ProfileArc arc, double angle, out double parameter)
    {
        const double angleRoundoff = 1e-13;
        var turn = ((angle - arc.StartAngleRadians) * Math.Sign(arc.SweepRadians)) % Math.Tau;
        if (turn < 0)
            turn += Math.Tau;
        if (Math.Tau - turn < angleRoundoff || turn < angleRoundoff)
            turn = 0;
        var sweep = Math.Abs(arc.SweepRadians);
        parameter = Math.Min(1, turn / sweep);
        return turn <= sweep + angleRoundoff;
    }
}
