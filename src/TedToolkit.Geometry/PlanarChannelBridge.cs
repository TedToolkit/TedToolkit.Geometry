// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the common support and channel trimming in prism/bridge.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Describes why two supported walls could not be trimmed to the requested bridge.</summary>
public enum PlanarChannelBridgeFailure
{
    /// <summary>The bridge was built.</summary>
    None,
    /// <summary>No common supporting line and usable wall ends were found on the requested side.</summary>
    NoTouchingLine,
    /// <summary>The lowered line reaches or passes a wall's root.</summary>
    FaceBelowRoot,
}

/// <summary>Describes a bridge refusal and the available depth correction.</summary>
/// <param name="Failure">The reason the requested bridge could not be built.</param>
/// <param name="MaximumBelow">A smaller positive depth with clearance to the shallower root, when available.</param>
public readonly record struct PlanarChannelBridgeRefusal(PlanarChannelBridgeFailure Failure, double? MaximumBelow = null)
{
    /// <summary>Gets the requested offset below the supporting line in model units, when available.</summary>
    /// <value>The supplied depth for a returned <see cref="PlanarChannelBridgeFailure.FaceBelowRoot"/> refusal, otherwise <see langword="null"/>.</value>
    public double? RequestedBelow { get; internal init; }
}

/// <summary>Two planar walls trimmed between a common supporting line and their nearest meeting or approach.</summary>
/// <param name="LeftWall">The left wall from the trim point to the root, or null for coincident ends.</param>
/// <param name="RightWall">The right wall from the trim point to the root, or null for coincident ends.</param>
/// <param name="LeftToe">The trim point on the left wall.</param>
/// <param name="RightToe">The trim point on the right wall.</param>
/// <param name="Normal">The unit normal of the supporting line facing the requested direction.</param>
/// <param name="Depth">The distance from the supporting line to the deeper root.</param>
public sealed record PlanarChannelBridge(PlanarProfileSegment? LeftWall, PlanarProfileSegment? RightWall, Point2d LeftToe,
    Point2d RightToe, Vector2d Normal, double Depth)
{
    /// <summary>Finds a common supporting line and trims the channel walls to it or to a parallel line below it.</summary>
    /// <param name="left">A straight segment or circular arc on the left of the channel.</param>
    /// <param name="right">A straight segment or circular arc on the right of the channel.</param>
    /// <param name="up">The finite nonzero direction in which the channel opens.</param>
    /// <param name="below">The nonnegative offset from the supporting line toward the root.</param>
    /// <param name="bridge">The trimmed geometry when the operation succeeds.</param>
    /// <param name="refusal">The reason and any corrected depth when the operation fails.</param>
    /// <param name="tolerance">The positive finite distance for coincident points and boundary checks.</param>
    /// <returns>True when both walls have usable trim points and roots on the requested side.</returns>
    /// <exception cref="ArgumentNullException">One of the walls is missing.</exception>
    /// <exception cref="ArgumentException">The direction is invalid, a wall is unsupported, both walls are straight, or the two supporting circles overlap.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The depth or tolerance is invalid.</exception>
    public static bool TryCreate(PlanarProfileSegment left, PlanarProfileSegment right, Vector2d up, double below,
        [NotNullWhen(true)] out PlanarChannelBridge? bridge, out PlanarChannelBridgeRefusal refusal,
        double tolerance = Brep.DefaultTolerance)
    {
        if (!(below >= 0 && double.IsFinite(below)))
            throw new ArgumentOutOfRangeException(nameof(below));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!up.TryUnitize(out var direction))
            throw new ArgumentException("The channel direction must be finite and nonzero.", nameof(up));
        var a = ReadWall(left, nameof(left));
        var b = ReadWall(right, nameof(right));
        if (!a.IsArc && !b.IsArc)
            throw new ArgumentException("At least one channel wall must be a circular arc.", nameof(right));
        if (a.IsArc && b.IsArc && a.Center.DistanceTo(b.Center) < a.Radius + b.Radius - tolerance)
            throw new ArgumentException("The supporting circles overlap.", nameof(right));

        bridge = null;
        refusal = new(PlanarChannelBridgeFailure.NoTouchingLine);
        var origin = a.Start;
        if (FindSupportingLine(a, b, origin, direction, tolerance) is not { } line ||
            FindRoots(a, b, origin, line.Normal, tolerance) is not { } roots)
            return false;

        var depthA = line.Level - roots.Left.OffsetFrom(origin).Dot(line.Normal);
        var depthB = line.Level - roots.Right.OffsetFrom(origin).Dot(line.Normal);
        if (!double.IsFinite(depthA) || !double.IsFinite(depthB))
            return false;
        var shallow = Math.Min(depthA, depthB);
        if (below > 0 && shallow <= below + tolerance)
        {
            var fit = shallow - 2 * tolerance;
            refusal = new(PlanarChannelBridgeFailure.FaceBelowRoot, fit > 0 ? fit : null) { RequestedBelow = below };
            return false;
        }
        if (ReadToe(a, roots.Left, origin, line.Normal, line.Level, below, tolerance) is not { } toeA ||
            ReadToe(b, roots.Right, origin, line.Normal, line.Level, below, tolerance) is not { } toeB)
            return false;

        bridge = new(TrimWall(a, toeA, roots.Left, tolerance), TrimWall(b, toeB, roots.Right, tolerance),
            toeA, toeB, line.Normal, Math.Max(depthA, depthB));
        refusal = default;
        return true;
    }

    internal static CellGridPiece ReadWall(PlanarProfileSegment segment, string parameter)
    {
        ArgumentNullException.ThrowIfNull(segment, parameter);
        return segment switch
        {
            ProfileLine line when Finite(line.Start) && Finite(line.End) &&
                line.Start.DistanceTo(line.End) is > 0 and < double.PositiveInfinity => new(line.Start, line.End),
            ProfileArc arc when Finite(arc.Center) && arc.Radius is > 0 and < double.PositiveInfinity &&
                double.IsFinite(arc.StartAngleRadians) && Math.Abs(arc.SweepRadians) is > 0 and <= Math.Tau + 1e-12 &&
                Finite(arc.Start) && Finite(arc.End) => CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
            _ => throw new ArgumentException("Supply a finite nondegenerate line or circular arc.", parameter),
        };

        static bool Finite(Point2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);
    }

    private readonly record struct SupportFeature(Point2d Center, double Radius = 0);

    private static (Vector2d Normal, double Level)? FindSupportingLine(CellGridPiece a, CellGridPiece b, Point2d origin,
        Vector2d up, double tolerance)
    {
        Span<SupportFeature> left = stackalloc SupportFeature[3];
        Span<SupportFeature> right = stackalloc SupportFeature[3];
        var leftCount = Features(a, left);
        var rightCount = Features(b, right);
        var bestFacing = 0d;
        (Vector2d Normal, double Level)? best = null;
        foreach (var first in left[..leftCount])
        foreach (var second in right[..rightCount])
        {
            // For supporting points the radius is zero. The same equation covers all three pair types.
            var between = first.Center.OffsetFrom(second.Center);
            var length = between.Length;
            var difference = second.Radius - first.Radius;
            if (!double.IsFinite(length) || length <= (first.Radius == 0 && second.Radius == 0 ? tolerance : 0) ||
                Math.Abs(difference) > length)
                continue;
            var axis = between * (1 / length);
            var across = new Vector2d(-axis.Y, axis.X);
            var cosine = difference / length;
            var sine = Math.Sqrt((1 - cosine) * (1 + cosine));
            ReadCandidate(axis * cosine + across * sine, first);
            ReadCandidate(axis * cosine - across * sine, first);
        }
        return best;

        void ReadCandidate(Vector2d normal, SupportFeature support)
        {
            var facing = normal.Dot(up);
            var level = support.Center.OffsetFrom(origin).Dot(normal) + support.Radius;
            if (facing > bestFacing && double.IsFinite(level) && Math.Abs(Reach(a, origin, normal) - level) <= tolerance &&
                Math.Abs(Reach(b, origin, normal) - level) <= tolerance)
            {
                bestFacing = facing;
                best = (normal, level);
            }
        }

        static int Features(CellGridPiece wall, Span<SupportFeature> features)
        {
            features[0] = new(wall.Start);
            features[1] = new(wall.End);
            if (!wall.IsArc)
                return 2;
            features[2] = new(wall.Center, wall.Radius);
            return 3;
        }

        static double Reach(CellGridPiece wall, Point2d reference, Vector2d normal) =>
            wall.IsArc && wall.IncludesAngle(Math.Atan2(normal.Y, normal.X), 0)
                ? wall.Center.OffsetFrom(reference).Dot(normal) + wall.Radius
                : Math.Max(wall.Start.OffsetFrom(reference).Dot(normal), wall.End.OffsetFrom(reference).Dot(normal));
    }

    private static (Point2d Left, Point2d Right)? FindRoots(CellGridPiece a, CellGridPiece b, Point2d origin,
        Vector2d normal, double tolerance)
    {
        if (a.IsArc && b.IsArc)
        {
            if (ReadRadialPoint(a, b.Center, tolerance) is not { } left || ReadRadialPoint(b, a.Center, tolerance) is not { } right)
                return null;
            return (left, left.DistanceTo(right) <= tolerance ? left : right);
        }

        var line = a.IsArc ? b : a;
        var arc = a.IsArc ? a : b;
        var chord = line.End.OffsetFrom(line.Start);
        var length = chord.Length;
        var direction = chord * (1 / length);
        var abscissa = arc.Center.OffsetFrom(line.Start).Dot(direction);
        var foot = line.Start.Along(direction, abscissa);
        var gap = foot.DistanceTo(arc.Center);
        if (gap < arc.Radius)
        {
            var half = Math.Sqrt((arc.Radius - gap) * (arc.Radius + gap));
            Point2d? hit = null;
            var best = double.NegativeInfinity;
            ReadCrossing(abscissa - half);
            ReadCrossing(abscissa + half);
            if (hit is { } both)
                return (both, both);

            void ReadCrossing(double at)
            {
                if (!(at >= -tolerance && at <= length + tolerance))
                    return;
                var candidate = line.Start.Along(direction, Math.Clamp(at, 0, length));
                var level = candidate.OffsetFrom(origin).Dot(normal);
                if (level > best && ReadRadialPoint(arc, candidate, tolerance).HasValue)
                {
                    best = level;
                    hit = candidate;
                }
            }
        }
        var linear = line.Start.Along(direction, Math.Clamp(abscissa, 0, length));
        if (ReadRadialPoint(arc, linear, tolerance) is not { } circular)
            return null;
        var (first, second) = a.IsArc ? (circular, linear) : (linear, circular);
        return (first, first.DistanceTo(second) <= tolerance ? first : second);
    }

    private static Point2d? ReadRadialPoint(CellGridPiece arc, Point2d toward, double tolerance)
    {
        var radial = toward.OffsetFrom(arc.Center);
        return radial.TryUnitize(out var direction) && arc.IncludesAngle(Math.Atan2(radial.Y, radial.X), tolerance / arc.Radius)
            ? arc.Center.Along(direction, arc.Radius) : null;
    }

    private static Point2d? ReadToe(CellGridPiece wall, Point2d root, Point2d origin, Vector2d normal, double supportLevel,
        double below, double tolerance)
    {
        var level = supportLevel - below;
        if (!wall.IsArc)
        {
            var first = wall.Start.OffsetFrom(origin).Dot(normal) - level;
            var last = wall.End.OffsetFrom(origin).Dot(normal) - level;
            if (!double.IsFinite(first) || !double.IsFinite(last))
                return null;
            if (Math.Abs(first) <= tolerance)
                return wall.Start;
            if (Math.Abs(last) <= tolerance)
                return wall.End;
            return Math.Sign(first) != Math.Sign(last) ? wall.Start.Along(wall.End.OffsetFrom(wall.Start), first / (first - last)) : null;
        }
        var center = wall.Center.OffsetFrom(origin);
        var centerLevel = center.Dot(normal);
        var direction = Math.Atan2(normal.Y, normal.X);
        if (below == 0 && wall.IncludesAngle(direction, 0))
        {
            // Inverting the cosine at tangency magnifies roundoff into a spurious angular offset.
            var supportError = CertifiedGeometry.Gamma(8) *
                (Math.Abs(center.X * normal.X) + Math.Abs(center.Y * normal.Y) + wall.Radius + Math.Abs(level));
            var support = centerLevel + wall.Radius;
            if (double.IsFinite(supportError) && Math.Abs(support - level) <= supportError)
                return wall.Center.Along(normal, wall.Radius);
        }

        var cosine = (level - centerLevel) / wall.Radius;
        var slack = tolerance / wall.Radius;
        if (!(cosine >= -1 - slack && cosine <= 1 + slack))
            return null;
        var angle = Math.Acos(Math.Clamp(cosine, -1, 1));
        var a = At(direction + angle);
        var b = At(direction - angle);
        if (a is not { } one || b is not { } two)
            return a ?? b;
        return one.DistanceTo(root) <= two.DistanceTo(root) ? one : two;

        Point2d? At(double at) => wall.IncludesAngle(at, slack)
            ? wall.Center.Along(new(Math.Cos(at), Math.Sin(at)), wall.Radius) : null;
    }

    private static PlanarProfileSegment? TrimWall(CellGridPiece wall, Point2d start, Point2d end, double tolerance)
    {
        if (start.DistanceTo(end) <= tolerance)
            return null;
        if (!wall.IsArc)
            return new ProfileLine(start, end);
        var begin = start.OffsetFrom(wall.Center);
        var finish = end.OffsetFrom(wall.Center);
        var first = Math.Atan2(begin.Y, begin.X);
        var last = Math.Atan2(finish.Y, finish.X);
        var slack = tolerance / wall.Radius;
        if (!wall.IncludesAngle(first, slack) || !wall.IncludesAngle(last, slack))
            return null;
        var sweep = CellGridPiece.PositiveAngle(last - first);
        if (Math.Abs(wall.Sweep) >= Math.Tau - slack)
            return new ProfileArc(wall.Center, wall.Radius, first, sweep > Math.PI ? sweep - Math.Tau : sweep);
        return new ProfileArc(wall.Center, wall.Radius, first, (Travel(last) - Travel(first)) * Math.Sign(wall.Sweep));

        double Travel(double angle)
        {
            var distance = CellGridPiece.PositiveAngle((angle - wall.StartAngle) * Math.Sign(wall.Sweep));
            return distance <= Math.Abs(wall.Sweep) + slack ? Math.Min(distance, Math.Abs(wall.Sweep)) : 0;
        }
    }
}
