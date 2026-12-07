// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts arc_clearance, leaving and roots in prism/fill.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents clearance queries for circular closures across planar channels.</summary>
public static class PlanarChannelClearance
{
    /// <summary>Finds the first contact depth for circular arcs dipping to the right of a directed chord.</summary>
    /// <param name="first">The start of the chord.</param>
    /// <param name="second">The end of the chord.</param>
    /// <param name="obstructions">Finite line segments and circular arcs of at most two turns in the same plane. A line with coincident ends supplies a point obstruction.</param>
    /// <param name="allowance">The conservative nonnegative distance allowance for the section.</param>
    /// <param name="cancellationToken">A token that can cancel the query.</param>
    /// <returns>
    /// The first contact depth and a contact flag. If no obstruction is reached, the limit is half the chord and the flag is false.
    /// Coincident ends or a chord without a finite positive half-length return zero and false.
    /// </returns>
    /// <remarks>
    /// Obstacles grow by twice the crossing near-miss distance. Leave a margin below a contacting limit before using it to build an arc.
    /// Check the assembled profile separately for an obstruction crossing the chord and continuing beyond the semicircle.
    /// </remarks>
    /// <exception cref="ArgumentNullException">An obstruction is null.</exception>
    /// <exception cref="ArgumentException">An obstruction is unsupported or its geometry is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The allowance is negative or its scaled growth distance is nonfinite.</exception>
    /// <exception cref="OperationCanceledException"><paramref name="cancellationToken"/> is canceled.</exception>
    public static (double Limit, bool Contact) GetArcClearance(Point2d first, Point2d second,
        ReadOnlySpan<PlanarProfileSegment> obstructions, double allowance, CancellationToken cancellationToken = default)
    {
        if (!(allowance >= 0 && double.IsFinite(200 * allowance)))
            throw new ArgumentOutOfRangeException(nameof(allowance));
        cancellationToken.ThrowIfCancellationRequested();

        var half = .5 * second.DistanceTo(first);
        if (!(half > 0 && double.IsFinite(half)))
            return (0, false);

        Span<CellGridPiece> sides = obstructions.Length <= 32
            ? stackalloc CellGridPiece[obstructions.Length] : new CellGridPiece[obstructions.Length];
        for (var i = 0; i < obstructions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            sides[i] = obstructions[i] switch
            {
                ProfileLine line when line.Start.IsFinite && line.End.IsFinite => new(line.Start, line.End),
                ProfileArc arc when Math.Abs(arc.SweepRadians) is > Math.Tau and <= 2 * Math.Tau &&
                    arc.Center.IsFinite && arc.Radius is > 0 and < double.PositiveInfinity &&
                    double.IsFinite(arc.StartAngleRadians) && arc.Start.IsFinite && arc.End.IsFinite =>
                    CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
                var obstruction => PlanarChannelBridge.ReadWall(obstruction, nameof(obstructions)),
            };
        }
        return Find(first, second, sides, allowance, cancellationToken);
    }

    internal static (double Limit, bool Contact) Find(Point2d first, Point2d second, ReadOnlySpan<CellGridPiece> sides,
        double allowance, CancellationToken cancellationToken)
    {
        var chord = second.OffsetFrom(first);
        var half = .5 * chord.Length;
        if (!(half > 0 && double.IsFinite(half)))
            return (0, false);

        var along = chord * (.5 / half);
        var outside = LeftNormal(along);
        var middle = first.Along(chord, .5);
        var nearMiss = 100 * Math.Max(1e-12, allowance);
        var growth = 2 * nearMiss;
        var limit = half;
        var contact = false;
        Span<double> roots = stackalloc double[2];
        foreach (var side in sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            CheckToe(side, first, second, roots);
            CheckToe(side, second, first, roots);
            CheckVertex(side.Start, roots);
            CheckVertex(side.End, roots);
            if (side.IsArc)
            {
                CheckArc(side, 1, side.Radius + growth, null, roots);
                CheckArc(side, -1, side.Radius + growth, false, roots);
                CheckArc(side, -1, side.Radius - growth, true, roots);
            }
            else
                CheckLine(side, roots);
        }
        return (limit, contact);

        void Take(double depth)
        {
            if (depth >= 0 && depth <= limit)
            {
                limit = depth;
                contact = true;
            }
        }

        (Point2d Center, double Radius) Circle(double depth)
        {
            var radius = (half * half + depth * depth) / (2 * depth);
            return (middle.Along(outside, radius - depth), radius);
        }

        bool InContactRange(double depth) => depth > allowance && depth <= half + allowance;

        bool OnChannelSide(Point2d point)
        {
            var relative = point.OffsetFrom(middle);
            return relative.Dot(outside) <= allowance && Math.Abs(relative.Dot(along)) <= half + allowance &&
                Math.Min(point.DistanceTo(first), point.DistanceTo(second)) > nearMiss;
        }

        void CheckToe(CellGridPiece side, Point2d toe, Point2d opposite, Span<double> hits)
        {
            if (Leaving(side, toe, nearMiss) is not { } direction)
                return;
            var toward = opposite.OffsetFrom(toe) * (.5 / half);
            var angle = Math.Atan2(-direction.Dot(outside), direction.Dot(toward));
            if (!(angle > 0 && angle < Math.PI))
                return;

            // Read the grown side behind the toe in local coordinates to preserve the small offset.
            var back = direction * -growth;
            var transverse = middle.OffsetFrom(toe).Dot(outside) - back.Dot(outside);
            var power = (toe.OffsetFrom(opposite) + back).Dot(back);
            var count = Solve(-transverse, power, transverse * half * half, hits);
            var found = false;
            foreach (var depth in hits[..count])
                if (InContactRange(depth))
                {
                    Take(depth);
                    found = true;
                }
            if (!found)
                Take(half * Math.Tan(.5 * angle));
        }

        void CheckVertex(Point2d vertex, Span<double> hits)
        {
            var relative = vertex.OffsetFrom(middle);
            var transverse = -relative.Dot(outside);
            if (transverse <= allowance || Math.Abs(relative.Dot(along)) >= half ||
                Math.Min(vertex.DistanceTo(first), vertex.DistanceTo(second)) <= allowance)
                return;
            if (transverse < growth)
            {
                Take(0);
                return;
            }

            // The power relative to the chord's diameter circle is stable even near a toe.
            var power = vertex.OffsetFrom(first).Dot(vertex.OffsetFrom(second));
            var count = Solve(-transverse - growth, power - growth * growth, (transverse - growth) * half * half, hits);
            foreach (var depth in hits[..count])
                if (InContactRange(depth))
                    Take(depth);
        }

        void CheckLine(CellGridPiece side, Span<double> hits)
        {
            var segment = side.End.OffsetFrom(side.Start);
            var length = segment.Length;
            if (length <= allowance)
                return;
            var direction = segment * (1 / length);
            var normal = LeftNormal(direction);
            var middleDistance = middle.OffsetFrom(side.Start).Dot(normal);
            var lean = outside.Dot(normal);
            ReadContacts(1, hits);
            ReadContacts(-1, hits);

            void ReadContacts(int sign, Span<double> candidates)
            {
                var count = Solve(-lean - sign, 2 * (middleDistance - sign * growth), (lean - sign) * half * half, candidates);
                foreach (var depth in candidates[..count])
                {
                    if (!InContactRange(depth))
                        continue;
                    var (center, _) = Circle(depth);
                    var foot = center.Along(normal, -center.OffsetFrom(side.Start).Dot(normal));
                    var at = foot.OffsetFrom(side.Start).Dot(direction);
                    if (at >= -nearMiss && at <= length + nearMiss && OnChannelSide(foot))
                        Take(depth);
                }
            }
        }

        void CheckArc(CellGridPiece side, int sign, double grown, bool? sideContains, Span<double> hits)
        {
            if (!(grown > 0))
                return;
            var relative = middle.OffsetFrom(side.Center);
            var transverse = relative.Dot(outside);
            var count = Solve(-transverse - sign * grown, relative.Dot(relative) - half * half - grown * grown,
                (transverse - sign * grown) * half * half, hits);
            foreach (var depth in hits[..count])
            {
                if (!InContactRange(depth))
                    continue;
                var (center, radius) = Circle(depth);
                if (sideContains is { } contains && contains != (side.Radius > radius))
                    continue;
                var offset = center.OffsetFrom(side.Center);
                var distance = offset.Length;
                if (distance <= allowance)
                    continue;
                var radial = offset * (1 / distance);
                var near = side.Center.Along(radial, side.Radius);
                var far = side.Center.Along(radial, -side.Radius);
                var touch = Math.Abs(near.DistanceTo(center) - radius) <= Math.Abs(far.DistanceTo(center) - radius) ? near : far;
                var direction = touch.OffsetFrom(side.Center);
                if (OnChannelSide(touch) && Math.Abs(direction.Length - side.Radius) <= nearMiss &&
                    side.IncludesAngle(Math.Atan2(direction.Y, direction.X), nearMiss / side.Radius))
                    Take(depth);
            }
        }
    }

    private static Vector2d LeftNormal(Vector2d direction) => new(-direction.Y, direction.X);

    private static Vector2d? Leaving(CellGridPiece side, Point2d toe, double tolerance)
    {
        var start = side.Start.DistanceTo(toe) <= tolerance;
        var end = side.End.DistanceTo(toe) <= tolerance;
        if (!start && !end)
            return null;

        if (!side.IsArc)
        {
            var chord = start ? side.End.OffsetFrom(side.Start) : side.Start.OffsetFrom(side.End);
            var length = chord.Length;
            return length > 0 ? chord * (1 / length) : null;
        }

        var (sin, cos) = Math.SinCos(start ? side.StartAngle : side.StartAngle + side.Sweep);
        var sign = start ? Math.Sign(side.Sweep) : -Math.Sign(side.Sweep);
        return new(-sin * sign, cos * sign);
    }

    private static int Solve(double quadratic, double linear, double constant, Span<double> roots)
    {
        if (Math.Abs(quadratic) <= 1e-15 * (Math.Abs(linear) + Math.Abs(constant)))
        {
            if (linear == 0)
                return 0;
            roots[0] = -constant / linear;
            return 1;
        }
        var discriminant = linear * linear - 4 * quadratic * constant;
        if (!(discriminant >= 0))
            return 0;
        var root = -.5 * (linear + Math.CopySign(Math.Sqrt(discriminant), linear));
        if (root == 0)
        {
            roots[0] = 0;
            return 1;
        }
        roots[0] = root / quadratic;
        roots[1] = constant / root;
        return 2;
    }
}
