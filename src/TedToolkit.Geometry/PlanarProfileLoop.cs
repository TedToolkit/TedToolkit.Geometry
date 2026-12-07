// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Loop2/Region2 in prism/profile.rs and orientation grouping in cell_grid.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Represents a planar profile traversed as an ordered list of bounded segments.</summary>
public sealed partial record PlanarProfileLoop
{
    internal const int MaximumSegmentCount = 200_000;

    /// <summary>Stores segments in traversal order.</summary>
    /// <param name="segments">The bounded profile segments. Use <see cref="IsClosed"/> to test joins.</param>
    /// <exception cref="ArgumentException">A segment is null or the loop exceeds the profile segment limit.</exception>
    public PlanarProfileLoop(ImmutableArray<PlanarProfileSegment> segments)
    {
        if (!segments.IsDefault && (segments.Length > MaximumSegmentCount || segments.Any(s => s is null)))
            throw new ArgumentException("A profile loop supports at most 200,000 nonnull segments.", nameof(segments));
        Segments = segments.IsDefault ? [] : segments;
    }

    /// <summary>Gets the segments in traversal order.</summary>
    public ImmutableArray<PlanarProfileSegment> Segments { get; }

    /// <summary>Tests whether each segment ends within the supplied distance of the beginning of the next.</summary>
    /// <param name="tolerance">The finite nonnegative join tolerance.</param>
    /// <returns>True for a nonempty loop with all joins inside the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public bool IsClosed(double tolerance)
    {
        CertifiedGeometry.ValidateTolerance(tolerance);
        for (var i = 0; i < Segments.Length; i++)
            if (!Segments[i].End.IsWithinDistanceOf(Segments[(i + 1) % Segments.Length].Start, tolerance))
                return false;
        return !Segments.IsEmpty;
    }

    /// <summary>Returns a loop with opposite traversal and winding.</summary>
    public PlanarProfileLoop Reverse() => new([.. Segments.Reverse().Select(s => s.Reverse())]);

    /// <summary>Integrates the signed area of the authored segments and bounds roundoff.</summary>
    /// <returns>The Green integral and its error bound. Closed counterclockwise loops have positive area.</returns>
    /// <exception cref="ArgumentException">A segment or the result cannot be evaluated in the admitted range.</exception>
    public BoundedScalar GetSignedArea()
    {
        var value = 0d;
        var error = 0d;
        var size = 0d;
        foreach (var segment in Segments)
        {
            var term = PlanarProfileArea.Term(segment);
            value += term.Value;
            error += term.ErrorBound;
            size += Math.Abs(term.Value);
        }
        error += CertifiedGeometry.Gamma(Segments.Length + 1) * size;
        if (!(double.IsFinite(value) && double.IsFinite(error)))
            throw new ArgumentException("The signed profile area exceeds the finite range.");
        return new(value, error);
    }

    /// <summary>Determines point membership using the loop's even-odd crossings.</summary>
    /// <param name="point">The point to classify in the same plane coordinates as the loop.</param>
    /// <returns>True when contained, false when outside, and null for a malformed span or an unresolved boundary contact.</returns>
    /// <remarks>Gaps between spans are treated as straight joins for the crossing calculation.</remarks>
    public bool? Contains(Point2d point)
    {
        if (!(double.IsFinite(point.X) && double.IsFinite(point.Y)))
            return null;
        var spans = new List<HomogeneousPoint2d[]>();
        foreach (var segment in Segments)
        {
            try
            {
                spans.AddRange(segment.BuildSpans());
            }
            catch (ArgumentException)
            {
                return null;
            }
        }
        var inside = false;
        for (var i = 0; i < spans.Count; i++)
        {
            var here = spans[i];
            if (!AddParity(here, point, ref inside))
                return null;
            var end = PlanarProfileSegment.Project(here[^1]);
            var start = PlanarProfileSegment.Project(spans[(i + 1) % spans.Count][0]);
            if (end != start && !AddParity([PlanarProfileSegment.Lift(end), PlanarProfileSegment.Lift(start)], point, ref inside))
                return null;
        }
        return inside;
    }

    private static bool AddParity(HomogeneousPoint2d[] span, Point2d point, ref bool odd)
    {
        var pending = new Stack<(HomogeneousPoint2d[] Controls, int Depth)>();
        pending.Push((span, 0));
        while (pending.TryPop(out var item))
        {
            var controls = item.Controls;
            var lowX = double.PositiveInfinity;
            var highX = double.NegativeInfinity;
            var lowY = double.PositiveInfinity;
            var highY = double.NegativeInfinity;
            foreach (var control in controls)
            {
                if (!(control.Weight > 0 && double.IsFinite(control.Weight) &&
                      double.IsFinite(control.Numerator.X) && double.IsFinite(control.Numerator.Y)))
                    return false;
                var p = PlanarProfileSegment.Project(control);
                lowX = Math.Min(lowX, p.X);
                highX = Math.Max(highX, p.X);
                lowY = Math.Min(lowY, p.Y);
                highY = Math.Max(highY, p.Y);
            }
            var scale = Math.Max(Math.Max(Math.Abs(point.X), Math.Abs(point.Y)),
                Math.Max(Math.Max(Math.Abs(lowX), Math.Abs(highX)), Math.Max(Math.Abs(lowY), Math.Abs(highY))));
            if (!double.IsFinite(scale))
                return false;
            var margin = CertifiedGeometry.Gamma(32) * scale;
            if (lowY > point.Y + margin || highY < point.Y - margin || highX < point.X - margin)
                continue;
            if (lowX > point.X + margin)
            {
                var first = PlanarProfileSegment.Project(controls[0]);
                var last = PlanarProfileSegment.Project(controls[^1]);
                odd ^= (first.Y > point.Y) != (last.Y > point.Y);
                continue;
            }
            if (item.Depth == 48)
                return false;

            // A right-of-point hull counts crossings by its endpoint parity.
            // Subdivision preserves the shared endpoints of successive hulls.
            var left = new HomogeneousPoint2d[controls.Length];
            var right = new HomogeneousPoint2d[controls.Length];
            var row = (HomogeneousPoint2d[])controls.Clone();
            left[0] = row[0];
            right[^1] = row[^1];
            for (var n = row.Length - 1; n > 0; n--)
            {
                for (var i = 0; i < n; i++)
                {
                    var a = row[i];
                    var b = row[i + 1];
                    row[i] = new(new((a.Numerator.X + b.Numerator.X) * .5, (a.Numerator.Y + b.Numerator.Y) * .5),
                        (a.Weight + b.Weight) * .5);
                }
                left[row.Length - n] = row[0];
                right[n - 1] = row[n - 1];
            }
            pending.Push((left, item.Depth + 1));
            pending.Push((right, item.Depth + 1));
        }
        return true;
    }
}

/// <summary>Represents an oriented planar outer loop and its hole boundaries.</summary>
/// <param name="Outer">The counterclockwise outer loop.</param>
/// <param name="Holes">The clockwise hole loops.</param>
public sealed record PlanarProfileRegion(PlanarProfileLoop Outer, ImmutableArray<PlanarProfileLoop> Holes = default)
{
    /// <summary>Gets the signed area of the outer boundary plus that of the oriented holes.</summary>
    /// <returns>The area estimate and combined roundoff bound.</returns>
    /// <exception cref="ArgumentException">A boundary or the combined area exceeds the admitted range.</exception>
    public BoundedScalar GetSignedArea()
    {
        var area = Outer.GetSignedArea();
        var value = area.Value;
        var error = area.ErrorBound;
        var size = Math.Abs(value);
        var holes = Holes.IsDefault ? [] : Holes;
        foreach (var hole in holes)
        {
            var part = hole.GetSignedArea();
            value += part.Value;
            error += part.ErrorBound;
            size += Math.Abs(part.Value);
        }
        error += CertifiedGeometry.Gamma(holes.Length + 2) * size;
        if (!(double.IsFinite(value) && double.IsFinite(error)))
            throw new ArgumentException("The signed region area exceeds the finite range.");
        return new(value, error);
    }

    /// <summary>Assigns clockwise holes to the smallest counterclockwise loop that contains them.</summary>
    /// <param name="loops">The closed oriented boundaries of the openings.</param>
    /// <returns>The counterclockwise regions in input order, with each region's holes in input order.</returns>
    /// <exception cref="ArgumentException">A loop's orientation is unresolved, or a hole has no containing outer loop.</exception>
    public static ImmutableArray<PlanarProfileRegion> GroupOrientedLoops(ReadOnlySpan<PlanarProfileLoop> loops) =>
        GroupOrientedLoops(loops, requireDecidedContainment: false);

    internal static ImmutableArray<PlanarProfileRegion> GroupOrientedLoops(ReadOnlySpan<PlanarProfileLoop> loops,
        bool requireDecidedContainment)
    {
        var outers = new List<(PlanarProfileLoop Loop, double Area, ImmutableArray<PlanarProfileLoop>.Builder Holes)>();
        var holes = new List<PlanarProfileLoop>();
        foreach (var loop in loops)
        {
            ArgumentNullException.ThrowIfNull(loop);
            var area = loop.GetSignedArea();
            if (area.Value > area.ErrorBound)
                outers.Add((loop, area.Value, ImmutableArray.CreateBuilder<PlanarProfileLoop>()));
            else if (area.Value < -area.ErrorBound)
                holes.Add(loop);
            else
                throw new ArgumentException("A profile loop has no decided orientation.", nameof(loops));
        }
        foreach (var hole in holes)
        {
            var probe = hole.Segments[0].Evaluate(.5);
            var owner = -1;
            for (var i = 0; i < outers.Count; i++)
            {
                if (!requireDecidedContainment && owner >= 0 && outers[i].Area >= outers[owner].Area)
                    continue;
                var holds = outers[i].Loop.Contains(probe);
                if (holds is null && requireDecidedContainment)
                    throw new ArgumentException("A profile hole has unresolved contact with a counterclockwise loop.", nameof(loops));
                if (holds == true && (owner < 0 || outers[i].Area < outers[owner].Area))
                    owner = i;
            }
            if (owner < 0)
                throw new ArgumentException("A profile hole lies in no counterclockwise loop.", nameof(loops));
            outers[owner].Holes.Add(hole);
        }
        return [.. outers.Select(o => new PlanarProfileRegion(o.Loop, o.Holes.ToImmutable()))];
    }
}
