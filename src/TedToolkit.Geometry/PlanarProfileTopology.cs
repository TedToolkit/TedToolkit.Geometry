// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts profile admission, arc windows, and simple planar loops in prism/profile.rs and prism/sheet.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Describes the first reason a planar profile cannot be admitted for topology construction.</summary>
public enum PlanarProfileRefusal
{
    /// <summary>The input exceeds the segment limit or includes an empty or open loop.</summary>
    Boundary,
    /// <summary>A line or circular arc exceeds the admitted range or cannot be built.</summary>
    LineOrArc,
    /// <summary>A Bézier or conic is degenerate or outside the admitted numeric range.</summary>
    FreeForm,
}

/// <summary>Checks planar profiles and prepares their directed loops for topology construction.</summary>
public static class PlanarProfileTopology
{
    /// <summary>Computes thickness at the toe and root of a tapered flange.</summary>
    /// <param name="insideLength">The length along the inside face across the flange.</param>
    /// <param name="midpointThickness">The thickness halfway along that length.</param>
    /// <param name="slopeDegrees">The inside face slope in degrees.</param>
    /// <returns>The toe and root thicknesses in that order.</returns>
    /// <remarks>The caller checks the profile range. The calculation preserves ordinary double overflow and NaN behavior.</remarks>
    public static (double Toe, double Root) GetTaperedFlangeThicknesses(double insideLength, double midpointThickness, double slopeDegrees)
    {
        var change = insideLength / 2 * Math.Tan(slopeDegrees * (Math.PI / 180));
        return (midpointThickness - change, midpointThickness + change);
    }

    /// <summary>The maximum number of authored segments in one topology profile.</summary>
    public const int MaximumProfileSegments = 8192;

    private const double AngleMarginDegrees = 1e-11;
    private const double ShortArcDegrees = 1e-6;
    private const double FullTurnWindowDegrees = .01;
    private const double DegreesToRadians = Math.PI / 180;

    /// <summary>Returns the signed-sweep magnitude limits used to construct a circular edge.</summary>
    /// <param name="radius">The finite positive radius.</param>
    /// <param name="zoneTolerance">The finite positive model-space tolerance used to build the arc.</param>
    /// <returns>The exclusive minimum and inclusive maximum sweep magnitudes, in radians.</returns>
    /// <remarks>A circle shorter than the tolerance is refused. Within the full-turn construction window an
    /// arc is built as a whole circle only when the displacement from its authored end stays within the tolerance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The radius or tolerance is invalid.</exception>
    public static (double MinimumExclusive, double MaximumInclusive) GetArcSweepLimits(double radius, double zoneTolerance)
    {
        CheckPositiveFinite(radius);
        CheckPositiveFinite(zoneTolerance);
        var angle = zoneTolerance / radius;
        return (Math.Max(angle, (ShortArcDegrees + AngleMarginDegrees) * DegreesToRadians), Math.Tau + angle);
    }

    /// <summary>Returns the counterclockwise sweep between two rays, modulo one turn.</summary>
    /// <param name="center">The common origin of the two rays.</param>
    /// <param name="start">A point on the first ray.</param>
    /// <param name="end">A point on the second ray.</param>
    /// <param name="radians">The sweep on success. Equal rays give zero.</param>
    /// <returns>False if either ray is zero or has nonfinite components.</returns>
    public static bool TryGetCounterclockwiseSweep(Point2d center, Point2d start, Point2d end, out double radians)
    {
        radians = 0;
        var a = start.OffsetFrom(center);
        var b = end.OffsetFrom(center);
        if (a == default || b == default || !(double.IsFinite(a.X) && double.IsFinite(a.Y) &&
                                             double.IsFinite(b.X) && double.IsFinite(b.Y)))
            return false;
        var difference = (Math.Atan2(b.Y, b.X) - Math.Atan2(a.Y, a.X)) % Math.Tau;
        radians = difference < 0 ? difference + Math.Tau : difference;
        return true;
    }

    /// <summary>Checks the profile's size, segments, and closure before forming spatial topology.</summary>
    /// <param name="regions">Oriented regions in planar coordinates.</param>
    /// <param name="joinTolerance">The positive base distance. Consecutive endpoints must meet within ten times this value.</param>
    /// <param name="zoneTolerance">The positive zone used to construct arcs.</param>
    /// <returns>The first refusal, or null when each loop passes the admission checks.</returns>
    /// <exception cref="ArgumentException">A region or loop is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The join distance or zone tolerance is invalid.</exception>
    public static PlanarProfileRefusal? GetRefusal(ReadOnlySpan<PlanarProfileRegion> regions, double joinTolerance, double zoneTolerance)
    {
        CheckPositiveFinite(joinTolerance);
        CheckPositiveFinite(zoneTolerance);
        var closure = joinTolerance * 10;
        if (!double.IsFinite(closure))
            throw new ArgumentOutOfRangeException(nameof(joinTolerance), "The resulting join distance must be finite.");
        var count = 0;
        foreach (var region in regions)
        {
            ArgumentNullException.ThrowIfNull(region);
            if (CheckLoop(region.Outer) is { } outer)
                return outer;
            if (region.Holes.IsDefault)
                continue;
            foreach (var hole in region.Holes)
                if (CheckLoop(hole) is { } inner)
                    return inner;
        }
        return null;

        PlanarProfileRefusal? CheckLoop(PlanarProfileLoop loop)
        {
            ArgumentNullException.ThrowIfNull(loop);
            count += loop.Segments.Length;
            if (count > MaximumProfileSegments || loop.Segments.IsEmpty)
                return PlanarProfileRefusal.Boundary;
            foreach (var segment in loop.Segments)
            {
                switch (segment)
                {
                    case ProfileLine line:
                        if (!WithinRange(line.Start) || !WithinRange(line.End) || !(line.Start.DistanceTo(line.End) > 1e-12))
                            return PlanarProfileRefusal.LineOrArc;
                        break;
                    case ProfileArc arc:
                        if (!WithinRange(arc.Center) || !(arc.Radius < 1e9) ||
                            !TryGetBuildSweep(arc, zoneTolerance, out _))
                            return PlanarProfileRefusal.LineOrArc;
                        break;
                    case ProfileBezier bezier:
                        if (!bezier.Controls.All(WithinRange) || !(bezier.Start.DistanceTo(bezier.End) > 1e-12))
                            return PlanarProfileRefusal.FreeForm;
                        break;
                    case ProfileConic conic:
                        if (!WithinRange(conic.Start) || !WithinRange(conic.Apex) || !WithinRange(conic.End) ||
                            !(conic.Start.DistanceTo(conic.End) > 1e-12 && conic.Weight > 1e-9 && conic.Weight < 1e9))
                            return PlanarProfileRefusal.FreeForm;
                        break;
                    default:
                        return PlanarProfileRefusal.FreeForm;
                }
            }
            return loop.IsClosed(closure) ? null : PlanarProfileRefusal.Boundary;
        }
    }

    /// <summary>Splits a closed loop wherever two of its segments start at the same point within the supplied distance.</summary>
    /// <param name="loop">The boundary in its current traversal direction.</param>
    /// <param name="within">The positive distance below which two start points match.</param>
    /// <returns>The separate directed loops in the order they are found.</returns>
    /// <exception cref="ArgumentException">The loop exceeds the topology profile limit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The matching distance is invalid.</exception>
    public static ImmutableArray<PlanarProfileLoop> SplitAtRepeatedVertices(PlanarProfileLoop loop, double within)
    {
        ArgumentNullException.ThrowIfNull(loop);
        CheckPositiveFinite(within);
        if (loop.Segments.Length > MaximumProfileSegments)
            throw new ArgumentException("The topology profile exceeds 8192 segments.", nameof(loop));
        var pending = new Stack<ImmutableArray<PlanarProfileSegment>>();
        var output = ImmutableArray.CreateBuilder<PlanarProfileLoop>();
        pending.Push(loop.Segments);
        while (pending.TryPop(out var segments))
        {
            var (first, last) = FindRepeat(segments, within);
            if (first < 0)
            {
                output.Add(new(segments));
                continue;
            }
            pending.Push(segments[first..last]);
            pending.Push([.. segments[last..], .. segments[..first]]);
        }
        return output.ToImmutable();
    }

    /// <summary>Prepares counterclockwise material and hole loops after splitting repeated vertices.</summary>
    /// <param name="region">The outer loop and its hole boundaries, in either winding.</param>
    /// <param name="joinTolerance">The positive base distance. Repeated vertices match below ten times this distance.</param>
    /// <returns>Material boundaries and hole boundaries, each counterclockwise.</returns>
    /// <exception cref="ArgumentException">A required winding cannot be determined or the profile exceeds the segment limit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The join distance is invalid.</exception>
    public static (ImmutableArray<PlanarProfileLoop> Material, ImmutableArray<PlanarProfileLoop> Holes) PrepareLoops(
        PlanarProfileRegion region, double joinTolerance) => PrepareLoops(region, joinTolerance, onReverse: null);

    internal static (ImmutableArray<PlanarProfileLoop> Material, ImmutableArray<PlanarProfileLoop> Holes) PrepareLoops(
        PlanarProfileRegion region, double joinTolerance, Action<PlanarProfileSegment, PlanarProfileSegment>? onReverse)
    {
        ArgumentNullException.ThrowIfNull(region);
        CheckPositiveFinite(joinTolerance);
        var material = ImmutableArray.CreateBuilder<PlanarProfileLoop>();
        var holes = ImmutableArray.CreateBuilder<PlanarProfileLoop>();
        var count = 0;
        Prepare(region.Outer, true);
        if (!region.Holes.IsDefault)
            foreach (var hole in region.Holes)
                Prepare(hole, false);
        return (material.ToImmutable(), holes.ToImmutable());

        void Prepare(PlanarProfileLoop loop, bool ccw)
        {
            ArgumentNullException.ThrowIfNull(loop);
            count += loop.Segments.Length;
            if (count > MaximumProfileSegments)
                throw new ArgumentException("The topology profile exceeds 8192 segments.", nameof(region));
            var oriented = Positive(loop) == ccw ? loop : Reverse(loop);
            foreach (var part in SplitAtRepeatedVertices(oriented, 10 * joinTolerance))
            {
                if (Positive(part))
                    material.Add(part);
                else
                    holes.Add(Reverse(part));
            }
        }

        PlanarProfileLoop Reverse(PlanarProfileLoop loop) => onReverse is null ? loop.Reverse() :
            new([.. loop.Segments.Reverse().Select(segment =>
            {
                var reversed = segment.Reverse();
                onReverse?.Invoke(segment, reversed);
                return reversed;
            })]);
    }

    internal static bool TryGetBuildSweep(ProfileArc arc, double zoneTolerance, out double sweep)
    {
        sweep = 0;
        var radius = arc.Radius;
        var magnitude = Math.Abs(arc.SweepRadians);
        if (!(double.IsFinite(arc.StartAngleRadians) && double.IsFinite(magnitude) && double.IsFinite(radius) &&
              radius > 0 && radius * Math.Tau > zoneTolerance))
            return false;
        var (min, max) = GetArcSweepLimits(radius, zoneTolerance);
        if (!(magnitude > min && magnitude <= max))
            return false;
        if (magnitude >= (360 - FullTurnWindowDegrees - AngleMarginDegrees) * DegreesToRadians)
        {
            if (radius * Math.Abs(magnitude - Math.Tau) > zoneTolerance)
                return false;
            magnitude = Math.Tau;
        }
        sweep = Math.CopySign(magnitude, arc.SweepRadians);
        return true;
    }

    private static bool WithinRange(Point2d point) => Math.Abs(point.X) < 1e9 && Math.Abs(point.Y) < 1e9;

    private static bool Positive(PlanarProfileLoop loop)
    {
        var area = loop.GetSignedArea();
        if (Math.Abs(area.Value) <= area.ErrorBound)
            throw new ArgumentException("The orientation of a profile loop cannot be determined.", nameof(loop));
        return area.Value > 0;
    }

    private static (int First, int Last) FindRepeat(ImmutableArray<PlanarProfileSegment> segments, double within)
    {
        for (var i = 0; i < segments.Length; i++)
        {
            var p = segments[i].Start;
            for (var j = i + 1; j < segments.Length; j++)
                if (p.DistanceTo(segments[j].Start) < within)
                    return (i, j);
        }
        return (-1, -1);
    }

    private static void CheckPositiveFinite(double value,
        [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(value))] string? name = null)
    {
        if (!(value > 0 && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(name, "The value must be finite and positive.");
    }
}
