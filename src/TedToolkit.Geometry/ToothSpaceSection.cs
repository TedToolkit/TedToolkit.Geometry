// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tooth-space section in solidcore/src/teeth/outline.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.ToothCurveSampling;

namespace TedToolkit.Geometry;

/// <summary>A cutter section between adjacent external teeth, closed outside their tips.</summary>
/// <param name="Pieces">The complete counterclockwise boundary, including the outer circle and radial sides.</param>
/// <param name="Floor">The reversed outline pieces between the two adjacent tooth corners.</param>
/// <param name="StartCorner">The corner at the start of the floor.</param>
/// <param name="EndCorner">The corner at the end of the floor.</param>
/// <param name="StartAngle">The angle on the first tooth top in radians.</param>
/// <param name="EndAngle">The angle on the next tooth top, up to one turn counterclockwise from the start.</param>
/// <param name="ClearsNeighbours">Whether the section starts and ends inside the tops and clears its neighbours.</param>
public sealed record ToothSpaceSection(ImmutableArray<ToothOutlinePiece> Pieces, ImmutableArray<ToothOutlinePiece> Floor,
    Point2d StartCorner, Point2d EndCorner, double StartAngle, double EndAngle, bool ClearsNeighbours)
{
    /// <summary>The angle halfway through the tooth space, in radians.</summary>
    public double MiddleAngle => 0.5 * (StartAngle + EndAngle);
}

public sealed partial class ToothOutline
{
    /// <summary>Builds the section after the tooth whose top is closest to an angle in radians.</summary>
    /// <param name="toothAngle">The reference angle measured from the positive X axis.</param>
    /// <param name="outerRadius">The radius of the closing circle beyond the tooth tops.</param>
    /// <exception cref="ArgumentOutOfRangeException">The closing radius is outside the allowed range.</exception>
    /// <exception cref="ToothOutlineException">The angle or the tooth space cannot be resolved.</exception>
    public ToothSpaceSection GetSpaceSection(double toothAngle, double outerRadius) =>
        GetSpaceSection(ToothCount, ToothPieces, MaximumRadius, toothAngle, outerRadius);

    /// <summary>Builds a space section from a previously checked outline's tooth pattern and maximum radius.</summary>
    public static ToothSpaceSection GetSpaceSection(int toothCount, ImmutableArray<ToothOutlinePiece> pieces, double maximumRadius,
        double toothAngle, double outerRadius)
    {
        if (!double.IsFinite(toothAngle))
            throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteToothAngle);
        ValidateRepeatCount(toothCount);
        if (!(maximumRadius > 0 && maximumRadius <= MaximumLength))
            throw new ArgumentOutOfRangeException(nameof(maximumRadius));
        if (!(outerRadius > maximumRadius && outerRadius <= MaximumLength))
            throw new ArgumentOutOfRangeException(nameof(outerRadius));
        if (pieces.IsDefaultOrEmpty)
            throw new ToothOutlineException(ToothOutlineRefusal.MissingToothTop);

        var period = pieces.Length;
        var total = (long)period * toothCount;
        var pitch = Math.Tau / toothCount;
        var top = FindNearestTop();
        var (inner, from, to) = top < 0 ? ReadPointedSpace() : ReadSpaceBetweenTops(top);
        var apart = top >= 0;
        to = from + PositiveModulo(to - from, Math.Tau);
        if (!(to > from))
            throw new ToothOutlineException(ToothOutlineRefusal.TopsMeet);

        var floorStart = apart ? 1 : 0;
        var floorEnd = apart ? inner.Count - 1 : inner.Count;
        if (floorEnd <= floorStart)
            throw new ToothOutlineException(ToothOutlineRefusal.TopsMeet);
        var floor = ImmutableArray.CreateBuilder<ToothOutlinePiece>(floorEnd - floorStart);
        for (var i = floorEnd - 1; i >= floorStart; i--)
            floor.Add(inner[i].Reverse());
        var lowStart = inner[0].Start;
        var lowEnd = inner[^1].End;
        var highStart = PointOnCircle(default, outerRadius, from);
        var highEnd = PointOnCircle(default, outerRadius, to);
        var boundary = ImmutableArray.CreateBuilder<ToothOutlinePiece>(inner.Count + 3);
        boundary.Add(new ToothOutlinePiece.Line(lowStart, highStart, ToothOutlineRole.Tip));
        boundary.Add(new ToothOutlinePiece.Arc(default, outerRadius, from, to - from, ToothOutlineRole.Tip));
        boundary.Add(new ToothOutlinePiece.Line(highEnd, lowEnd, ToothOutlineRole.Tip));
        for (var i = inner.Count - 1; i >= 0; i--)
            boundary.Add(inner[i].Reverse());
        return new(boundary.MoveToImmutable(), floor.ToImmutable(), floor[0].Start, floor[^1].End, from, to, apart);

        ToothOutlinePiece PieceAt(long index) => pieces[(int)(index % period)].Rotate(pitch * (index / period));

        ToothOutlinePiece.Arc? TopAt(long index)
        {
            if (pieces[(int)(index % period)] is not ToothOutlinePiece.Arc original)
                return null;
            var arc = (ToothOutlinePiece.Arc)original.Rotate(pitch * (index / period));
            return Distance(default, arc.Center) <= JoinTolerance(maximumRadius) &&
                Math.Abs(arc.Radius - maximumRadius) <= 1e-6 * (1 + maximumRadius) && arc.Sweep > 1e-12 ? arc : null;
        }

        bool OnTip(Point2d point) => Math.Abs(Distance(default, point) - maximumRadius) <= 1e-6 * (1 + maximumRadius);

        double AngleDistance(double angle) => Math.Abs(PositiveModulo(angle - toothAngle + Math.PI, Math.Tau) - Math.PI);

        long FindNearestTop()
        {
            var best = double.PositiveInfinity;
            var found = -1L;
            for (var i = 0L; i < total; i++)
            {
                if (TopAt(i) is not { } arc)
                    continue;
                var distance = AngleDistance(arc.StartAngle + arc.Sweep / 2);
                if (distance < best)
                {
                    found = i;
                    best = distance;
                }
            }
            return found;
        }

        (List<ToothOutlinePiece> Pieces, double From, double To) ReadSpaceBetweenTops(long index)
        {
            var last = index + total;
            while (index + 1 < last && TopAt(index + 1) is not null)
                index++;
            var start = TopAt(index) ?? throw new ToothOutlineException(ToothOutlineRefusal.MissingToothTop);
            var firstAngle = start.StartAngle + .75 * start.Sweep;
            var chain = new List<ToothOutlinePiece>
            {
                start with { Center = default, StartAngle = firstAngle, Sweep = start.StartAngle + start.Sweep - firstAngle },
            };
            last = index + total;
            for (var i = index + 1; i <= last; i++)
            {
                if (TopAt(i) is { } end)
                {
                    if (chain.Count < 2)
                        throw new ToothOutlineException(ToothOutlineRefusal.TopsMeet);
                    chain.Add(end with { Center = default, Sweep = .25 * end.Sweep });
                    return (chain, firstAngle, end.StartAngle + .25 * end.Sweep);
                }
                chain.Add(PieceAt(i));
            }
            throw new ToothOutlineException(ToothOutlineRefusal.MissingToothTop);
        }

        (List<ToothOutlinePiece> Pieces, double From, double To) ReadPointedSpace()
        {
            var best = double.PositiveInfinity;
            var found = -1L;
            for (var i = 0L; i < total; i++)
            {
                var point = PieceAt(i).Start;
                if (!OnTip(point))
                    continue;
                var distance = AngleDistance(Math.Atan2(point.Y, point.X));
                if (distance < best)
                {
                    found = i;
                    best = distance;
                }
            }
            if (found < 0)
                throw new ToothOutlineException(ToothOutlineRefusal.MissingToothTop);

            var start = PieceAt(found).Start;
            var chain = new List<ToothOutlinePiece>();
            for (var i = found; i < found + total; i++)
            {
                var piece = PieceAt(i);
                chain.Add(piece);
                var point = piece.End;
                if (OnTip(point))
                    return (chain, Math.Atan2(start.Y, start.X), Math.Atan2(point.Y, point.X));
            }
            throw new ToothOutlineException(ToothOutlineRefusal.MissingToothTop);
        }
    }
}
