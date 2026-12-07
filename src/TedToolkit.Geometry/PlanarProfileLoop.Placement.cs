// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/placement.rs.

namespace TedToolkit.Geometry;

/// <summary>The position of one directed planar loop relative to another.</summary>
public enum PlanarLoopPlacement
{
    /// <summary>The first loop lies entirely inside the other and clears its boundary.</summary>
    Inside,
    /// <summary>The first loop lies entirely outside the other and clears its boundary.</summary>
    Outside,
    /// <summary>The other loop's segments cover the first loop within the distance tolerance.</summary>
    Coincident,
    /// <summary>The loops meet within the distance tolerance at some positions.</summary>
    Crossing,
}

public sealed partial record PlanarProfileLoop
{
    /// <summary>Classifies this loop against another using exact line and circular arc geometry.</summary>
    /// <param name="other">The comparison loop in the same coordinate frame.</param>
    /// <param name="tolerance">The positive finite distance at which the boundaries count as meeting.</param>
    /// <returns>The relation, or null for an empty, unsupported or undecidable boundary.</returns>
    /// <remarks>Coincidence means the other loop covers every segment of this loop. Reversing either loop
    /// preserves the geometric relation. At most 8192 segments are supported across both loops.</remarks>
    /// <exception cref="ArgumentNullException">The comparison loop is null.</exception>
    public PlanarLoopPlacement? GetPlacement(PlanarProfileLoop other, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || Segments.IsEmpty || other.Segments.IsEmpty ||
            Segments.Length + other.Segments.Length > PlanarProfileTopology.MaximumProfileSegments)
            return null;
        if (ReadPieces(this) is not { } a || ReadPieces(other) is not { } b)
            return null;
        var bounds = Array.ConvertAll(b, piece => piece.GetBounds());
        foreach (var piece in a)
        {
            var box = piece.GetBounds();
            for (var i = 0; i < b.Length; i++)
            {
                if (!CellGridBoundaryIndex.Overlaps(box, bounds[i], 2 * tolerance) || !Meet(piece, b[i], tolerance))
                    continue;
                return a.All(p => IsCovered(p, b, tolerance)) ? PlanarLoopPlacement.Coincident : PlanarLoopPlacement.Crossing;
            }
        }
        return other.Contains(a[0].Start) switch
        {
            true => PlanarLoopPlacement.Inside,
            false => PlanarLoopPlacement.Outside,
            _ => null,
        };
    }

    /// <summary>Measures the nearest boundary distance between two line and circular-arc loops.</summary>
    /// <param name="other">A second loop in the same plane coordinates.</param>
    /// <param name="tolerance">The finite positive distance used to qualify a carrier intersection.</param>
    /// <returns>The minimum distance, zero for a crossing, or null if the supported segments cannot be read.</returns>
    /// <exception cref="ArgumentNullException">The second loop is null.</exception>
    public double? GetNearestBoundaryDistance(PlanarProfileLoop other, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || Segments.IsEmpty || other.Segments.IsEmpty ||
            Segments.Length + other.Segments.Length > PlanarProfileTopology.MaximumProfileSegments ||
            ReadPieces(this) is not { } first || ReadPieces(other) is not { } second)
            return null;

        var gap = double.PositiveInfinity;
        Span<Point2d> crossings = stackalloc Point2d[2];
        foreach (var a in first)
        foreach (var b in second)
        {
            var count = CarrierCrossings(a, b, crossings);
            foreach (var point in crossings[..count])
                if (a.DistanceTo(point) <= tolerance && b.DistanceTo(point) <= tolerance)
                    return 0;
            var candidate = !b.IsArc ? a.DistanceToSegment(b.Start, b.End) :
                !a.IsArc ? b.DistanceToSegment(a.Start, a.End) : Math.Min(FromArc(a, b), FromArc(b, a));
            if (!double.IsFinite(candidate))
                return null;
            gap = Math.Min(gap, candidate);
            if (gap == 0)
                return 0;
        }
        return gap;

        double FromArc(CellGridPiece x, CellGridPiece y)
        {
            var candidate = Math.Min(y.DistanceTo(x.Start), y.DistanceTo(x.End));
            if (UnitDirection(y.Center.OffsetFrom(x.Center)) is not { } axis)
                return candidate;
            var plus = x.Center.Along(axis, x.Radius);
            var minus = x.Center.Along(axis, -x.Radius);
            if (x.DistanceTo(plus) <= tolerance)
                candidate = Math.Min(candidate, y.DistanceTo(plus));
            if (x.DistanceTo(minus) <= tolerance)
                candidate = Math.Min(candidate, y.DistanceTo(minus));
            return candidate;
        }
    }

    private static CellGridPiece[]? ReadPieces(PlanarProfileLoop loop)
    {
        var pieces = new CellGridPiece[loop.Segments.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = loop.Segments[i] switch
            {
                ProfileLine line when FinitePoint(line.Start) && FinitePoint(line.End) => new CellGridPiece(line.Start, line.End),
                ProfileArc arc when FinitePoint(arc.Center) && double.IsFinite(arc.StartAngleRadians) &&
                    double.IsFinite(arc.SweepRadians) && arc.Radius is > 0 and < double.PositiveInfinity &&
                    Math.Abs(arc.SweepRadians) <= 2 * Math.Tau =>
                    CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
                _ => (CellGridPiece?)null,
            };
            if (piece is not { } read || !FinitePoint(read.Start) || !FinitePoint(read.End))
                return null;
            pieces[i] = read;
        }
        return pieces;
    }

    private static bool Meet(CellGridPiece a, CellGridPiece b, double tolerance)
    {
        Span<Point2d> cross = stackalloc Point2d[2];
        var count = CarrierCrossings(a, b, cross);
        foreach (var p in cross[..count])
            if (a.DistanceTo(p) <= tolerance && b.DistanceTo(p) <= tolerance)
                return true;
        return HasNearCandidate(a, b, tolerance) || HasNearCandidate(b, a, tolerance);
    }

    private static bool HasNearCandidate(CellGridPiece x, CellGridPiece y, double tolerance)
    {
        if (y.DistanceTo(x.Start) <= tolerance || y.DistanceTo(x.End) <= tolerance)
            return true;
        if (!x.IsArc)
            return false;
        var toward = y.Center.OffsetFrom(x.Center);
        if (!y.IsArc)
        {
            var line = y.End.OffsetFrom(y.Start);
            var length = line.LengthSquared;
            if (!(length > 0))
                return false;
            toward = y.Start.Along(line, x.Center.OffsetFrom(y.Start).Dot(line) / length).OffsetFrom(x.Center);
        }
        if (UnitDirection(toward) is not { } unit)
            return false;
        var plus = x.Center.Along(unit, x.Radius);
        var minus = x.Center.Along(unit, -x.Radius);
        return x.DistanceTo(plus) <= tolerance && y.DistanceTo(plus) <= tolerance ||
               x.DistanceTo(minus) <= tolerance && y.DistanceTo(minus) <= tolerance;
    }

    private static int CarrierCrossings(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        if (!a.IsArc && !b.IsArc)
        {
            var u = a.End.OffsetFrom(a.Start);
            var v = b.End.OffsetFrom(b.Start);
            var cross = u.Cross(v);
            if (cross == 0)
                return 0;
            hits[0] = a.Start.Along(u, b.Start.OffsetFrom(a.Start).Cross(v) / cross);
            return 1;
        }
        if (a.IsArc && b.IsArc)
        {
            var delta = b.Center.OffsetFrom(a.Center);
            var distance = delta.Length;
            if (!(distance > 0 && double.IsFinite(distance) && distance <= a.Radius + b.Radius &&
                  distance >= Math.Abs(a.Radius - b.Radius)))
                return 0;
            var unit = delta * (1 / distance);
            var along = (distance * distance + a.Radius * a.Radius - b.Radius * b.Radius) / (2 * distance);
            var scale = Math.Sqrt(Math.Max(0, a.Radius * a.Radius - along * along));
            var foot = a.Center.Along(unit, along);
            var across = new Vector2d(-unit.Y, unit.X);
            hits[0] = foot.Along(across, scale);
            hits[1] = foot.Along(across, -scale);
            return 2;
        }
        var line = a.IsArc ? b : a;
        var arc = a.IsArc ? a : b;
        var direction = line.End.OffsetFrom(line.Start);
        var squared = direction.LengthSquared;
        if (!(squared > 0))
            return 0;
        var onLine = line.Start.Along(direction, arc.Center.OffsetFrom(line.Start).Dot(direction) / squared);
        var heightSquared = arc.Radius * arc.Radius - onLine.DistanceSquaredTo(arc.Center);
        if (heightSquared < 0)
            return 0;
        var fraction = Math.Sqrt(heightSquared) / Math.Sqrt(squared);
        hits[0] = onLine.Along(direction, fraction);
        hits[1] = onLine.Along(direction, -fraction);
        return 2;
    }

    private static bool IsCovered(CellGridPiece a, CellGridPiece[] others, double tolerance)
    {
        var length = a.IsArc ? Math.Abs(a.Sweep) : a.Length;
        var slack = a.IsArc ? tolerance / a.Radius : tolerance;
        var spans = new List<ParameterInterval>();
        foreach (var b in others)
        {
            if (a.IsArc != b.IsArc)
                continue;
            if (!a.IsArc)
            {
                if (UnitDirection(a.End.OffsetFrom(a.Start)) is not { } da ||
                    UnitDirection(b.End.OffsetFrom(b.Start)) is not { } db ||
                    Math.Abs(da.Cross(b.Start.OffsetFrom(a.Start))) > tolerance ||
                    Math.Abs(da.Cross(b.End.OffsetFrom(a.Start))) > tolerance ||
                    Math.Abs(db.Cross(a.Start.OffsetFrom(b.Start))) > tolerance ||
                    Math.Abs(db.Cross(a.End.OffsetFrom(b.Start))) > tolerance)
                    continue;
                spans.Add(new(b.Start.OffsetFrom(a.Start).Dot(da), b.End.OffsetFrom(a.Start).Dot(da)));
            }
            else if (a.Center.DistanceTo(b.Center) + Math.Abs(a.Radius - b.Radius) <= tolerance)
            {
                var radial = b.Start.OffsetFrom(a.Center);
                var start = (Math.Atan2(radial.Y, radial.X) - a.StartAngle) * Math.CopySign(1, a.Sweep) % Math.Tau;
                if (start < 0)
                    start += Math.Tau;
                var end = start + Math.CopySign(Math.Abs(b.Sweep), a.Sweep * b.Sweep);
                spans.Add(new(start, end));
                spans.Add(new(start - Math.Tau, end - Math.Tau));
                spans.Add(new(start + Math.Tau, end + Math.Tau));
            }
        }
        spans.Sort(static (x, y) => x.Min.CompareTo(y.Min));
        var reach = 0d;
        foreach (var span in spans)
        {
            if (span.Min > reach + slack)
                break;
            reach = Math.Max(reach, span.Max);
        }
        return reach >= length - slack;
    }

    private static Vector2d? UnitDirection(Vector2d v) =>
        v.Length is > 0 and < double.PositiveInfinity ? v * (1 / v.Length) : null;

    private static bool FinitePoint(Point2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);
}
