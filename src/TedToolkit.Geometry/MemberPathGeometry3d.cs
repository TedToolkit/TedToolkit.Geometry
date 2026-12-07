// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts traversal, section planes and clearance in SolidCore's sweep/member.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.MemberPathPiece3d;

namespace TedToolkit.Geometry;

/// <summary>Identifies the geometric reason a member path or section was refused.</summary>
public enum MemberPathError
{
    /// <summary>The operation succeeded.</summary>
    None,
    /// <summary>A line is degenerate or outside the coordinate limits.</summary>
    Line,
    /// <summary>An arc's exact geometry is inconsistent or unsupported.</summary>
    Arc,
    /// <summary>The section frame could not be constructed.</summary>
    Frame,
    /// <summary>The indicated piece does not meet the previous piece.</summary>
    Connection,
    /// <summary>The indicated piece is not tangent to the previous piece.</summary>
    Tangency,
    /// <summary>The path has no distinct terminal ends.</summary>
    Closed,
    /// <summary>The section reaches the axis of the indicated bend.</summary>
    Bend,
    /// <summary>The profile could not be enclosed directionally.</summary>
    Profile,
    /// <summary>The piece count is outside one through one thousand.</summary>
    Count,
}

/// <summary>A member-path result with the zero-based piece index when one caused the refusal.</summary>
public readonly record struct MemberPathResult(MemberPathError Error, int? PieceIndex = null)
{
    /// <summary>Gets whether the operation succeeded.</summary>
    public bool Succeeded => Error == MemberPathError.None;
}

/// <summary>Orients stock paths and prepares their exact section geometry.</summary>
public static class MemberPathGeometry3d
{
    /// <summary>The strict minimum length, radius and arc angle admitted by the stock path.</summary>
    public const double MinimumLength = 1e-6;
    /// <summary>The section uses the fixed vertical reference when the projected up direction is this small.</summary>
    public const double VerticalTolerance = 1e-6;
    /// <summary>The maximum number of pieces in a stock path.</summary>
    public const int MaximumPieces = 1000;
    private static readonly double MinimumTangentDot = Math.Cos(1e-6);
    private static readonly Vector3d WorldX = new(1, 0, 0);
    private static readonly Vector3d WorldUp = new(0, 0, 1);

    /// <summary>Reverses individual pieces as needed to traverse a single open tangent chain in input order.</summary>
    /// <remarks>The returned path owns its pieces. A failed orientation returns no partial path.</remarks>
    public static MemberPathResult Orient(ReadOnlySpan<MemberPathPiece3d> pieces, out ImmutableArray<MemberPathPiece3d> oriented)
    {
        oriented = [];
        var valid = ValidatePieces(pieces);
        if (!valid.Succeeded)
            return valid;
        var result = ImmutableArray.CreateBuilder<MemberPathPiece3d>(pieces.Length);
        var first = pieces[0];
        if (pieces.Length > 1)
        {
            var next = pieces[1];
            if (Math.Min(Distance(first.Start, next.Start), Distance(first.Start, next.End)) <
                Math.Min(Distance(first.End, next.Start), Distance(first.End, next.End)))
                first = first.Reverse();
        }
        result.Add(first);
        for (var i = 1; i < pieces.Length; i++)
        {
            var previous = result[^1];
            var piece = pieces[i];
            if (Distance(piece.End, previous.End) < Distance(piece.Start, previous.End))
                piece = piece.Reverse();
            if (Distance(piece.Start, previous.End) > MinimumLength)
                return new(MemberPathError.Connection, i);
            if (piece.StartTangent.Dot(previous.EndTangent) < MinimumTangentDot)
                return new(MemberPathError.Tangency, i);
            result.Add(piece);
        }
        if (Distance(first.Start, result[^1].End) <= MinimumLength)
            return new(MemberPathError.Closed);
        oriented = result.MoveToImmutable();
        return default;
    }

    /// <summary>Gets the turned section axes, with Y nearest world up before applying the turn.</summary>
    /// <remarks>For a vertical member the starting X axis is world X.</remarks>
    public static bool TryGetAxes(Vector3d direction, double turnRadians, out (Vector3d X, Vector3d Y) axes)
    {
        axes = default;
        if (!double.IsFinite(turnRadians) || !TryUnit(direction, out var tangent))
            return false;
        var up = WorldUp.Subtract(tangent.Scale(WorldUp.Dot(tangent)));
        var (x, y) = Length(up) > VerticalTolerance && TryUnit(up, out var unitUp)
            ? (unitUp.Cross(tangent), unitUp) : (WorldX, tangent.Cross(WorldX));
        var (sin, cos) = Math.SinCos(turnRadians);
        axes = (x.Scale(cos).Add(y.Scale(sin)), y.Scale(cos).Subtract(x.Scale(sin)));
        return true;
    }

    /// <summary>Constructs the first section plane through the selected profile anchor.</summary>
    public static bool TryGetSectionPlane(MemberPathPiece3d first, Point2d anchor, double turnRadians, out Frame3d section)
    {
        section = default;
        if (!TryGetAxes(first.StartTangent, turnRadians, out var axes))
            return false;
        var origin = OffsetAnchor(first.Start, anchor, axes.X, axes.Y);
        return TryUnit(axes.X, out var x) && TryUnit(x.Cross(axes.Y), out var normal) && TryUnit(normal.Cross(x), out var y) &&
            Frame3d.TryReadOrthonormalAxes(origin, x, y, out section);
    }

    /// <summary>Transports the first section through each bend and returns the terminal frames.</summary>
    /// <remarks>The origin of each frame is shifted so the local anchor lies on its path endpoint. Normals point along travel.</remarks>
    public static MemberPathResult GetTerminalPlanes(ReadOnlySpan<MemberPathPiece3d> path, Point2d anchor, double turnRadians,
        out (Frame3d Start, Frame3d End) sections)
    {
        sections = default;
        var valid = ValidatePieces(path);
        if (!valid.Succeeded)
            return valid;
        if (!TryGetSectionPlane(path[0], anchor, turnRadians, out var start))
            return new(MemberPathError.Frame);
        var (x, y) = (start.XAxis, start.YAxis);
        foreach (var piece in path)
            if (piece.Segment.Rotation is { } arc)
                Transport(arc, ref x, ref y);
        var final = path[^1];
        if (!TryUnit(final.EndTangent, out var axis) || !TryUnit(x.Subtract(axis.Scale(x.Dot(axis))), out x) ||
            !TryUnit(axis.Cross(x), out var up) || up.Dot(y) <= 0 ||
            !Frame3d.TryReadOrthonormalAxes(OffsetAnchor(final.End, anchor, x, up), x, up, out var end))
            return new(MemberPathError.Frame);
        sections = (start, end);
        return default;
    }

    /// <summary>Checks each bend axis against an outward enclosure of the transported profile.</summary>
    /// <remarks>The outer loop encloses the material. Circular arcs use their supporting circle and other segments use their control hulls.</remarks>
    public static MemberPathResult CheckBendClearance(ReadOnlySpan<MemberPathPiece3d> path, PlanarProfileRegion region,
        Point2d anchor, double turnRadians)
    {
        ArgumentNullException.ThrowIfNull(region);
        var valid = ValidatePieces(path);
        if (!valid.Succeeded)
            return valid;
        if (!anchor.IsFinite || !TryGetAxes(path[0].StartTangent, turnRadians, out var axes))
            return new(MemberPathError.Frame);
        if (!TryGetInwardBound(region.Outer, anchor, 1, 0, out _))
            return new(MemberPathError.Profile);
        var (x, y) = axes;
        for (var i = 0; i < path.Length; i++)
        {
            if (path[i].Segment.Rotation is not { } arc)
                continue;
            var offset = path[i].Start.OffsetFrom(arc.Center);
            if (!TryUnit(offset, out var radial))
                return new(MemberPathError.Arc, i);
            if (!TryGetInwardBound(region.Outer, anchor, Dot(x, radial), Dot(y, radial), out var inward))
                return new(MemberPathError.Profile);
            if (Length(offset) + inward <= MinimumLength + .002)
                return new(MemberPathError.Bend, i);
            Transport(arc, ref x, ref y);
        }
        return default;
    }

    private static bool TryGetInwardBound(PlanarProfileLoop loop, Point2d anchor, RoundedInterval dx, RoundedInterval dy,
        out double inward)
    {
        inward = default;
        if (loop is null)
            return false;
        var low = double.PositiveInfinity;
        foreach (var segment in loop.Segments)
        {
            switch (segment)
            {
                case ProfileLine line when Include(line.Start) && Include(line.End):
                    break;
                case ProfileArc arc when double.IsFinite(arc.Radius) && double.IsFinite(arc.StartAngleRadians) &&
                                         double.IsFinite(arc.SweepRadians) && Include(arc.Center):
                    var squared = dx.Square() + dy.Square();
                    var radius = Math.Abs(arc.Radius) * RoundedInterval.Outward(
                        Math.Sqrt(Math.Max(0, squared.Low)), Math.Sqrt(squared.High));
                    var bound = Project(arc.Center) - radius;
                    if (!IsFinite(bound))
                        return false;
                    low = Math.Min(low, bound.Low);
                    break;
                case ProfileBezier bezier:
                    foreach (var control in bezier.Controls)
                        if (!Include(control))
                            return false;
                    break;
                case ProfileConic conic when double.IsFinite(conic.Weight) && conic.Weight > 0 &&
                    Include(conic.First) && Include(conic.Apex) && Include(conic.Last):
                    break;
                default:
                    return false;
            }
        }
        if (!double.IsFinite(low))
            return false;
        inward = Math.Min(low, 0);
        return true;

        RoundedInterval Project(Point2d point) =>
            ((RoundedInterval)point.X - anchor.X) * dx + ((RoundedInterval)point.Y - anchor.Y) * dy;

        bool Include(Point2d point)
        {
            if (!point.IsFinite)
                return false;
            var bound = Project(point);
            if (!IsFinite(bound))
                return false;
            low = Math.Min(low, bound.Low);
            return true;
        }
    }

    private static MemberPathResult ValidatePieces(ReadOnlySpan<MemberPathPiece3d> path)
    {
        if (path.Length is < 1 or > MaximumPieces)
            return new(MemberPathError.Count);
        for (var i = 0; i < path.Length; i++)
            if (!path[i].IsValid)
                return new(MemberPathError.Line, i);
        return default;
    }

    private static Point3d OffsetAnchor(Point3d end, Point2d anchor, Vector3d x, Vector3d y) =>
        end.Along(x, -anchor.X).Along(y, -anchor.Y);

    private static void Transport(SweepPathRotation arc, ref Vector3d x, ref Vector3d y)
    {
        x = Rotate(x, arc.Axis, arc.AngleRadians);
        y = Rotate(y, arc.Axis, arc.AngleRadians);
    }

    private static RoundedInterval Dot(Vector3d a, Vector3d b) =>
        (RoundedInterval)a.X * b.X + (RoundedInterval)a.Y * b.Y + (RoundedInterval)a.Z * b.Z;
    private static bool IsFinite(RoundedInterval interval) =>
        double.IsFinite(interval.Low) && double.IsFinite(interval.High) && interval.Low <= interval.High;
}
