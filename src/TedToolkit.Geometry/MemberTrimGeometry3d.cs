// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/member.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Which end moves when a member is trimmed or extended.</summary>
public enum MemberEnd
{
    /// <summary>The end nearer the target, with ties favoring the start.</summary>
    Nearer,
    /// <summary>The original starting end.</summary>
    Start,
    /// <summary>The original finishing end.</summary>
    End,
}

/// <summary>A side of the section box in its authored frame.</summary>
public enum MemberSide
{
    /// <summary>The positive X side.</summary>
    Right,
    /// <summary>The negative X side.</summary>
    Left,
    /// <summary>The positive Y side.</summary>
    Top,
    /// <summary>The negative Y side.</summary>
    Bottom,
}

/// <summary>A geometric refusal when calculating a cut or extrusion.</summary>
public enum MemberTrimError
{
    /// <summary>The operation succeeded.</summary>
    None,
    /// <summary>The member layout or target direction is degenerate.</summary>
    Degenerate,
    /// <summary>The target plane or line runs along the member.</summary>
    RunsAlong,
    /// <summary>An end plane is invalid, nearly parallel, or faces inward.</summary>
    WrongWay,
    /// <summary>An end exceeds the permitted reach from the original start.</summary>
    TooFar,
    /// <summary>The ends cross or leave insufficient material within the section.</summary>
    EndsCross,
    /// <summary>The chosen target member side faces away from the kept end.</summary>
    FacesAway,
}

/// <summary>The optional cuts at the two ends of a member, with normals pointing out of it.</summary>
public readonly record struct MemberEndPlanes(Plane3d? Start, Plane3d? End);

/// <summary>The section center at the original start and where the two end planes cross its line.</summary>
public readonly record struct MemberTrimAxis(Point3d Center, double Start, double End)
{
    /// <summary>Gets the signed distance between the two crossings.</summary>
    public double Length => End - Start;
}

/// <summary>The enlarged extrusion interval and the ends that require a slanted cut.</summary>
public readonly record struct MemberTrimExtent(double From, double To, bool CutStart, bool CutEnd);

/// <summary>The end to move and the new outward cut plane.</summary>
public readonly record struct MemberEndCut(MemberEnd End, Plane3d Plane);

/// <summary>The extended cut and two points for identifying material after coping.</summary>
public readonly record struct MemberRunOn(MemberEndCut Cut, Point3d Keep, Point3d Past);

/// <summary>Computes trim geometry for straight frame members.</summary>
public static class MemberTrimGeometry3d
{
    /// <summary>The smallest absolute normal component along a member that can cut it.</summary>
    public const double MinimumCrossing = 1e-6;
    /// <summary>The largest permitted distance from the original line start to an end plane.</summary>
    public const double MaximumReach = 1e6;
    private const double AlongsideSquared = 1e-12;

    /// <summary>Gets the centerline and where the supplied end planes cross it.</summary>
    public static MemberTrimError GetAxis(StraightMember3d member, MemberEndPlanes ends, out MemberTrimAxis axis)
    {
        axis = default;
        if (!(member.Length > 0))
            return MemberTrimError.Degenerate;
        var center = member.At(member.SectionBounds.Midpoint);
        double start = 0, end = member.Length;
        if ((ends.Start is { } first && !TryCross(member.Direction, center, first, out start)) ||
            (ends.End is { } last && !TryCross(member.Direction, center, last, out end)))
            return MemberTrimError.RunsAlong;
        axis = new(center, start, end);
        return MemberTrimError.None;
    }

    /// <summary>Gets the range that contains the whole section before either slanted cut is made.</summary>
    /// <remarks>Corresponding box corners decide whether the ends cross. Their projected parameter ranges can overlap.</remarks>
    public static MemberTrimError GetExtent(StraightMember3d member, MemberEndPlanes ends, out MemberTrimExtent extent)
    {
        extent = default;
        if (!(member.Length > 0))
            return MemberTrimError.Degenerate;
        var lo = member.SectionBounds.Min;
        var hi = member.SectionBounds.Max;
        ReadOnlySpan<Point3d> corners =
            [member.At(lo), member.At(new(hi.X, lo.Y)), member.At(hi), member.At(new(lo.X, hi.Y))];
        Span<double> start = stackalloc double[4];
        Span<double> end = stackalloc double[4];
        if (!ReadReach(member.Direction, ends.Start, corners, 0, true, start) ||
            !ReadReach(member.Direction, ends.End, corners, member.Length, false, end))
            return MemberTrimError.WrongWay;
        for (var i = 0; i < corners.Length; i++)
            if (!(Math.Abs(start[i]) <= MaximumReach && Math.Abs(end[i]) <= MaximumReach))
                return MemberTrimError.TooFar;
        for (var i = 0; i < corners.Length; i++)
            if (!(end[i] - start[i] > MemberPathGeometry3d.MinimumLength))
                return MemberTrimError.EndsCross;
        var (startMin, startMax, cutStart) = ReadSpan(start);
        var (endMin, endMax, cutEnd) = ReadSpan(end);
        extent = new(cutStart ? startMin - (startMax - startMin) - 1 : startMin,
            cutEnd ? endMax + (endMax - endMin) + 1 : endMax, cutStart, cutEnd);
        return MemberTrimError.None;
    }

    /// <summary>Computes the outward cut plane for moving the selected end to a target plane.</summary>
    public static MemberEndCut? TrimToPlane(StraightMember3d member, MemberTrimAxis axis, MemberEnd end, Plane3d plane, double gap)
    {
        if (!TryCross(member.Direction, axis.Center, plane, out var parameter) ||
            !plane.Normal.TryUnitize(out var normal))
            return null;
        var which = PickEnd(parameter, axis, end);
        if (normal.Dot(KeptDirection(member.Direction, which)) < 0)
            normal = normal.Scale(-1);
        return BuildCut(plane.Origin, normal, gap, which);
    }

    /// <summary>Moves the selected end to a cut square to the member at a target point.</summary>
    public static MemberEndCut? TrimToPoint(StraightMember3d member, MemberTrimAxis axis, MemberEnd end, Point3d point, double gap) =>
        TrimToPlane(member, axis, end, new(point, member.Direction), gap);

    /// <summary>Moves the selected end to the plane through a target line that is closest to square with the member.</summary>
    public static MemberTrimError TrimToLine(StraightMember3d member, MemberTrimAxis axis, MemberEnd end, Line3d target, double gap,
        out MemberEndCut? cut)
    {
        cut = null;
        if (!target.Direction.TryUnitize(out var along))
            return MemberTrimError.Degenerate;
        var normal = member.Direction.Subtract(along.Scale(member.Direction.Dot(along)));
        if (!(normal.Length >= MinimumCrossing))
            return MemberTrimError.RunsAlong;
        cut = TrimToPlane(member, axis, end, new(target.Origin, normal), gap);
        return MemberTrimError.None;
    }

    /// <summary>Computes a butt cut against a side of a target member where their middle lines meet.</summary>
    /// <remarks>A null side chooses the one facing the kept end. A target that the member misses yields no cut.</remarks>
    public static MemberTrimError Butt(StraightMember3d member, MemberTrimAxis axis, MemberEnd end, StraightMember3d target,
        MemberTrimAxis targetAxis, MemberSide? side, double gap, out MemberEndCut? cut)
    {
        cut = null;
        var direction = member.Direction;
        if (!(direction.Cross(target.Direction).LengthSquared > AlongsideSquared))
            return MemberTrimError.None;
        LineClosestApproach? crossing;
        try
        {
            crossing = new Line3d(axis.Center, direction).FindClosestApproach(new(targetAxis.Center, target.Direction));
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return MemberTrimError.None;
        }
        if (crossing is not { } intersection)
            return MemberTrimError.None;
        var local = target.Section.ToLocal(axis.Center.Along(direction, intersection.FirstParameter));
        var bounds = target.SectionBounds;
        var tolerance = 1e-6 * (1 + bounds.Size.Length + target.Length);
        if (!(local.X >= bounds.Min.X - tolerance && local.X <= bounds.Max.X + tolerance &&
              local.Y >= bounds.Min.Y - tolerance && local.Y <= bounds.Max.Y + tolerance &&
              intersection.SecondParameter >= targetAxis.Start - tolerance && intersection.SecondParameter <= targetAxis.End + tolerance))
            return MemberTrimError.None;

        var which = PickEnd(intersection.FirstParameter, axis, end);
        var keep = KeptDirection(direction, which);
        var x = target.Section.XAxis;
        var y = target.Section.YAxis;
        var origin = target.Section.Origin;
        ReadOnlySpan<(Vector3d Normal, Point3d Point)> sides =
        [
            (x, origin.Along(x, bounds.Max.X)), (x.Scale(-1), origin.Along(x, bounds.Min.X)),
            (y, origin.Along(y, bounds.Max.Y)), (y.Scale(-1), origin.Along(y, bounds.Min.Y)),
        ];
        var selected = (int)(side ?? MemberSide.Right);
        if ((uint)selected >= (uint)sides.Length)
            return MemberTrimError.None;
        if (side is null)
            for (var i = 1; i < sides.Length; i++)
                if (sides[i].Normal.Dot(keep) >= sides[selected].Normal.Dot(keep))
                    selected = i;
        var (normal, point) = sides[selected];
        if (!(normal.Dot(keep) >= MinimumCrossing))
            return MemberTrimError.FacesAway;
        if (normal.TryUnitize(out var unit))
            cut = BuildCut(point, unit, gap, which);
        return MemberTrimError.None;
    }

    /// <summary>Gets the section's run-on cut beyond a coping target's box and two material witnesses.</summary>
    public static MemberRunOn RunOn(StraightMember3d member, MemberTrimAxis axis, MemberEnd end, Bounds3d bounds, Point2d inside)
    {
        var direction = member.Direction;
        double Along(Point3d point) => point.OffsetFrom(axis.Center).Dot(direction);
        var which = PickEnd(Along(bounds.Midpoint), axis, end);
        var atStart = which == MemberEnd.Start;
        var reach = member.SectionBounds.Size.Length;
        var parameter = atStart ? axis.Start : axis.End;
        for (var i = 0; i < 8; i++)
        {
            var point = new Point3d((i & 1) == 0 ? bounds.Min.X : bounds.Max.X, (i & 2) == 0 ? bounds.Min.Y : bounds.Max.Y,
                (i & 4) == 0 ? bounds.Min.Z : bounds.Max.Z);
            var cornerParameter = Along(point);
            parameter = atStart ? double.MinNumber(parameter, cornerParameter) : double.MaxNumber(parameter, cornerParameter);
        }
        parameter += atStart ? -reach : reach;
        var inward = Math.Min(reach, axis.Length * .5);
        var keep = atStart ? axis.End - inward : axis.Start + inward;
        var past = parameter + (atStart ? 1 : -1) * reach * .5;
        var plane = new Plane3d(axis.Center.Along(direction, parameter), KeptDirection(direction, which).Scale(-1));
        return new(new(which, plane), member.At(inside, keep), member.At(inside, past));
    }

    /// <summary>Gets the displacements for copying a coping target by a specified gap along its faces and between pairs of faces.</summary>
    /// <remarks>Normals must be outward unit directions. The result retains first occurrence order and includes every eligible pair.</remarks>
    public static ImmutableArray<Vector3d> GetGapMoves(ReadOnlySpan<Vector3d> normals, double gap)
    {
        var distinct = new List<Vector3d>();
        foreach (var normal in normals)
            if (normal.IsFinite && !distinct.Exists(previous => previous.Dot(normal) > 1 - 1e-9))
                distinct.Add(normal);
        var moves = ImmutableArray.CreateBuilder<Vector3d>();
        foreach (var normal in distinct)
            moves.Add(normal.Scale(gap));
        for (var i = 0; i < distinct.Count; i++)
            for (var j = i + 1; j < distinct.Count; j++)
            {
                var first = distinct[i];
                var second = distinct[j];
                var dot = first.Dot(second);
                if (dot > -.5)
                    moves.Add(first.Add(second).Scale(gap / (1 + dot)));
            }
        return moves.ToImmutable();
    }

    private static bool ReadReach(Vector3d direction, Plane3d? end, ReadOnlySpan<Point3d> corners, double initial,
        bool start, Span<double> reach)
    {
        if (end is not { } plane)
        {
            reach.Fill(initial);
            return true;
        }
        var component = plane.Normal.Dot(direction);
        if (!plane.Normal.IsFinite || !plane.Origin.IsFinite || !(Math.Abs(component) >= MinimumCrossing) ||
            (component < 0) != start)
            return false;
        for (var i = 0; i < corners.Length; i++)
            reach[i] = plane.Origin.OffsetFrom(corners[i]).Dot(plane.Normal) / component;
        return true;
    }

    private static (double Min, double Max, bool Slanted) ReadSpan(ReadOnlySpan<double> values)
    {
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var value in values)
        {
            min = Math.Min(min, value);
            max = Math.Max(max, value);
        }
        return max - min > 1e-9 * (1 + Math.Abs(min)) ? (min, max, true) : (min, min, false);
    }

    private static bool TryCross(Vector3d direction, Point3d position, Plane3d plane, out double t)
    {
        t = default;
        var dot = direction.Dot(plane.Normal);
        if (!(Math.Abs(dot) >= MinimumCrossing) || !plane.Normal.IsFinite || !plane.Origin.IsFinite || !position.IsFinite)
            return false;
        t = plane.Origin.OffsetFrom(position).Dot(plane.Normal) / dot;
        return double.IsFinite(t);
    }

    private static MemberEnd PickEnd(double parameter, MemberTrimAxis axis, MemberEnd end) => end switch
    {
        MemberEnd.End => MemberEnd.End,
        MemberEnd.Nearer when Math.Abs(parameter - axis.Start) > Math.Abs(parameter - axis.End) => MemberEnd.End,
        _ => MemberEnd.Start,
    };

    private static Vector3d KeptDirection(Vector3d direction, MemberEnd end) => end == MemberEnd.Start ? direction : direction.Scale(-1);

    private static MemberEndCut? BuildCut(Point3d point, Vector3d inward, double gap, MemberEnd end)
    {
        var shifted = point.Along(inward, gap);
        return shifted.IsFinite ? new(end, new(shifted, inward.Scale(-1))) : null;
    }
}
