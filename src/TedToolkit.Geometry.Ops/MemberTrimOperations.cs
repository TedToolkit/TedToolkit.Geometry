// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the workflow in SolidCore's solidcore-ops/src/frame_trim.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Convert.MemberTrimConverter;

namespace TedToolkit.Geometry.Ops;

/// <summary>The outcome of resolving a set of straight member trim targets.</summary>
public enum MemberTrimStatus
{
    /// <summary>At least one target determined a new cut.</summary>
    Success,
    /// <summary>The member or a target was refused by the geometric operation.</summary>
    Geometry,
    /// <summary>Two targets both move the same end.</summary>
    SameEnd,
    /// <summary>No target meets the member.</summary>
    MeetsNone,
}

/// <summary>A trim outcome with its geometric cause or conflicting zero-based target indices when applicable.</summary>
public readonly record struct MemberTrimResult(MemberTrimStatus Status, MemberTrimError Error = MemberTrimError.None,
    int? TargetIndex = null, int? ConflictingTargetIndex = null, MemberEndRecord? End = null)
{
    /// <summary>Gets whether the request produced an unambiguous set of cuts.</summary>
    public bool Succeeded => Status == MemberTrimStatus.Success;
}

/// <summary>Prepares portable extrusion extents, trim cuts and coping geometry for straight stock.</summary>
public static class MemberTrimOperations
{
    /// <summary>Lays out the portable section at the line's start and retains the section bounds.</summary>
    public static MemberTrimError Create(FrameRecord section, Coordinate3 start, Coordinate3 end, Coordinate2 min, Coordinate2 max,
        out StraightMemberRecord member)
    {
        member = default;
        if (!TryReadSection(section, out var frame) ||
            !StraightMember3d.TryCreate(frame, new(Read(start), Read(end)), ReadBounds(min, max), out var stock))
            return MemberTrimError.Degenerate;
        member = ToRecord(stock);
        return MemberTrimError.None;
    }

    /// <summary>Gets the centerline and its crossings with the current end planes.</summary>
    public static MemberTrimError GetAxis(StraightMemberRecord source, MemberEndPlanesRecord ends, out MemberTrimAxisRecord axis)
    {
        axis = default;
        if (!TryToKernel(source, out var member))
            return MemberTrimError.Degenerate;
        var result = MemberTrimGeometry3d.GetAxis(member, ReadEnds(ends), out var geometry);
        if (result == MemberTrimError.None)
            axis = new(Write(geometry.Center), geometry.Start, geometry.End, geometry.Length);
        return result;
    }

    /// <summary>Gets the extrusion interval that contains the section before cutting any slanted ends.</summary>
    public static MemberTrimError GetExtent(StraightMemberRecord source, MemberEndPlanesRecord ends, out MemberTrimExtentRecord extent)
    {
        extent = default;
        if (!TryToKernel(source, out var member))
            return MemberTrimError.Degenerate;
        var result = MemberTrimGeometry3d.GetExtent(member, ReadEnds(ends), out var geometry);
        if (result == MemberTrimError.None)
            extent = new(geometry.From, geometry.To, geometry.CutStart, geometry.CutEnd);
        return result;
    }

    /// <summary>Resolves the requested cuts in target order, refusing competing targets for the same end.</summary>
    /// <remarks>A target that misses the member contributes no cut. Output is assigned only when the full request succeeds.</remarks>
    public static MemberTrimResult Trim(StraightMemberRecord source, MemberEndPlanesRecord ends, MemberEndRecord end,
        ReadOnlySpan<MemberTrimTargetRecord> targets, double gap, out MemberTrimCutsRecord cuts)
    {
        cuts = default;
        if (!TryToKernel(source, out var member))
            return new(MemberTrimStatus.Geometry, MemberTrimError.Degenerate);
        var error = MemberTrimGeometry3d.GetAxis(member, ReadEnds(ends), out var axis);
        if (error != MemberTrimError.None)
            return new(MemberTrimStatus.Geometry, error);
        MemberCutPlaneRecord? start = null, finish = null;
        int? startIndex = null, endIndex = null;
        for (var i = 0; i < targets.Length; i++)
        {
            error = Resolve(member, axis, (MemberEnd)end, targets[i], gap, out var cut);
            if (error != MemberTrimError.None)
                return new(MemberTrimStatus.Geometry, error, i);
            if (cut is not { } selected)
                continue;
            var isStart = selected.End == MemberEnd.Start;
            var previous = isStart ? startIndex : endIndex;
            if (previous is { } conflict)
                return new(MemberTrimStatus.SameEnd, TargetIndex: conflict, ConflictingTargetIndex: i, End: (MemberEndRecord)selected.End);
            if (isStart)
            {
                startIndex = i;
                start = WritePlane(selected.Plane);
            }
            else
            {
                endIndex = i;
                finish = WritePlane(selected.Plane);
            }
        }
        if (start is null && finish is null)
            return new(MemberTrimStatus.MeetsNone);
        cuts = new(start, finish);
        return default;
    }

    /// <summary>Extends an end beyond the coping target and identifies original and extended material.</summary>
    public static MemberTrimError GetRunOn(StraightMemberRecord source, MemberEndPlanesRecord ends, MemberEndRecord end,
        Coordinate3 min, Coordinate3 max, Coordinate2 inside, out MemberRunOnRecord runOn)
    {
        runOn = default;
        if (!TryToKernel(source, out var member))
            return MemberTrimError.Degenerate;
        var error = MemberTrimGeometry3d.GetAxis(member, ReadEnds(ends), out var axis);
        if (error != MemberTrimError.None)
            return error;
        var bounds = new Bounds3d(min.X, min.Y, min.Z, max.X, max.Y, max.Z);
        var result = MemberTrimGeometry3d.RunOn(member, axis, (MemberEnd)end, bounds, ReadPoint(inside));
        runOn = new((MemberEndRecord)result.Cut.End, WritePlane(result.Cut.Plane), Write(result.Keep), Write(result.Past));
        return MemberTrimError.None;
    }

    /// <summary>Gets displacements giving the requested gap along and between the target's outward normals.</summary>
    public static ImmutableArray<Coordinate3> GetGapMoves(ReadOnlySpan<Coordinate3> normals, double gap)
    {
        var directions = new Vector3d[normals.Length];
        for (var i = 0; i < normals.Length; i++)
            directions[i] = ReadVector(normals[i]);
        return [.. MemberTrimGeometry3d.GetGapMoves(directions, gap).Select(Write)];
    }

    private static MemberTrimError Resolve(StraightMember3d member, MemberTrimAxis axis, MemberEnd end, MemberTrimTargetRecord target,
        double gap, out MemberEndCut? cut)
    {
        cut = null;
        switch (target)
        {
            case MemberTrimTargetRecord.Plane plane:
                cut = MemberTrimGeometry3d.TrimToPlane(member, axis, end, ReadPlane(plane.Frame), gap);
                return MemberTrimError.None;
            case MemberTrimTargetRecord.Point point:
                cut = MemberTrimGeometry3d.TrimToPoint(member, axis, end, Read(point.Position), gap);
                return MemberTrimError.None;
            case MemberTrimTargetRecord.Line line:
                return MemberTrimGeometry3d.TrimToLine(member, axis, end, new(Read(line.Position), ReadVector(line.Direction)), gap, out cut);
            case MemberTrimTargetRecord.Member other:
                if (!TryToKernel(other.Stock, out var stock))
                    return MemberTrimError.Degenerate;
                var error = MemberTrimGeometry3d.GetAxis(stock, ReadEnds(other.Ends), out var otherAxis);
                return error != MemberTrimError.None ? error :
                    MemberTrimGeometry3d.Butt(member, axis, end, stock, otherAxis, (MemberSide?)other.Side, gap, out cut);
            default:
                return MemberTrimError.Degenerate;
        }
    }
}
