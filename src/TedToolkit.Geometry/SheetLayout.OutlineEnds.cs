// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts outline_end, carried and side_reach in crates/feature-sheet-metal/src/flat/layout.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Identifies why a free bend end cannot follow the panel outlines.</summary>
public enum SheetOutlineEndFailure
{
    /// <summary>An outline follows the tangent line or turns back before reaching the sharp.</summary>
    OutlineEnd,
    /// <summary>The image of the outline cannot be certified within the bend-end tolerance.</summary>
    OutlineFit,
}

/// <summary>Reports a free end that cannot be developed along its panel outlines.</summary>
public sealed class SheetOutlineEndException : InvalidOperationException
{
    internal SheetOutlineEndException(int joint, bool atStart, SheetOutlineEndFailure failure)
        : base($"The outline at the {(atStart ? "start" : "end")} of sheet joint {joint} could not be developed ({failure}).")
    {
        Joint = joint;
        AtStart = atStart;
        Failure = failure;
    }

    /// <summary>Gets the index of the bend joint.</summary>
    public int Joint { get; }

    /// <summary>Gets whether the issue is at the start along the joint.</summary>
    public bool AtStart { get; }

    /// <summary>Gets the reason for refusal.</summary>
    public SheetOutlineEndFailure Failure { get; }
}

public static partial class SheetLayout
{
    private const double BendReachTolerance = 1e-3;

    private static ImmutableArray<PlanarProfileSegment> ReadOutlineEnd(PlanarProfileRegion? first,
        PlanarProfileRegion? second, SheetDefinition sheet, SheetConnection.Bend bend, JointFrame frame,
        double from, double to, int joint, bool atStart, CancellationToken cancellationToken)
    {
        var wrap = BendWrap.Create(bend, sheet.Thickness, sheet.KFactor);
        var near = -wrap.Setback;
        var far = bend.GetAllowance(sheet.Thickness, sheet.KFactor) - wrap.Setback;
        var start = frame.At(from, near);
        var end = frame.At(to, far);
        if (!(bend.Datum == SheetBendDatum.Sharp && wrap.Setback > 0 && wrap.Radius > 0))
            return [new ProfileLine(start, end)];

        var forward = WalkOutline(first, frame, from, near, 1, cancellationToken);
        var backward = WalkOutline(second, frame, to, far, -1, cancellationToken);
        // A changed panel can leave an end off the boundary. In that case the
        // given ends still define a straight cut, whatever the other side does.
        if (forward is null || backward is null)
            return [new ProfileLine(start, end)];
        var left = Carry(forward, near, 1);
        var right = Carry(backward, far, -1);
        if (left is null || right is null)
            throw new SheetOutlineEndException(joint, atStart, SheetOutlineEndFailure.OutlineEnd);
        if (!(left[0].Start.DistanceTo(start) <= TearTolerance / 4 && right[0].Start.DistanceTo(end) <= TearTolerance / 4))
            throw FitFailure();

        left[0] = Snap(left[0], start, left[0].End);
        right[0] = Snap(right[0], end, right[0].End);
        var middle = left[^1].End;
        if (middle.DistanceTo(right[^1].End) > BendEdgeTolerance)
            left.Add(new ProfileLine(middle, right[^1].End));
        else
            right[^1] = Snap(right[^1], right[^1].Start, middle);

        var joined = ImmutableArray.CreateBuilder<PlanarProfileSegment>();
        foreach (var segment in left.Concat(right.AsEnumerable().Reverse().Select(s => s.Reverse())))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (joined.Count > 0 && joined[^1] is ProfileLine a && segment is ProfileLine b)
            {
                var u = a.End.OffsetFrom(a.Start);
                var v = b.End.OffsetFrom(b.Start);
                if (a.End.DistanceTo(b.Start) <= BendEdgeTolerance && u.Dot(v) > 0 &&
                    Math.Abs(u.Cross(v)) <= BendEdgeTolerance * Math.Max(u.Length, v.Length))
                {
                    joined[^1] = new ProfileLine(a.Start, b.End);
                    continue;
                }
            }
            joined.Add(segment);
        }
        return joined.ToImmutable();

        static PlanarProfileSegment Snap(PlanarProfileSegment piece, Point2d a, Point2d b) =>
            piece is ProfileBezier curve ? new ProfileBezier([a, curve.Controls[1], curve.Controls[2], b]) : new ProfileLine(a, b);

        SheetOutlineEndException FitFailure() => new(joint, atStart, SheetOutlineEndFailure.OutlineFit);

        List<PlanarProfileSegment>? Carry(IEnumerable<PlanarProfileSegment> walk, double tangent, int way)
        {
            var pieces = new List<ProfileLine>();
            foreach (var edge in walk)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var side = OutlineLine(edge, joint);
                var hit = OutlineMeeting(side, frame, tangent, tangent + way * wrap.Setback);
                if (hit is null)
                {
                    pieces.Add(side);
                    continue;
                }
                if (!hit.Value.Far)
                    return null;
                pieces.Add(new(side.Start, side.Evaluate(hit.Value.Parameter)));
                var output = new List<PlanarProfileSegment>();
                foreach (var piece in pieces)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!FollowOutlineLine(piece, frame, wrap, tangent, way, output, cancellationToken))
                        throw FitFailure();
                }
                return output;
            }
            return null;
        }
    }

    // For a line, only its first derivative contributes to hermite::fourth
    // (solidcore-develop/src/develop/hermite.rs). Every subinterval has the
    // same bound at the same width, so nodes' bisections give uniform spans.
    private static bool FollowOutlineLine(ProfileLine side, JointFrame frame, BendWrap wrap, double tangent, int way,
        List<PlanarProfileSegment> output, CancellationToken cancellationToken)
    {
        const double rounding = 64 * 2.2204460492503131e-16;
        const int maximumPieces = 1 << 14;
        var delta = side.End.OffsetFrom(side.Start);
        var r = wrap.Radius;
        var k = wrap.NeutralRadius / r;
        if (Math.Abs(frame.Parameters(side.Start).X - frame.Parameters(side.End).X) <= BendEdgeTolerance)
        {
            output.Add(new ProfileLine(Carry(side.Start).Point, Carry(side.End).Point));
            return true;
        }

        var x2 = 1 - 2 / Math.Sqrt(5);
        var bound = 24 * Math.Sqrt(x2) * (1 - x2) / FourthPower(1 + x2);
        var fourth = k / (r * r * r) * bound * (1 + rounding) *
                     FourthPower(delta.Length * (1 + rounding)) * (1 + rounding);
        var slack = rounding * (side.Start.DistanceTo(default) + delta.Length) * (Math.Max(1, k) * (1 + rounding));
        var count = 1;
        while (!(FourthPower(1d / count) / 384 * fourth * (1 + rounding) + slack <= TearTolerance / 2))
        {
            if (count >= maximumPieces)
                return false;
            count *= 2;
        }
        if (count > PlanarProfileLoop.MaximumSegmentCount - output.Count)
            return false;

        var inputs = Math.Max(side.Start.DistanceTo(default), side.End.DistanceTo(default)) + frame.Origin.DistanceTo(default);
        var step = 1d / count;
        var (p, d) = Carry(side.Start);
        for (var i = 1; i <= count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (q, e) = Carry(side.Evaluate(i * step));
            var cubic = new ProfileBezier([p, p.Along(d, step / 3), q.Along(e, -step / 3), q]);
            if (!(rounding * (inputs + cubic.Controls.Max(point => point.DistanceTo(default))) <= TearTolerance / 4))
                return false;
            output.Add(cubic);
            (p, d) = (q, e);
        }
        return true;

        static double FourthPower(double value) => (value * value) * (value * value);

        (Point2d Point, Vector2d Rate) Carry(Point2d point)
        {
            var uv = frame.Parameters(point);
            var x = (uv.Y - tangent) * way / r;
            var position = frame.At(uv.X, tangent + way * (wrap.NeutralRadius * Math.Atan(x)));
            var rate = frame.Along * delta.Dot(frame.Along) + frame.Across * (delta.Dot(frame.Across) * (k / (1 + x * x)));
            return (position, rate);
        }
    }

    // Limit the band to the side attached to this end. A side split at one
    // or more collinear vertices still reaches the far line as a single edge.
    private static (double Tangent, double Far)? OutlineBandSide(PlanarProfileRegion panel, JointFrame frame,
        double line, double depth, double at, int way, int joint, CancellationToken cancellationToken)
    {
        var walk = WalkOutline(panel, frame, at, line, Math.Sign(depth), cancellationToken);
        if (walk is null)
            return null;
        var margin = way * BendReachTolerance;
        var first = true;
        var reach = 0d;
        using var edges = walk.GetEnumerator();
        var more = edges.MoveNext();
        while (more)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = OutlineLine(edges.Current, joint);
            more = edges.MoveNext();
            while (first && more && edges.Current is ProfileLine next &&
                RigidTransform2d.TryNormalize(side.End.OffsetFrom(side.Start), out var direction) &&
                next.Start.DistanceTo(side.End) <= BendEdgeTolerance &&
                Math.Abs(direction.Cross(next.End.OffsetFrom(side.Start))) <= BendEdgeTolerance &&
                next.End.OffsetFrom(side.End).Dot(direction) > BendEdgeTolerance)
            {
                cancellationToken.ThrowIfCancellationRequested();
                side = new(side.Start, next.End);
                more = edges.MoveNext();
            }
            var hit = OutlineMeeting(side, frame, line, line + depth);
            var end = hit is { } meeting ? side.Evaluate(meeting.Parameter) : side.End;
            var along = frame.Parameters(end).X;
            if (first && (hit is { Far: true } || hit is null &&
                    Math.Abs(frame.Parameters(end).Y - (line + depth)) <= BendEdgeTolerance))
                return (at + margin, along + margin);
            reach = Math.Max(reach, Math.Max((frame.Parameters(side.Start).X - at) * way, (along - at) * way));
            if (hit.HasValue)
                break;
            first = false;
        }
        var offset = at + way * reach + margin;
        return (offset, offset);
    }

    private static ProfileLine OutlineLine(PlanarProfileSegment edge, int joint) =>
        edge as ProfileLine ?? throw new NotSupportedException($"Sheet joint {joint} requires following a curved outline edge.");

    // walk_region and walk_from. An empty walk lies along the tangent line.
    // A null walk means the given endpoint is off every loop of this panel.
    private static IEnumerable<PlanarProfileSegment>? WalkOutline(PlanarProfileRegion? panel, JointFrame frame,
        double along, double tangent, int way, CancellationToken cancellationToken)
    {
        if (panel is null)
            return null;
        foreach (var loop in panel.Holes.Prepend(panel.Outer))
        {
            var edges = loop.Segments;
            if (FindOutlinePosition(edges, frame.At(along, tangent), BendEdgeTolerance, cancellationToken) is not { } start)
                continue;
            const double probe = 1e-4;
            var ahead = Into(start + probe);
            var behind = Into(start - probe);
            if (Math.Abs(ahead - behind) <= BendEdgeTolerance * probe)
                return [];
            var forward = ahead > behind;
            var portion = forward ? ReadLoopPortion(edges, start, start + edges.Length - probe * 1e-3)
                : ReadLoopPortion(edges, start + probe * 1e-3, start + edges.Length);
            var walk = portion.Select(item =>
            {
                cancellationToken.ThrowIfCancellationRequested();
                return item.Segment;
            });
            return forward ? walk : walk.Reverse().Select(s => s.Reverse());

            double Into(double x)
            {
                x = Wrap(x, edges.Length);
                var i = Math.Min((int)Math.Floor(x), edges.Length - 1);
                return (frame.Parameters(edges[i].Evaluate(x - i)).Y - tangent) * way;
            }
        }
        return null;
    }

    // first_meeting and the two-line branch of crossings_of. The two levels
    // are tested in order so a tie belongs to the tangent line.
    private static (double Parameter, bool Far)? OutlineMeeting(ProfileLine side, JointFrame frame,
        double tangent, double far)
    {
        var min = new Point2d(Math.Min(side.Start.X, side.End.X), Math.Min(side.Start.Y, side.End.Y));
        var extent = min.DistanceTo(frame.Origin) + side.Start.DistanceTo(side.End) + 1;
        var v = side.End.OffsetFrom(side.Start);
        (double Parameter, bool Far)? first = null;
        for (var i = 0; i < 2; i++)
        {
            var center = frame.At(0, i == 0 ? tangent : far);
            var line = new ProfileLine(center.Along(frame.Along, -extent), center.Along(frame.Along, extent));
            var u = line.End.OffsetFrom(line.Start);
            var det = u.Cross(v);
            if (Math.Abs(det) <= 1e-15 * u.Length * v.Length)
                continue;
            var offset = side.Start.OffsetFrom(line.Start);
            var s = offset.Cross(v) / det;
            var t = offset.Cross(u) / det;
            if (!(s is >= -RipTolerance and <= 1 + RipTolerance && t is >= -RipTolerance and <= 1 + RipTolerance))
                continue;
            s = Math.Clamp(s, 0, 1);
            t = Math.Clamp(t, 0, 1);
            for (var pass = 0; pass < 20; pass++)
            {
                var gap = line.Evaluate(s).OffsetFrom(side.Evaluate(t));
                if (gap.Length <= 1e-13 || Math.Abs(det) <= 1e-300)
                    break;
                s = Math.Clamp(s - gap.Cross(v) / det, 0, 1);
                t = Math.Clamp(t + u.Cross(gap) / det, 0, 1);
            }
            var at = side.Evaluate(t);
            if (at.DistanceTo(line.Evaluate(s)) <= BendEdgeTolerance && at.DistanceTo(side.Start) > BendEdgeTolerance &&
                (first is null || t < first.Value.Parameter))
                first = (t, i == 1);
        }
        return first;
    }
}
