// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts outline_end, carried, follow, first_meeting and side_reach in crates/feature-sheet-metal/src/flat/layout.rs.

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
            var pieces = new List<PlanarProfileSegment>();
            foreach (var side in walk)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var hit = OutlineMeeting(side, frame, tangent, tangent + way * wrap.Setback);
                if (hit is null)
                {
                    pieces.Add(side);
                    continue;
                }
                if (!hit.Value.Far)
                    return null;
                pieces.Add(ExtractRipPart(side, 0, hit.Value.Parameter));
                var output = new List<PlanarProfileSegment>();
                foreach (var piece in pieces)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!FollowOutline(piece, frame, wrap, tangent, way, output, cancellationToken))
                        throw FitFailure();
                }
                return output;
            }
            return null;
        }
    }

    // BendMap::bounds and solidcore-develop/src/develop/hermite.rs::fourth.
    // The neutral arc map can stretch both curvature and higher derivatives of a side.
    private static bool FollowOutline(PlanarProfileSegment side, JointFrame frame, BendWrap wrap, double tangent, int way,
        List<PlanarProfileSegment> output, CancellationToken cancellationToken)
    {
        const double rounding = HermiteCurveApproximation.Rounding;
        var r = wrap.Radius;
        var k = wrap.NeutralRadius / r;
        if (side is ProfileLine && Math.Abs(frame.Parameters(side.Start).X - frame.Parameters(side.End).X) <= BendEdgeTolerance)
        {
            output.Add(new ProfileLine(Carry(side.Start, default).Point, Carry(side.End, default).Point));
            return true;
        }

        var x2 = 1 - 2 / Math.Sqrt(5);
        var bound = 24 * Math.Sqrt(x2) * (1 - x2) / FourthPower(1 + x2);
        var map = new HermiteDerivativeBounds(Math.Max(1, k) * (1 + rounding), k / r * 3 * Math.Sqrt(3) / 8 * (1 + rounding),
            k / (r * r) * 2 * (1 + rounding), k / (r * r * r) * bound * (1 + rounding));
        var inputs = OutlineExtremes(side).Max(p => p.DistanceTo(default)) + frame.Origin.DistanceTo(default);
        var placed = PlanarProfilePlacement.Lift(side, Frame3d.Identity);
        var spans = HermiteCurveApproximation.GetSmoothSpans(placed.Curve, placed.Interval);
        foreach (var span in spans)
        {
            var fourth = HermiteCurveApproximation.GetCompositionFourthDerivativeBound(span.DerivativeBounds, map);
            var slack = span.PositionSlack * map.First;
            if (!HermiteCurveApproximation.TryGetSubdivision(span.Parameters, TearTolerance / 2,
                    part => HermiteCurveApproximation.GetCubicErrorBound(part.Length, fourth) + slack,
                    out var nodes, cancellationToken) || nodes.Length - 1 > PlanarProfileLoop.MaximumSegmentCount - output.Count ||
                !span.TryEvaluate(nodes[0], out var start))
                return false;
            var (p, d) = Carry(new(start.Point.X, start.Point.Y), Vector2d.FromXY(start.Derivative));
            for (var i = 1; i < nodes.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!span.TryEvaluate(nodes[i], out var end))
                    return false;
                var (q, e) = Carry(new(end.Point.X, end.Point.Y), Vector2d.FromXY(end.Derivative));
                var cubic = HermiteCurveApproximation.CreateCubic(p, d, q, e, nodes[i] - nodes[i - 1]);
                if (!(rounding * (inputs + cubic.Controls.Max(point => point.DistanceTo(default))) <= TearTolerance / 4))
                    return false;
                output.Add(cubic);
                (p, d) = (q, e);
            }
        }
        return !spans.IsEmpty;

        static double FourthPower(double value) => (value * value) * (value * value);

        (Point2d Point, Vector2d Rate) Carry(Point2d point, Vector2d delta)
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
        double line, double depth, double at, int way, CancellationToken cancellationToken)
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
            var side = edges.Current;
            more = edges.MoveNext();
            while (first && side is ProfileLine && more && edges.Current is ProfileLine next &&
                RigidTransform2d.TryNormalize(side.End.OffsetFrom(side.Start), out var direction) &&
                next.Start.DistanceTo(side.End) <= BendEdgeTolerance &&
                Math.Abs(direction.Cross(next.End.OffsetFrom(side.Start))) <= BendEdgeTolerance &&
                next.End.OffsetFrom(side.End).Dot(direction) > BendEdgeTolerance)
            {
                cancellationToken.ThrowIfCancellationRequested();
                side = new ProfileLine(side.Start, next.End);
                more = edges.MoveNext();
            }
            var hit = OutlineMeeting(side, frame, line, line + depth);
            var inside = hit is { } meeting ? ExtractRipPart(side, 0, meeting.Parameter) : side;
            if (first && side is ProfileLine && (hit is { Far: true } || hit is null &&
                    Math.Abs(frame.Parameters(inside.End).Y - (line + depth)) <= BendEdgeTolerance))
                return (at + margin, frame.Parameters(inside.End).X + margin);
            foreach (var point in OutlineExtremes(inside, frame.Along))
                reach = Math.Max(reach, (frame.Parameters(point).X - at) * way);
            if (hit.HasValue)
                break;
            first = false;
        }
        var offset = at + way * reach + margin;
        return (offset, offset);
    }

    // layout.rs::extremes takes the control hull for freeform sides and only the
    // radial extrema which actually lie on the bounded sweep for a circular side.
    private static IEnumerable<Point2d> OutlineExtremes(PlanarProfileSegment side, Vector2d? along = null)
    {
        if (side is ProfileBezier bezier)
            return bezier.Controls;
        if (side is ProfileConic conic)
            return [conic.Start, conic.Apex, conic.End];
        if (side is not ProfileArc arc)
            return [side.Start, side.End];
        var points = new List<Point2d> { arc.Start, arc.End };
        if (along is { } direction)
            Add(direction);
        else
        {
            Add(new(1, 0));
            Add(new(0, 1));
        }
        return points;

        void Add(Vector2d axis)
        {
            if (!axis.TryUnitize(out var unit))
                return;
            Include(unit);
            Include(-unit);
        }

        void Include(Vector2d unit)
        {
            var angle = (Math.Atan2(unit.Y, unit.X) - arc.StartAngleRadians) * Math.Sign(arc.SweepRadians);
            if (CellGridPiece.PositiveAngle(angle) <= Math.Abs(arc.SweepRadians))
                points.Add(arc.Center.Along(unit, arc.Radius));
        }
    }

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

    // Test the two levels in order so a tie belongs to the tangent line.
    private static (double Parameter, bool Far)? OutlineMeeting(PlanarProfileSegment side, JointFrame frame,
        double tangent, double far)
    {
        var bounds = Bounds2d.Empty;
        foreach (var point in OutlineExtremes(side))
            bounds = bounds.Include(point);
        var extent = bounds.Min.DistanceTo(frame.Origin) + bounds.Size.Length + 1;
        var v = side.End.OffsetFrom(side.Start);
        (double Parameter, bool Far)? first = null;
        for (var i = 0; i < 2; i++)
        {
            var center = frame.At(0, i == 0 ? tangent : far);
            var line = new ProfileLine(center.Along(frame.Along, -extent), center.Along(frame.Along, extent));
            if (side is not ProfileLine)
            {
                // layout.rs::line_meetings and roots return both ends of a span lying on
                // the line. The starting point is excluded, but returning at its end counts.
                if (side is ProfileBezier or ProfileConic && OnOutlineLine(side, line) &&
                    Math.Abs(side.End.OffsetFrom(center).Dot(frame.Across)) <= BendEdgeTolerance)
                {
                    if (side.End.DistanceTo(side.Start) > BendEdgeTolerance && first is null)
                        first = (1, i == 1);
                    continue;
                }
                foreach (var crossing in RipMeetings(line, side))
                {
                    var parameter = crossing.SecondParameter;
                    if (side.Evaluate(parameter).DistanceTo(side.Start) > BendEdgeTolerance &&
                        (first is null || parameter < first.Value.Parameter))
                        first = (parameter, i == 1);
                }
                continue;
            }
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

    private static bool OnOutlineLine(PlanarProfileSegment side, ProfileLine line)
    {
        var d = line.End.OffsetFrom(line.Start);
        var a = line.Start;
        var size = 0d;
        var residual = 0d;
        foreach (var control in side.BuildSpans()[0])
        {
            var p = control.Numerator;
            var w = control.Weight;
            size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + (Math.Abs(a.X) + Math.Abs(a.Y)) * Math.Abs(w));
            residual = Math.Max(residual, Math.Abs(d.Cross(new(p.X - a.X * w, p.Y - a.Y * w))));
        }
        return double.IsFinite(residual) && residual <= HermiteCurveApproximation.Rounding * (d.Length * size);
    }
}
