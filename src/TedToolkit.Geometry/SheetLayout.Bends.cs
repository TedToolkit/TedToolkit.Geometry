// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bend zones and tail bands in solidcore/src/develop/layout.rs.
// Slot reliefs and line clipping follow crates/feature-sheet-metal/src/flat/layout.rs::{add_zone, obround, band_extent}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private const double BendEdgeTolerance = 1e-6;

    private static void AddBend(int joint, SheetDefinition sheet, NeutralJoint edge, SheetConnection.Bend bend, JointFrame frame,
        DevelopedSheetPanel[] neutral, ImmutableArray<DevelopedSheetPanel?>.Builder panels, Bounds2d[] bounds,
        ImmutableArray<DevelopedSheetBend>.Builder zones, ImmutableArray<DevelopedSheetTrim>.Builder trims,
        ImmutableArray<UnrelievedSheetEnd>.Builder unrelieved, CancellationToken cancellationToken)
    {
        var allowance = bend.GetAllowance(sheet.Thickness, sheet.KFactor);
        var setback = bend.GetSetback(sheet.Thickness);
        var nearLine = -setback;
        var farLine = allowance - setback;
        var near = bend.Near;
        var far = bend.Far;
        if (allowance > 0 && (near.End > near.Start || far.End > far.Start))
        {
            var n0 = frame.At(near.Start, nearLine);
            var n1 = frame.At(near.End, nearLine);
            var f0 = frame.At(far.Start, farLine);
            var f1 = frame.At(far.End, farLine);
            // add_zone visits the far end first. Preserve the existing torn-end
            // exception order for bend definitions without an outline relief.
            ImmutableArray<PlanarProfileSegment> start, end;
            if (bend.StartRelief is SheetBendRelief.Outline || bend.EndRelief is SheetBendRelief.Outline)
                (end, start) = (AtEnd(), AtStart());
            else
                (start, end) = (AtStart(), AtEnd());
            var region = CreateCut([new ProfileLine(n0, n1), .. end, new ProfileLine(f1, f0), .. start.Reverse().Select(s => s.Reverse())]);
            zones.Add(new(joint, edge.First.Panel, edge.Second.Panel, region,
                new(n0, n1), new(f0, f1)));

            ImmutableArray<PlanarProfileSegment> AtStart() => EndPieces(bend.StartRelief, near.Start, far.Start, n0, f0, true);
            ImmutableArray<PlanarProfileSegment> AtEnd() => EndPieces(bend.EndRelief, near.End, far.End, n1, f1, false);
        }

        var depth = setback + Math.Max(sheet.Thickness, BendReachTolerance);
        AddTail(edge.First.Panel, edge.Second, near, nearLine, depth, farLine, bend.FirstTail);
        AddTail(edge.Second.Panel, edge.First, far, farLine, -depth, nearLine, bend.SecondTail);

        ImmutableArray<PlanarProfileSegment> EndPieces(SheetBendRelief? relief, double from, double to, Point2d a, Point2d b,
            bool atStart) => relief switch
        {
            SheetBendRelief.Tear tear => ReadTornEnd(sheet, bend, frame, tear, from, to, joint, atStart, cancellationToken),
            SheetBendRelief.Outline => ReadOutlineEnd(panels[edge.First.Panel]?.Region, panels[edge.Second.Panel]?.Region,
                sheet, bend, frame, from, to, joint, atStart, cancellationToken),
            _ => [new ProfileLine(a, b)],
        };

        void AddTail(int panel, SheetJointAnchor other, SheetBendEnds ends, double line, double inset, double beyond, SheetBendTail tail)
        {
            var box = bounds[panel];
            var reach = box.IsInitial ? 0 : double.Hypot(box.Width, box.Height);
            var placed = panels[panel]?.Region;
            var outer = placed?.Outer;
            (double Tangent, double Far)? left = null, right = null;
            double start;
            double end;
            if (tail == SheetBendTail.Trim)
            {
                start = Math.Min(ends.Start, ends.End) - reach;
                end = Math.Max(ends.Start, ends.End) + reach;
            }
            else
            {
                if (placed is null || ReadBandExtent(placed.Outer, frame, line, inset,
                        cancellationToken) is not { } span)
                    return;
                if (bend.StartRelief is SheetBendRelief.Outline)
                    left = OutlineBandSide(placed, frame, line, inset, ends.Start, -1, joint, cancellationToken);
                if (bend.EndRelief is SheetBendRelief.Outline)
                    right = OutlineBandSide(placed, frame, line, inset, ends.End, 1, joint, cancellationToken);
                start = left is { } l ? Math.Min(l.Tangent, l.Far) :
                    span.Min >= ends.Start - BendEdgeTolerance || ReliefConsumesTail(bend.StartRelief, ends.Start - span.Min)
                    ? ends.Start - reach : ends.Start;
                end = right is { } r ? Math.Max(r.Tangent, r.Far) :
                    span.Max <= ends.End + BendEdgeTolerance || ReliefConsumesTail(bend.EndRelief, span.Max - ends.End)
                    ? ends.End + reach : ends.End;
            }
            if (end > start)
            {
                var e0 = start - ends.Start;
                var e1 = end - ends.End;
                var a = frame.At(left?.Tangent ?? EndAt(near.Start, far.Start, line) + e0, line);
                var b = frame.At(right?.Tangent ?? EndAt(near.End, far.End, line) + e1, line);
                var c = frame.At(right?.Far ?? EndAt(near.End, far.End, line + inset) + e1, line + inset);
                var d = frame.At(left?.Far ?? EndAt(near.Start, far.Start, line + inset) + e0, line + inset);
                trims.Add(new(panel, joint, Quadrilateral(a, b, c, d), new(a, b)));
            }
            var startSlot = ReadBendSlot(bend.StartRelief);
            var endSlot = ReadBendSlot(bend.EndRelief);
            if (tail == SheetBendTail.Trim || outer is null || startSlot is null && endSlot is null)
                return;
            var direction = Math.Sign(inset);
            var clearance = direction * 2 * BendEdgeTolerance;
            if (ReadBandExtent(outer, frame, line + clearance, inset - clearance, cancellationToken) is not { } inner)
                return;
            var across = PanelAcross(neutral[other.Panel].Region.Outer, other, joint);
            AddSlot(startSlot, ends.Start, atStart: true);
            AddSlot(endSlot, ends.End, atStart: false);

            void AddSlot(BendSlot? request, double along, bool atStart)
            {
                if (request is not { } slot || !(atStart
                    ? inner.Min < along - slot.Width - BendEdgeTolerance : inner.Max > along + slot.Width + BendEdgeTolerance))
                    return;
                if (!(slot.Width > 0))
                {
                    unrelieved.Add(new(joint, panel, along));
                    return;
                }
                var s0 = atStart ? along - slot.Width : along;
                var s1 = atStart ? along : along + slot.Width;
                var past = beyond + direction * (across - setback + slot.Width);
                var l0 = line - direction * double.MaxNumber(slot.Depth, 0);
                var l1 = inset > 0 ? Math.Max(line + inset, past) : Math.Min(line + inset, past);
                var a = frame.At(s0, l0);
                var b = frame.At(s1, l0);
                var rounded = slot.Round ? Obround(frame, s0, s1, l0, l1, direction) : null;
                // Even for a round end the trim line joins the original slot's two corners.
                trims.Add(new(panel, joint, rounded ?? Quadrilateral(a, b, frame.At(s1, l1), frame.At(s0, l1)), new(a, b)));
            }
        }

        double EndAt(double n, double f, double across) => farLine - nearLine > 1e-12
            ? n + (f - n) * (across - nearLine) / (farLine - nearLine)
            : n;
    }

    private readonly record struct BendSlot(double Width, double Depth, bool Round);

    private static BendSlot? ReadBendSlot(SheetBendRelief? relief) => relief switch
    {
        SheetBendRelief.Slot slot => new(slot.Width, slot.Depth, false),
        SheetBendRelief.Obround obround => new(obround.Width, obround.Depth, true),
        _ => null,
    };

    // Leaving a tail too narrow for its slot would put it against the end face of the bend.
    private static bool ReliefConsumesTail(SheetBendRelief? relief, double runOn) =>
        relief is SheetBendRelief.Notch or SheetBendRelief.Tear or SheetBendRelief.Outline ||
        ReadBendSlot(relief) is { Width: > 0 } slot && runOn < slot.Width + BendEdgeTolerance;

    private static PlanarProfileRegion? Obround(JointFrame frame, double s0, double s1, double l0, double l1, int direction)
    {
        var radius = Math.Abs(s1 - s0) / 2;
        var mid = l0 + direction * radius;
        // With no straight side beyond the cap, keep the original four corners.
        if (!(radius > 0 && (l1 - mid) * direction > BendEdgeTolerance))
            return null;
        var along = (s0 + s1) / 2;
        var center = frame.At(along, mid);
        var a = frame.At(s0, mid);
        var b = frame.At(s1, mid);
        var deep = frame.At(along, l0);
        var start = Math.Atan2(b.Y - center.Y, b.X - center.X);
        // From b to a, choose the half turn through the deepest point on this panel.
        var sweep = DistanceToDeep(Math.PI) <= DistanceToDeep(-Math.PI) ? Math.PI : -Math.PI;
        var farA = frame.At(s0, l1);
        var farB = frame.At(s1, l1);
        return CreateCut([new ProfileArc(center, radius, start, sweep), new ProfileLine(a, farA),
            new ProfileLine(farA, farB), new ProfileLine(farB, b)]);

        double DistanceToDeep(double turn)
        {
            var (sin, cos) = Math.SinCos(start + turn / 2);
            return center.Along(new(cos, sin), radius).DistanceTo(deep);
        }
    }

    private static double PanelAcross(PlanarProfileLoop loop, SheetJointAnchor anchor, int joint)
    {
        if (loop.Segments.IsEmpty)
            return 0;
        var aligned = Align(anchor, default, new(1, 0), joint);
        var box = ReadBounds(aligned.Transform(loop));
        return Math.Max(Math.Abs(box.Min.Y), Math.Abs(box.Max.Y));
    }

    private static ParameterInterval? ReadBandExtent(PlanarProfileLoop outer, JointFrame frame, double line, double depth,
        CancellationToken cancellationToken)
    {
        var lo = Math.Min(line, line + depth) - BendEdgeTolerance;
        var hi = Math.Max(line, line + depth) + BendEdgeTolerance;
        var extent = ParameterInterval.Empty;
        foreach (var segment in outer.Segments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (segment is ProfileLine straight)
            {
                var a = frame.Parameters(straight.Start);
                var b = frame.Parameters(straight.End);
                if (lo <= a.Y && a.Y <= hi)
                    extent = extent.Include(a.X);
                if (lo <= b.Y && b.Y <= hi)
                    extent = extent.Include(b.X);
                var lower = Math.Max(lo, Math.Min(a.Y, b.Y));
                var upper = Math.Min(hi, Math.Max(a.Y, b.Y));
                if (lower <= upper)
                {
                    // Divide last as in band_extent. A single ulp can change the strict tail test.
                    var dv = b.Y - a.Y;
                    double At(double v) => Math.Abs(dv) > 1e-15 ? a.X + (b.X - a.X) * (v - a.Y) / dv : a.X;
                    extent = extent.Include(At(lower)).Include(At(upper));
                }
                continue;
            }
            foreach (var span in segment.BuildSpans())
            {
                var controls = new Point3d[span.Length];
                var weights = new double[span.Length];
                var knots = new double[span.Length * 2];
                knots.AsSpan(span.Length).Fill(1);
                for (var i = 0; i < span.Length; i++)
                {
                    var point = frame.Parameters(PlanarProfileSegment.Project(span[i]));
                    controls[i] = new(point.X, point.Y, 0);
                    weights[i] = span[i].Weight;
                }
                var curve = new BSplineCurve(span.Length - 1, controls, knots, weights);
                var cuts = new SortedSet<double> { 0, 1 };
                foreach (var level in new[] { lo, hi })
                    foreach (var hit in curve.IntersectPlane(new(new(0, level, 0), new(0, 1, 0))))
                    {
                        cuts.Add(hit.Parameters.Min);
                        cuts.Add(hit.Parameters.Max);
                        extent = extent.Include(hit.Point.X).Include(curve.Evaluate(hit.Parameters.Max).X);
                    }
                var previous = 0d;
                foreach (var end in cuts)
                {
                    var point = curve.Evaluate(double.Lerp(previous, end, .5));
                    if (lo <= point.Y && point.Y <= hi)
                        extent = extent.Union(curve.GetEdgeExtremumBounds(new(previous, end), includeNativeKnots: false).X);
                    previous = end;
                }
            }
        }
        return extent.IsInitial ? null : extent;
    }

    private static PlanarProfileRegion Quadrilateral(Point2d a, Point2d b, Point2d c, Point2d d) =>
        CreateCut([new ProfileLine(a, b), new ProfileLine(b, c), new ProfileLine(c, d), new ProfileLine(d, a)]);

    private static PlanarProfileRegion CreateCut(ImmutableArray<PlanarProfileSegment> segments)
    {
        var loop = new PlanarProfileLoop(segments);
        return new(loop.GetSignedArea().Value >= 0 ? loop : loop.Reverse(), []);
    }
}
