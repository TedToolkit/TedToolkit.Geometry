// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bend zones and tail bands in solidcore/src/develop/layout.rs.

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
            var start = EndPieces(bend.StartRelief, near.Start, far.Start, n0, f0, atStart: true);
            var end = EndPieces(bend.EndRelief, near.End, far.End, n1, f1, atStart: false);
            var region = CreateCut([new ProfileLine(n0, n1), .. end, new ProfileLine(f1, f0), .. start.Reverse().Select(s => s.Reverse())]);
            zones.Add(new(joint, edge.First.Panel, edge.Second.Panel, region,
                new(n0, n1), new(f0, f1)));
        }

        var depth = setback + Math.Max(sheet.Thickness, 1e-3);
        AddTail(edge.First.Panel, edge.Second, near, nearLine, depth, farLine, bend.FirstTail);
        AddTail(edge.Second.Panel, edge.First, far, farLine, -depth, nearLine, bend.SecondTail);

        ImmutableArray<PlanarProfileSegment> EndPieces(SheetBendRelief? relief, double from, double to, Point2d a, Point2d b,
            bool atStart) => relief is SheetBendRelief.Tear tear
            ? ReadTornEnd(sheet, bend, frame, tear, from, to, joint, atStart, cancellationToken)
            : [new ProfileLine(a, b)];

        void AddTail(int panel, SheetJointAnchor other, SheetBendEnds ends, double line, double inset, double beyond, SheetBendTail tail)
        {
            var box = bounds[panel];
            var reach = box.IsInitial ? 0 : double.Hypot(box.Width, box.Height);
            var outer = panels[panel]?.Region.Outer;
            double start;
            double end;
            if (tail == SheetBendTail.Trim)
            {
                start = Math.Min(ends.Start, ends.End) - reach;
                end = Math.Max(ends.Start, ends.End) + reach;
            }
            else
            {
                if (outer is null || ReadBandExtent(outer, frame, line, inset,
                        cancellationToken) is not { } span)
                    return;
                start = span.Min >= ends.Start - BendEdgeTolerance || bend.StartRelief is SheetBendRelief.Notch or SheetBendRelief.Tear
                    ? ends.Start - reach : ends.Start;
                end = span.Max <= ends.End + BendEdgeTolerance || bend.EndRelief is SheetBendRelief.Notch or SheetBendRelief.Tear
                    ? ends.End + reach : ends.End;
            }
            if (end > start)
            {
                var e0 = start - ends.Start;
                var e1 = end - ends.End;
                var a = frame.At(EndAt(near.Start, far.Start, line) + e0, line);
                var b = frame.At(EndAt(near.End, far.End, line) + e1, line);
                var c = frame.At(EndAt(near.End, far.End, line + inset) + e1, line + inset);
                var d = frame.At(EndAt(near.Start, far.Start, line + inset) + e0, line + inset);
                trims.Add(new(panel, joint, Quadrilateral(a, b, c, d), new(a, b)));
            }
            if (tail == SheetBendTail.Trim || outer is null ||
                bend.StartRelief is not SheetBendRelief.Slot && bend.EndRelief is not SheetBendRelief.Slot)
                return;
            var direction = Math.Sign(inset);
            var clearance = direction * 2 * BendEdgeTolerance;
            if (ReadBandExtent(outer, frame, line + clearance, inset - clearance, cancellationToken) is not { } inner)
                return;
            var across = PanelAcross(neutral[other.Panel].Region.Outer, other, joint);
            AddSlot(bend.StartRelief, ends.Start, atStart: true);
            AddSlot(bend.EndRelief, ends.End, atStart: false);

            void AddSlot(SheetBendRelief? relief, double along, bool atStart)
            {
                if (relief is not SheetBendRelief.Slot slot || !(atStart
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
                var l0 = line - direction * Math.Max(0, slot.Depth);
                var l1 = inset > 0 ? Math.Max(line + inset, past) : Math.Min(line + inset, past);
                var a = frame.At(s0, l0);
                var b = frame.At(s1, l0);
                trims.Add(new(panel, joint, Quadrilateral(a, b, frame.At(s1, l1), frame.At(s0, l1)), new(a, b)));
            }
        }

        double EndAt(double n, double f, double across) => farLine - nearLine > 1e-12
            ? n + (f - n) * (across - nearLine) / (farLine - nearLine)
            : n;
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
                var lower = Math.Max(lo, Math.Min(a.Y, b.Y));
                var upper = Math.Min(hi, Math.Max(a.Y, b.Y));
                if (lower <= upper)
                {
                    var dv = b.Y - a.Y;
                    extent = extent.Include(Math.Abs(dv) > 1e-15 ? double.Lerp(a.X, b.X, (lower - a.Y) / dv) : a.X);
                    extent = extent.Include(Math.Abs(dv) > 1e-15 ? double.Lerp(a.X, b.X, (upper - a.Y) / dv) : b.X);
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
