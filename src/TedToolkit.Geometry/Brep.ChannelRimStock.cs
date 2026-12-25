// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Recognizes the line and arc rim in solidcore-ops/tests/blend.rs (#30357).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record ChannelRimStock(Frame3d Frame, double Height, PlanarProfileSegment[] Segments,
        double Radius, double Tolerance);

    internal ChannelRimStock? ReadRoundChannelStock(ReadOnlySpan<BrepEdgeRound> picks, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        if (picks.Length != 5 || _faces.Length != 14 || _edges.Length != 36 || _vertices.Length != 24 ||
            _loops.Length != 14 || !(Tolerance > 0 && double.IsFinite(Tolerance)) ||
            !CanReadPrismTopology() || GetMaterialCensus() != (1, 0) ||
            _faces.Any(f => f.Loops.Length != 1 || f.MassAttribute is not null || f.ProceduralBlend is not null ||
                f.ProceduralSweep is not null || f.DraftedSurface is not null || f.ScrewSweepDefinition is not null ||
                f.NativeScrewProvenance is not null) ||
            _edges.Any(e => e.MassAttribute is not null) || _vertices.Any(v => v.MassAttribute is not null))
            return null;

        var radius = picks[0].Radius;
        var selected = new HashSet<BrepEdgeId>();
        foreach (var pick in picks)
            if ((uint)pick.Edge.Index >= _edges.Length || pick.Radius != radius || !selected.Add(pick.Edge))
                return null;

        try
        {
            if (!(radius > Tolerance) || GetEdgeVertexBoxSize() is not { } size)
                return null;
            var proof = Math.Min(size * 1e-10, Tolerance / 128);
            for (var i = 0; i < _faces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var loop = _faces[i].Loops[0];
                if (GetLoop(loop).Edges.Length != 12)
                    continue;
                var use = ReadOutwardFaceUse(new(i));
                bool Picked(int at) => selected.Contains(GetLoopEdgeUse(use, loop, at % 12).Edge);
                var start = 0;
                while (start < 12 && (!Picked(start) || Picked(start + 11)))
                    start++;
                if (start == 12)
                    continue;
                for (var j = 1; j < 5; j++)
                    if (!Picked(start + j))
                        return null;

                // The exposed cap traverses the middle line from right to left. Its
                // outward normal and that chord determine the frame in any placement.
                var middle = GetLoopEdgeUse(use, loop, (start + 2) % 12);
                if (GetPrismEndpoints(GetEdge(middle.Edge)) is not { } ends ||
                    !TryGetPrismPlane(_faces[i], out var plane, out _))
                    return null;
                var x = middle.IsReversed ? ends.End.OffsetFrom(ends.Start) : ends.Start.OffsetFrom(ends.End);
                var z = use.IsReversed ? plane.ZAxis.Scale(-1) : plane.ZAxis;
                if (!Frame3d.TryCreateFromStep(ends.Start.Midpoint(ends.End), z, x, out var frame) ||
                    ReadPrismGeometry(frame, size, proof, token) is not { } prism || prism.UpperFace != use.Face ||
                    prism.Loops.Length != 1 || prism.Region.Outer.Segments.Length != 12)
                    return null;

                // ReadPrismCap uses the same outward traversal. Twelve certified
                // segments on twelve nonempty edges give one segment per guide.
                var segments = new PlanarProfileSegment[12];
                for (var j = 0; j < segments.Length; j++)
                    segments[j] = prism.Region.Outer.Segments[(start + j) % 12];
                var height = prism.Upper - prism.Lower;
                if (!(height > radius + Tolerance) || !HasChannelRimClearance(segments, radius, 8 * proof, Tolerance))
                    return null;
                return new(frame.Translate(frame.ZAxis.Scale(prism.Lower)), height, segments, radius, Tolerance);
            }
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            return null;
        }
        return null;
    }

    private static bool HasChannelRimClearance(PlanarProfileSegment[] segments, double radius, double eps, double tolerance)
    {
        if (segments is not [ProfileLine, ProfileArc right, ProfileLine, ProfileArc left, ProfileLine, ProfileLine,
                ProfileLine, ProfileArc outerLeft, ProfileLine, ProfileArc outerRight, ProfileLine, ProfileLine])
            return false;

        // The two end walls are square to the legs. The outside follows their common
        // width around tangent quarter circles. The inner arcs may overshoot or fall short.
        const double maxKink = .25 * Math.PI / 180;
        var half = segments[2].Start.X;
        var bend = segments[0].End.Y;
        var opening = segments[0].Start.Y;
        var width = -segments[8].Start.Y;
        var straight = half + bend;
        var shift = radius * Math.Tan(maxKink);
        if (!(half > shift + tolerance && bend > tolerance && opening - bend > shift + tolerance &&
              width > radius + tolerance && radius > tolerance))
            return false;
        Point2d[] corners =
        [
            new(straight, opening), new(straight, bend), new(half, 0), new(-half, 0),
            new(-straight, bend), new(-straight, opening), new(-straight - width, opening),
            new(-straight - width, bend), new(-half, -width), new(half, -width),
            new(straight + width, bend), new(straight + width, opening),
        ];
        for (var i = 0; i < segments.Length; i++)
            if (!(segments[i].Start.DistanceTo(corners[i]) <= eps &&
                  segments[i].End.DistanceTo(corners[(i + 1) % 12]) <= eps))
                return false;

        if (!(Math.Abs(left.Radius - right.Radius) + left.Center.DistanceTo(new(-right.Center.X, right.Center.Y)) +
            Math.Abs(left.SweepRadians - right.SweepRadians) * right.Radius <= eps))
            return false;
        return CheckBend(right, outerRight, half, 1) && CheckBend(left, outerLeft, -half, -1);

        bool CheckBend(ProfileArc inner, ProfileArc outer, double x, int side)
        {
            if (!(Math.Abs(outer.Radius - bend - width) + outer.Center.DistanceTo(new(x, bend)) +
                  Math.Abs(outer.SweepRadians - Math.PI / 2) * outer.Radius <= eps &&
                  Math.Abs(inner.SweepRadians + Math.PI / 2) <= 2 * maxKink))
                return false;
            var wall = side > 0 ? inner.Start : inner.End;
            var floor = side > 0 ? inner.End : inner.Start;
            // The entire inner circle expanded by the round lies inside the outer circle.
            return wall.OffsetFrom(inner.Center).TryGetAngleTo(new(side, 0), out var wallAngle) &&
                floor.OffsetFrom(inner.Center).TryGetAngleTo(new(0, -1), out var floorAngle) &&
                wallAngle <= maxKink && floorAngle <= maxKink &&
                inner.Radius + inner.Center.DistanceTo(outer.Center) + radius + tolerance < outer.Radius;
        }
    }
}
