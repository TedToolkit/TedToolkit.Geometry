// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight-sweep plans in SolidCore's faceted_exchange/sweep.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetSweepFrame(Point3d Origin, Vector3d X, Vector3d Y)
{
    internal Vector3d Normal => X.Cross(Y);

    internal Point3d At(Point2d point) => Origin.Along(X, point.X).Along(Y, point.Y);

    internal static bool TryRead(Transform3d placement, out FacetSweepFrame frame)
    {
        frame = default;
        if (!placement.Origin.IsFinite || !TryUnit(placement.ZAxis, out var z))
            return false;
        var across = placement.XAxis;
        if (!TryUnit(across.Subtract(z.Scale(across.Dot(z))), out var x))
            return false;
        frame = new(placement.Origin, x, z.Cross(x));
        return true;

        static bool TryUnit(Vector3d direction, out Vector3d unit)
        {
            unit = default;
            var length = Math.Sqrt(direction.LengthSquared);
            if (!(length > 1e-9 && double.IsFinite(length)))
                return false;
            unit = direction.Scale(1 / length);
            return true;
        }
    }
}

internal abstract record FacetSweepRing
{
    internal sealed record Circle(Point2d Center, double Radius, bool CounterClockwise) : FacetSweepRing;
    internal sealed record Polygon(Point2d[] Corners) : FacetSweepRing;
}

internal sealed record FacetSweepRegion(FacetSweepRing Outer, FacetSweepRing[] Holes);

internal sealed record FacetSweepPlan(FacetSweepFrame Frame, double Start, double End, List<FacetSweepRegion> Regions);

internal enum FacetSweepRefusal
{
    None,
    Oblique,
    NoDepth,
    InvalidFrame,
    OutsideDesign,
    EmptyProfile,
    ObliqueOpening,
    InvalidOpeningFrame,
}

internal static partial class FacetSweepPlanning
{
    private const double Flush = 1e-3;

    internal static FacetSweepRefusal Prism(FacetProfileExtrusion extrusion, double limit, int circleSamples, out FacetSweepPlan? plan)
    {
        plan = null;
        if (extrusion.GetStraightDirection() is not { } down)
            return FacetSweepRefusal.Oblique;
        var depth = extrusion.Depth;
        if (!(double.IsFinite(depth) && depth > 1e-6))
            return FacetSweepRefusal.NoDepth;
        if (!FacetSweepFrame.TryRead(extrusion.Placement, out var frame))
            return FacetSweepRefusal.InvalidFrame;
        var (start, end) = down ? (-depth, 0d) : (0d, depth);
        var normal = frame.Normal;
        foreach (var corner in extrusion.Outer)
        {
            var point = frame.At(corner);
            if (!WithinDesign(point.Along(normal, start), limit) || !WithinDesign(point.Along(normal, end), limit))
                return FacetSweepRefusal.OutsideDesign;
        }
        var region = Region(extrusion, circleSamples);
        if (region is null)
            return FacetSweepRefusal.EmptyProfile;
        plan = new(frame, start, end, [region]);
        return FacetSweepRefusal.None;
    }

    internal static FacetSweepRefusal OpeningSlabs(FacetProfileExtrusion host, IEnumerable<FacetProfileExtrusion> openings,
        int circleSamples, out List<FacetSweepPlan> result)
    {
        result = [];
        var slabs = new List<FacetSweepPlan>();
        foreach (var opening in openings)
        {
            if (opening.GetStraightDirection() is not { } down)
                return FacetSweepRefusal.ObliqueOpening;
            var depth = opening.Depth;
            if (!(double.IsFinite(depth) && depth > 1e-6))
                continue;
            if (!FacetSweepFrame.TryRead(opening.Placement, out var frame))
                return FacetSweepRefusal.InvalidOpeningFrame;
            var (start, end) = down ? (-depth, 0d) : (0d, depth);
            var slab = slabs.Find(s => SameSlab(s, frame, start, end));
            if (slab is null)
            {
                slab = new(frame, start, end, []);
                slabs.Add(slab);
            }
            var onto = slab.Frame;
            var region = Region(opening, circleSamples, Project);
            if (region is not null)
                slab.Regions.Add(region);

            Point2d Project(Point2d point)
            {
                var delta = frame.At(point).OffsetFrom(onto.Origin);
                return new(delta.Dot(onto.X), delta.Dot(onto.Y));
            }
        }
        foreach (var slab in slabs)
            result.Add(ExtendFlushEnds(slab, host));
        return FacetSweepRefusal.None;
    }

    private static bool WithinDesign(Point3d p, double limit) =>
        p.IsFinite && p.OffsetFrom(default).MaximumMagnitude <= limit;

    private static bool SameSlab(FacetSweepPlan slab, FacetSweepFrame frame, double start, double end)
    {
        var across = slab.Frame.Normal;
        var turn = frame.Normal.Dot(across);
        var level = frame.Origin.OffsetFrom(slab.Frame.Origin).Dot(across);
        const double aligned = 1 - 1e-9;
        var (lower, upper) = turn switch
        {
            > aligned => (level + start, level + end),
            < -aligned => (level - end, level - start),
            _ => (double.NaN, double.NaN),
        };
        return Math.Abs(lower - slab.Start) < 1e-6 && Math.Abs(upper - slab.End) < 1e-6;
    }

    private static FacetSweepPlan ExtendFlushEnds(FacetSweepPlan slab, FacetProfileExtrusion host)
    {
        if (host.GetStraightDirection() is not { } down || !FacetSweepFrame.TryRead(host.Placement, out var frame))
            return slab;
        var normal = frame.Normal;
        var (start, end) = down ? (-host.Depth, 0d) : (0d, host.Depth);
        var across = slab.Frame.Normal;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var point in host.Outer)
        {
            var corner = frame.At(point).OffsetFrom(slab.Frame.Origin);
            var a = corner.Add(normal.Scale(start)).Dot(across);
            var b = corner.Add(normal.Scale(end)).Dot(across);
            low = double.MinNumber(low, double.MinNumber(a, b));
            high = double.MaxNumber(high, double.MaxNumber(a, b));
        }
        if (slab.Start > low && slab.Start - low <= Flush)
            slab = slab with { Start = low - Flush };
        if (slab.End < high && high - slab.End <= Flush)
            slab = slab with { End = high + Flush };
        return slab;
    }
}
