// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boundary roles from SolidCraft's crates/sketch/src/link_loops.rs and link.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed class FacePointRole
    {
        public List<int> Boundaries { get; } = [];
        public List<Vector2d> Leaving { get; } = [];
        public int ArcEnds { get; set; }
        public int ArcCenters { get; set; }
        public int Circles { get; set; }
        public Point2d Relative { get; set; }

        public bool Agrees(FacePointRole other, bool oriented) =>
            ArcEnds == other.ArcEnds && ArcCenters == other.ArcCenters && Circles == other.Circles &&
            Boundaries.SequenceEqual(other.Boundaries) && Leaving.Count == other.Leaving.Count &&
            (oriented ? MatchLeaving(Leaving, other.Leaving, 0, 0) :
                Leaving.All(a => other.Leaving.Any(b => Math.Abs(a.Dot(b)) > .98)));

        private static bool MatchLeaving(List<Vector2d> old, List<Vector2d> fresh, int index, int used)
        {
            if (index == old.Count)
                return true;
            for (var candidate = 0; candidate < fresh.Count; candidate++)
                if ((used & (1 << candidate)) == 0 && old[index].Dot(fresh[candidate]) > .98 &&
                    MatchLeaving(old, fresh, index + 1, used | (1 << candidate)))
                    return true;
            return false;
        }
    }

    private static bool TryMatchProjectedFace(SketchPoint2d[] oldPoints, SketchPoint2d[] freshPoints, int[] oldOwned,
        LinkCurve[] oldCurves, LinkCurve[] freshCurves, bool unnamed, CancellationToken cancellationToken,
        out int[]? pointMatches, out ProjectedCurveMatch?[]? curveMatches)
    {
        pointMatches = null;
        curveMatches = null;
        var freshOwned = Enumerable.Range(0, freshPoints.Length).ToArray();
        if (!IsAnalyticFaceCandidate(freshCurves, freshPoints, freshOwned))
            return true;
        var freshBoundaries = ReadFaceBoundaries(freshCurves, freshPoints, freshOwned, cancellationToken);
        if (freshBoundaries is null)
            return false;
        if (!unnamed || oldOwned.Length != freshPoints.Length || oldCurves.Length != freshCurves.Length ||
            !IsAnalyticFaceCandidate(oldCurves, oldPoints, oldOwned))
            return true;

        var oldBoundaries = ReadFaceBoundaries(oldCurves, oldPoints, oldOwned, cancellationToken);
        if (oldBoundaries is null || PairFaceBoundaries(oldBoundaries, freshBoundaries) is not { } boundaries)
            return false;
        var oldRoles = ReadFacePointRoles(oldBoundaries, oldCurves, oldPoints, boundaries);
        var freshRoles = ReadFacePointRoles(freshBoundaries, freshCurves, freshPoints, Enumerable.Range(0, boundaries.Length).ToArray());

        var points = MatchFacePoints(oldRoles, freshRoles, oldOwned, oldPoints.Length, ordered: null, cancellationToken);
        if (points is not null && FaceCurveMatches(points, oldCurves, freshCurves, oldBoundaries, freshBoundaries,
            boundaries, cancellationToken) is { } curves)
        {
            pointMatches = points;
            curveMatches = curves;
            return true;
        }

        // A large resize can move a corner across a tenth of its boundary. Use the read
        // order only when the shared-point graph agrees and the directed arms witness it.
        var ordered = MatchFaceOrder(oldCurves, freshCurves, oldPoints.Length);
        if (ordered is null)
            return false;
        points = MatchFacePoints(oldRoles, freshRoles, oldOwned, oldPoints.Length, ordered, cancellationToken);
        if (points is null || FaceCurveMatches(points, oldCurves, freshCurves, oldBoundaries, freshBoundaries,
            boundaries, cancellationToken) is not { } witnessed)
            return false;

        pointMatches = points;
        curveMatches = witnessed;
        return true;
    }

    private static int[]? PairFaceBoundaries(List<LinkFaceBoundary> old, List<LinkFaceBoundary> fresh)
    {
        if (old.Count != fresh.Count)
            return null;
        var oldExtent = old.Aggregate(Bounds2d.Empty, (bounds, item) => bounds.Union(item.Bounds));
        var freshExtent = fresh.Aggregate(Bounds2d.Empty, (bounds, item) => bounds.Union(item.Bounds));
        var mapping = new int[old.Count];
        var taken = new bool[fresh.Count];
        for (var index = 0; index < old.Count; index++)
        {
            var boundary = old[index];
            var mid = RelativeTo(oldExtent, boundary.Bounds.Midpoint);
            var candidates = fresh.Select((item, candidate) => (item, candidate))
                .Where(pair => pair.item.Depth == boundary.Depth && pair.item.ShapeCounts == boundary.ShapeCounts)
                .Select(pair => (pair.candidate, Distance: mid.DistanceTo(RelativeTo(freshExtent, pair.item.Bounds.Midpoint))))
                .OrderBy(pair => pair.Distance).Take(2).ToArray();
            if (candidates.Length == 0)
                return null;
            var (nearest, distance) = candidates[0];
            if (taken[nearest] || (candidates.Length == 2 && (distance >= .1 || distance >= .5 * candidates[1].Distance)))
                return null;
            var oldSize = RelativeTo(oldExtent, boundary.Bounds.Max).OffsetFrom(RelativeTo(oldExtent, boundary.Bounds.Min));
            var newSize = RelativeTo(freshExtent, fresh[nearest].Bounds.Max).OffsetFrom(RelativeTo(freshExtent, fresh[nearest].Bounds.Min));
            if ((oldSize - newSize).Length >= .1)
                return null;
            taken[nearest] = true;
            mapping[index] = nearest;
        }
        return mapping;
    }

    private static FacePointRole?[] ReadFacePointRoles(List<LinkFaceBoundary> boundaries, LinkCurve[] curves,
        SketchPoint2d[] points, int[] boundaryMap)
    {
        var roles = new FacePointRole?[points.Length];
        for (var index = 0; index < boundaries.Count; index++)
        {
            var boundary = boundaries[index];
            var target = boundaryMap[index];
            foreach (var item in boundary.Curves)
            {
                var curve = curves[item];
                foreach (var point in curve.Points)
                {
                    var role = roles[point] ??= new();
                    if (!role.Boundaries.Contains(target))
                    {
                        role.Boundaries.Add(target);
                        var relative = RelativeTo(boundary.Bounds, points[point].Position);
                        role.Relative = new(role.Relative.X + relative.X, role.Relative.Y + relative.Y);
                    }
                    switch (curve.Address.Kind)
                    {
                        case SketchCurveKind2d.Circle:
                            role.Circles++;
                            break;
                        case SketchCurveKind2d.Arc when point == curve.Center:
                            role.ArcCenters++;
                            break;
                        case SketchCurveKind2d.Arc:
                            role.ArcEnds++;
                            break;
                    }
                }
                if (curve.Address.Kind == SketchCurveKind2d.Segment)
                {
                    var d = RelativeTo(boundary.Bounds, points[curve.End].Position)
                        .OffsetFrom(RelativeTo(boundary.Bounds, points[curve.Start].Position));
                    if (d.TryUnitize(out var leaving))
                    {
                        roles[curve.Start]!.Leaving.Add(leaving);
                        roles[curve.End]!.Leaving.Add(-leaving);
                    }
                }
            }
        }
        foreach (var role in roles)
            if (role is not null)
            {
                role.Boundaries.Sort();
                role.Relative = new(role.Relative.X / role.Boundaries.Count, role.Relative.Y / role.Boundaries.Count);
            }
        return roles;
    }

    private static Point2d RelativeTo(Bounds2d bounds, Point2d point)
    {
        var offset = point.OffsetFrom(bounds.Min);
        return new(offset.X / Math.Max(bounds.Size.X, 1e-9), offset.Y / Math.Max(bounds.Size.Y, 1e-9));
    }

    private static int[]? MatchFacePoints(FacePointRole?[] old, FacePointRole?[] fresh, int[] owned, int pointCount,
        int[]? ordered, CancellationToken cancellationToken)
    {
        var taken = new bool[fresh.Length];
        var mapping = SketchConstraintAddressMap2d.InitializeMap(pointCount, 0);
        foreach (var point in owned)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (old[point] is not { } before)
                return null;
            var best = double.PositiveInfinity;
            var second = double.PositiveInfinity;
            var nearest = -1;
            for (var index = 0; index < fresh.Length; index++)
            {
                if (fresh[index] is not { } after || !before.Agrees(after, oriented: ordered is not null))
                    continue;
                var distance = before.Relative.DistanceTo(after.Relative);
                if (distance < best)
                {
                    (second, best) = (best, distance);
                    nearest = index;
                }
                else
                    second = Math.Min(second, distance);
            }
            if (nearest < 0 || taken[nearest])
                return null;
            if (ordered is null ? best >= .1 || best >= .5 * second : nearest != ordered[point] || best >= .75 * second)
                return null;
            taken[nearest] = true;
            mapping[point] = nearest;
        }
        return mapping;
    }

    private static int[]? MatchFaceOrder(LinkCurve[] old, LinkCurve[] fresh, int pointCount)
    {
        var mapping = SketchConstraintAddressMap2d.InitializeMap(pointCount, 0);
        for (var index = 0; index < old.Length; index++)
        {
            var a = old[index];
            var b = fresh[index];
            if (a.Address.Kind != b.Address.Kind)
                return null;
            for (var role = 0; role < a.Points.Length; role++)
            {
                var point = a.Points[role];
                var candidate = b.Points[role];
                if (mapping[point] >= 0 && mapping[point] != candidate)
                    return null;
                mapping[point] = candidate;
            }
        }
        return mapping;
    }

    private static ProjectedCurveMatch?[]? FaceCurveMatches(int[] points, LinkCurve[] old, LinkCurve[] fresh,
        List<LinkFaceBoundary> oldBoundaries, List<LinkFaceBoundary> freshBoundaries, int[] boundaryMap,
        CancellationToken cancellationToken)
    {
        var result = new ProjectedCurveMatch?[old.Length];
        var taken = new bool[fresh.Length];
        for (var index = 0; index < oldBoundaries.Count; index++)
        {
            var incoming = freshBoundaries[boundaryMap[index]].Curves;
            foreach (var curve in oldBoundaries[index].Curves)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = old[curve];
                var mapped = a.Points.Select(point => points[point]).ToArray();
                var match = -1;
                var reversed = false;
                foreach (var candidate in incoming)
                {
                    var b = fresh[candidate];
                    if (a.Address.Kind != b.Address.Kind)
                        continue;
                    var same = mapped.AsSpan().SequenceEqual(b.Points);
                    var opposite = a.Address.Kind == SketchCurveKind2d.Segment &&
                        mapped[0] == b.Points[1] && mapped[1] == b.Points[0];
                    if (!same && !opposite)
                        continue;
                    if (match >= 0)
                        return null;
                    match = candidate;
                    reversed = opposite || (a.Address.Kind == SketchCurveKind2d.Arc && points[a.Start] == b.End);
                }
                if (match < 0 || taken[match])
                    return null;
                taken[match] = true;
                result[curve] = new(match, Reversed: reversed);
            }
        }
        return result;
    }
}
