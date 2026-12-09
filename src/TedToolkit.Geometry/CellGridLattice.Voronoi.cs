// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts site placement, bisector clipping, rounding and field planning in solidcore/src/cell_grid/voronoi.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class CellGridLattice
{
    private const int VoronoiRings = 3;
    private const double VoronoiStartReach = 4;
    private const double VoronoiRoundTolerance = 1e-6;
    private const double MaximumVoronoiRoundFraction = .9;
    private const double MinimumVoronoiTrimmedArea = 1e-9;

    private (Vector2d Site, Point2d[] Corners, double Area)? ReadVoronoiCell(CellGridIndex index)
    {
        // Every index needs all three rings of neighbors to decide its opening.
        if (index.I is < long.MinValue + VoronoiRings or > long.MaxValue - VoronoiRings ||
            index.J is < long.MinValue + VoronoiRings or > long.MaxValue - VoronoiRings)
            return null;

        var site = VoronoiSite(index);
        var reach = VoronoiStartReach * _pitch;
        Point2d[] corners =
        [
            new(site.X - reach, site.Y - reach), new(site.X + reach, site.Y - reach),
            new(site.X + reach, site.Y + reach), new(site.X - reach, site.Y + reach),
        ];
        for (var di = -VoronoiRings; di <= VoronoiRings; di++)
        {
            for (var dj = -VoronoiRings; dj <= VoronoiRings; dj++)
            {
                var ring = Math.Max(Math.Abs(di), Math.Max(Math.Abs(dj), Math.Abs(di + dj)));
                if (ring is 0 or > VoronoiRings)
                    continue;

                var neighbor = VoronoiSite(new(checked(index.I + di), checked(index.J + dj)));
                var towardSite = new Vector2d(site.X - neighbor.X, site.Y - neighbor.Y);
                var length = towardSite.Length;
                if (!(length > 1e-9 && double.IsFinite(length)))
                    continue;

                var normal = new Vector2d(towardSite.X / length, towardSite.Y / length);
                var midpoint = new Vector2d((site.X + neighbor.X) / 2, (site.Y + neighbor.Y) / 2);
                corners = CellGridSnapGeometry.Clip(corners, normal, normal.Dot(midpoint) + Specification.Web / 2);
                if (corners.Length < 3)
                    return null;
            }
        }

        var area = CellGridSnapGeometry.Area(corners);
        return area > 0 && double.IsFinite(area) ? (site, corners, area) : null;
    }

    private Vector2d VoronoiSite(CellGridIndex index)
    {
        var center = LocalCenter(index);
        var irregularity = Specification.Irregularity;
        if (irregularity == 0)
            return center;

        var hash = MixBits(MixBits(MixBits(Specification.Seed) ^ unchecked((ulong)index.I)) ^ unchecked((ulong)index.J));
        var (sine, cosine) = Math.SinCos(Math.Tau * UnitFraction(hash));
        var reach = Math.Sqrt(UnitFraction(MixBits(hash))) * irregularity * _pitch / 2;
        return new(center.X + cosine * reach, center.Y + sine * reach);

        static double UnitFraction(ulong bits) => (bits >> 11) / 9_007_199_254_740_992d;

        static ulong MixBits(ulong bits)
        {
            unchecked
            {
                bits = (bits ^ (bits >> 30)) * 0xbf58_476d_1ce4_e5b9UL;
                bits = (bits ^ (bits >> 27)) * 0x94d0_49bb_1331_11ebUL;
                return bits ^ (bits >> 31);
            }
        }
    }

    private static (Point2d[] Core, ProfileArc[] Arcs, double Area)? RoundVoronoiOpening(Point2d[] corners, double requested)
    {
        var centroid = CellGridSnapGeometry.Centroid(corners);
        var clearance = double.PositiveInfinity;
        var inward = new Vector2d[corners.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var corner = corners[i];
            var next = corners[CellGridSnapGeometry.Next(i, corners.Length)];
            if (!TryUnitSide(corner, next, out var direction))
                return null;

            inward[i] = new(-direction.Y, direction.X);
            clearance = Math.Min(clearance, inward[i].Dot(centroid.OffsetFrom(corner)));
        }

        var radius = Math.Min(requested, MaximumVoronoiRoundFraction * clearance);
        if (!(radius > VoronoiRoundTolerance && double.IsFinite(radius)))
            return null;

        // Erode first so a short side can disappear without reducing the radius of other corners.
        var core = corners;
        for (var i = 0; i < corners.Length; i++)
        {
            var n = inward[i];
            var corner = corners[i];
            core = CellGridSnapGeometry.Clip(core, n, n.Dot(new(corner.X, corner.Y)) + radius);
        }

        var retained = WithoutVoronoiSlivers(core);
        if (retained.Length < 3)
            return null;

        var outward = new Vector2d[retained.Length];
        for (var i = 0; i < retained.Length; i++)
        {
            if (!TryUnitSide(retained[i], retained[CellGridSnapGeometry.Next(i, retained.Length)], out var direction))
                return null;

            outward[i] = new(direction.Y, -direction.X);
        }

        var arcs = new ProfileArc[retained.Length];
        var perimeter = 0d;
        for (var i = 0; i < retained.Length; i++)
        {
            var next = CellGridSnapGeometry.Next(i, retained.Length);
            var n = outward[i];
            var m = outward[next];
            var sweep = Math.Atan2(n.Cross(m), n.Dot(m));
            var length = radius * sweep;
            if (!(length > 0 && double.IsFinite(length)))
                return null;

            arcs[i] = new(retained[next], radius, Math.Atan2(n.Y, n.X), sweep);
            perimeter += retained[i].DistanceTo(retained[next]);
        }

        var area = CellGridSnapGeometry.Area(retained) + perimeter * radius + Math.PI * radius * radius;
        return area > 0 && double.IsFinite(area) ? (retained, arcs, area) : null;
    }

    private static Point2d[] WithoutVoronoiSlivers(ReadOnlySpan<Point2d> corners)
    {
        var points = new List<Point2d>(corners.Length);
        foreach (var corner in corners)
            if (points.Count == 0 || points[^1].DistanceTo(corner) > VoronoiRoundTolerance)
                points.Add(corner);
        while (points.Count > 1 && points[0].DistanceTo(points[^1]) <= VoronoiRoundTolerance)
            points.RemoveAt(points.Count - 1);

        var retained = new List<Point2d>(points.Count);
        for (var i = 0; i < points.Count; i++)
        {
            var corner = points[i];
            if (TryUnitSide(points[CellGridSnapGeometry.Previous(i, points.Count)], corner, out var before) &&
                TryUnitSide(corner, points[CellGridSnapGeometry.Next(i, points.Count)], out var after) &&
                Math.Abs(Math.Atan2(before.Cross(after), before.Dot(after))) > VoronoiRoundTolerance)
                retained.Add(corner);
        }
        return retained.ToArray();
    }

    private static bool TryUnitSide(Point2d start, Point2d end, out Vector2d unit)
    {
        var side = end.OffsetFrom(start);
        var length = side.Length;
        if (length > 1e-9 && double.IsFinite(length))
        {
            unit = new(side.X / length, side.Y / length);
            return true;
        }
        unit = default;
        return false;
    }

    private static (Point2d[] Core, ProfileArc[] Arcs, double Area)? RoundVoronoiCut(
        CellGridField region, CellGridConvex polygon, double radius)
    {
        if (CellGridFreeClip.Intersect(region, polygon, default, null) is not [var cut] ||
            cut.Pieces.Any(piece => piece.IsArc))
            return null;

        var corners = WithoutVoronoiSlivers(Array.ConvertAll(cut.Pieces, piece => piece.Start));
        if (corners.Length < 3)
            return null;

        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[CellGridSnapGeometry.Previous(i, corners.Length)];
            var b = corners[i];
            var c = corners[CellGridSnapGeometry.Next(i, corners.Length)];
            if (!(b.OffsetFrom(a).Cross(c.OffsetFrom(b)) > 0))
                return null;
        }
        return RoundVoronoiOpening(corners, radius);
    }

    private static bool KeepsVoronoiRim(CellGridField rim, double web, ReadOnlySpan<Point2d> corners,
        ReadOnlySpan<ProfileArc> arcs, bool outerOnly = false)
    {
        if (arcs.IsEmpty)
        {
            for (var i = 0; i < corners.Length; i++)
                if (!rim.KeepsWeb(new(corners[i], corners[CellGridSnapGeometry.Next(i, corners.Length)]), web, outerOnly))
                    return false;
            return true;
        }

        for (var i = 0; i < arcs.Length; i++)
        {
            var arc = arcs[i];
            var start = arc.Start;
            if (!rim.KeepsWeb(new(arcs[CellGridSnapGeometry.Previous(i, arcs.Length)].End, start), web, outerOnly) ||
                !rim.KeepsWeb(new(start, arc.End, arc.Radius, arc.Center, arc.StartAngleRadians, arc.SweepRadians), web, outerOnly))
                return false;
        }
        return true;
    }

    private PlanarProfileLoop PlaceVoronoiRound(ReadOnlySpan<ProfileArc> source)
    {
        var arcs = new ProfileArc[source.Length];
        for (var i = 0; i < arcs.Length; i++)
        {
            var arc = source[i];
            arcs[i] = PlaceVoronoiArc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians);
        }

        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(2 * arcs.Length);
        for (var i = 0; i < arcs.Length; i++)
        {
            var arc = arcs[i];
            // Both joins use the placed arc endpoints to keep the loop closed at model precision.
            var start = arcs[CellGridSnapGeometry.Previous(i, arcs.Length)].End;
            var end = arc.Start;
            if (!HasFiniteLength(start, end) || !HasFiniteLength(end, arc.End))
                throw new ArithmeticException("The rounded Voronoi outline collapses at its sketch coordinates.");

            segments.Add(new ProfileLine(start, end));
            segments.Add(arc);
        }
        return new(segments.MoveToImmutable());
    }

    private PlanarProfileLoop? PlaceClippedVoronoiRound(ReadOnlySpan<CellGridPiece> pieces)
    {
        var arcs = new ProfileArc?[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            if (piece.IsArc)
                arcs[i] = PlaceVoronoiArc(piece.Center, piece.Radius, piece.StartAngle, piece.Sweep);
        }

        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(pieces.Length);
        for (var i = 0; i < pieces.Length; i++)
        {
            if (arcs[i] is { } arc)
            {
                var hasFiniteSpan = pieces.Length == 1 && Math.Abs(arc.SweepRadians) == Math.Tau
                    ? HasRepresentableCircle(arc)
                    : HasFiniteLength(arc.Start, arc.End);
                if (!hasFiniteSpan)
                    return null;
                segments.Add(arc);
                continue;
            }

            // A field cut can link two arcs or two straight edges. Keep its original endpoints
            // where there is no placed arc to supply the join.
            var piece = pieces[i];
            var start = arcs[CellGridSnapGeometry.Previous(i, pieces.Length)]?.End ?? ToSketch(new(piece.Start.X, piece.Start.Y));
            var end = arcs[CellGridSnapGeometry.Next(i, pieces.Length)]?.Start ?? ToSketch(new(piece.End.X, piece.End.Y));
            if (!HasFiniteLength(start, end))
                return null;

            segments.Add(new ProfileLine(start, end));
        }

        var outline = new PlanarProfileLoop(segments.MoveToImmutable());
        return outline.IsClosed(CellGridPiece.BoundaryTolerance) ? outline : null;
    }

    private ProfileArc PlaceVoronoiArc(Point2d center, double radius, double start, double sweep)
    {
        var (sine, cosine) = Math.SinCos(start);
        var phase = Math.Atan2(_sine * cosine + _cosine * sine, _cosine * cosine - _sine * sine);
        return new(ToSketch(new(center.X, center.Y)), radius, phase, sweep);
    }

    private static bool HasFiniteLength(Point2d start, Point2d end)
    {
        var length = start.DistanceTo(end);
        return length > 0 && double.IsFinite(length);
    }

    private static bool HasRepresentableCircle(ProfileArc arc) =>
        arc.Start.IsFinite && arc.End.IsFinite &&
        HasFiniteLength(arc.PointAtAngle(0), arc.PointAtAngle(Math.PI)) &&
        HasFiniteLength(arc.PointAtAngle(Math.PI / 2), arc.PointAtAngle(-Math.PI / 2));

    private CellGridOpening? ClipVoronoiContainedKeepout(CellGridField region, CellGridContour keepout,
        CellGridIndex index, Vector2d site, (Point2d[] Core, ProfileArc[] Arcs, double Area) round,
        CancellationToken cancellationToken)
    {
        var core = new CellGridConvex(round.Core);
        var radius = round.Arcs[0].Radius;
        foreach (var side in keepout.Pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!InsideRound(side.Start))
                return null;
        }

        // The complete rounded outline must stay in the field and clear both authored loops.
        if (!region.Contains(round.Arcs[0].Start) ||
            !KeepsVoronoiRim(region, 2 * CellGridPiece.BoundaryTolerance, default, round.Arcs))
            return null;

        if (!(keepout.Area < -MinimumVoronoiTrimmedArea) ||
            CellGridFreeClip.IntersectRounded(region, core, round.Arcs) is not [var outer, var inner] ||
            Math.Abs(outer.Area - round.Area) > 1e-9 * Math.Max(1, round.Area) ||
            !(inner.Area < 0) || Math.Abs(inner.Area - keepout.Area) > 1e-9 * Math.Max(1, -keepout.Area))
            return null;

        // The clipper can weld collinear subdivisions. Publish the certified original loops.
        var area = round.Area + keepout.Area;
        if (!(area > MinimumVoronoiTrimmedArea) || PlaceClippedVoronoiRound(keepout.Pieces) is not { } hole)
            return null;

        return new(index, CellOpeningKind.Free, ToSketch(site), [PlaceVoronoiRound(round.Arcs), hole], area);

        bool InsideRound(Point2d point)
        {
            if (core.Contains(point))
                return true;

            var corners = round.Core;
            for (var i = 0; i < corners.Length; i++)
                if (CellGridPiece.ToSegment(point, corners[i], corners[CellGridSnapGeometry.Next(i, corners.Length)]) < radius)
                    return true;
            return false;
        }
    }

    private CellGridOpening? ClipVoronoiKeepoutSplit(CellGridField region, CellGridContour keepout,
        CellGridIndex index, Vector2d site, (Point2d[] Core, ProfileArc[] Arcs, double Area) round,
        CancellationToken cancellationToken)
    {
        const double clearance = 2 * CellGridPiece.BoundaryTolerance;
        if (!(keepout.Area < -MinimumVoronoiTrimmedArea) || !region.ContainsOuter(round.Arcs[0].Start) ||
            !region.ContainsOuter(keepout.Pieces[0].Start) ||
            !KeepsVoronoiRim(region, clearance, default, round.Arcs, outerOnly: true))
            return null;

        foreach (var side in keepout.Pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!region.KeepsWeb(side, clearance, outerOnly: true))
                return null;
        }

        if (!HasFourVoronoiCrossings(round.Arcs, keepout.Pieces, cancellationToken) ||
            CellGridFreeClip.IntersectRounded(region, new(round.Core), round.Arcs) is not [var first, var second] ||
            !(first.Area > MinimumVoronoiTrimmedArea && second.Area > MinimumVoronoiTrimmedArea))
            return null;

        var area = first.Area + second.Area;
        if (!(round.Area - area > MinimumVoronoiTrimmedArea) ||
            PlaceClippedVoronoiRound(first.Pieces) is not { } firstLoop ||
            PlaceClippedVoronoiRound(second.Pieces) is not { } secondLoop)
            return null;

        return new(index, CellOpeningKind.Free, ToSketch(site), [firstLoop, secondLoop], area);
    }

    private static bool HasFourVoronoiCrossings(ReadOnlySpan<ProfileArc> arcs, ReadOnlySpan<CellGridPiece> keepout,
        CancellationToken cancellationToken)
    {
        const double tolerance = CellGridPiece.BoundaryTolerance;
        var rounded = new (CellGridPiece Piece, Bounds2d Bounds)[2 * arcs.Length];
        for (var i = 0; i < arcs.Length; i++)
        {
            var arc = arcs[i];
            var line = new CellGridPiece(arcs[CellGridSnapGeometry.Previous(i, arcs.Length)].End, arc.Start);
            var curve = new CellGridPiece(arc.Start, arc.End, arc.Radius, arc.Center, arc.StartAngleRadians, arc.SweepRadians);
            rounded[2 * i] = (line, line.GetBounds());
            rounded[2 * i + 1] = (curve, curve.GetBounds());
        }

        Span<Point2d> intersections = stackalloc Point2d[4];
        Span<Point2d> crossings = stackalloc Point2d[4];
        var count = 0;
        foreach (var side in keepout)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var bounds = side.GetBounds();
            foreach (var (piece, pieceBounds) in rounded)
            {
                if (!CellGridBoundaryIndex.Overlaps(bounds, pieceBounds, tolerance))
                    continue;

                var hits = CellGridFreeClip.Intersections(piece, side, intersections);
                var crosses = false;
                foreach (var point in intersections[..hits])
                {
                    // Contacts close to a join can weld in the clipper.
                    if (point.DistanceTo(piece.Start) <= tolerance || point.DistanceTo(piece.End) <= tolerance ||
                        point.DistanceTo(side.Start) <= tolerance || point.DistanceTo(side.End) <= tolerance)
                        return false;

                    // Intersection tolerances can include roots on an extension, which Split cannot use.
                    if (piece.GetFraction(point) is not (> 0 and < 1) || side.GetFraction(point) is not (> 0 and < 1))
                        continue;

                    if (count == crossings.Length ||
                        !(Math.Abs(piece.DirectionAt(point).Cross(side.DirectionAt(point))) > tolerance))
                        return false;

                    foreach (var previous in crossings[..count])
                        if (point.DistanceTo(previous) <= tolerance)
                            return false;

                    crossings[count++] = point;
                    crosses = true;
                }

                if (!crosses && !(piece.DistanceToSegment(side.Start, side.End) > tolerance))
                    return false;
            }
        }
        return count == crossings.Length;
    }

    private CellGridPlan PlanVoronoi(ReadOnlySpan<PlanarProfileLoop> field, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var spec = Specification;
        if (spec.SnapInset > 0)
            throw new ArgumentException("A Voronoi grid has no lattice lines for a snap inset.", nameof(Specification));
        var roundsCorners = spec.CornerRadius > 0;
        var free = spec.Clipping == CellGridClipping.Free;
        var snap = roundsCorners && spec.Clipping == CellGridClipping.Snap;
        var keepout = spec.KeepoutClipping ?? spec.Clipping;
        if (!snap && (free ? keepout == CellGridClipping.Snap : spec.Clipping != CellGridClipping.Whole || keepout != CellGridClipping.Whole))
            throw new NotSupportedException("Voronoi fields support whole boundaries, free clipping at a convex straight outline, or rounded snapping at that outline.");
        if (roundsCorners && spec.Margin > 0)
            throw new NotSupportedException("Rounded Voronoi fields require zero margin.");
        var withKeepout = roundsCorners && free && keepout == CellGridClipping.Free && field.Length == 2;
        var circularKeepout = withKeepout && (IsCircularVoronoiLoop(field[0]) || IsCircularVoronoiLoop(field[1]));
        if (free || roundsCorners)
            RequireConvexVoronoiOutline(field, roundsCorners, withKeepout, cancellationToken);

        var region = CellGridField.Create(field, spec, _pitch, cancellationToken);
        var fieldKeepout = withKeepout ? region.SingleKeepout ?? throw UnsupportedVoronoiKeepout() : null;
        if (circularKeepout && fieldKeepout?.Pieces is not [{ IsArc: true }])
            throw UnsupportedVoronoiKeepout();
        if (region.Bounds is not { } bounds)
            return new([], 0, 0, 0, region.Warnings);

        var warnings = region.Warnings.ToBuilder();
        CellGridField? rim = null;
        if (snap)
        {
            if (region.InsetConvexOutline(spec.Web, _pitch, cancellationToken) is { Bounds: { } insetBounds } inset)
            {
                rim = region;
                region = inset;
                bounds = insetBounds;
            }
            else
            {
                warnings.Add("The field's outline could not be moved in by the web, so only whole cells were kept.");
                snap = false;
            }
        }

        var checkClearance = region.HasCurvedChords || spec.Margin > 0;
        var cells = ImmutableArray.CreateBuilder<CellGridOpening>();
        var area = 0d;
        var whole = 0;
        var foundKeepoutOwner = false;
        foreach (var index in Candidates(CellGridBoundaryIndex.Grow(bounds, _pitch)))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadVoronoiCell(index) is not { } cell)
                continue;

            var polygon = new CellGridConvex(cell.Corners);
            var inner = polygon.Shrink(CellGridPiece.BoundaryTolerance);
            var boundaryHits = checkClearance ? null : region.Hits(inner);
            var hits = boundaryHits is null
                ? region.HasClearanceContact(null, default, polygon, inner, spec.Margin)
                : boundaryHits.Count != 0;
            var round = roundsCorners ? RoundVoronoiOpening(cell.Corners, spec.CornerRadius) : null;
            if (fieldKeepout is not null &&
                CellGridBoundaryIndex.Overlaps(polygon.Bounds, fieldKeepout.Bounds, CellGridPiece.BoundaryTolerance))
            {
                if (boundaryHits?.Exists(hit => hit.IsHole) is true)
                {
                    if (foundKeepoutOwner || round is not { } completeRound)
                        throw UnsupportedVoronoiKeepout();

                    var opening = ClipVoronoiContainedKeepout(region, fieldKeepout, index, cell.Site, completeRound, cancellationToken) ??
                        (circularKeepout ? null : ClipVoronoiKeepoutSplit(region, fieldKeepout, index, cell.Site, completeRound, cancellationToken)) ??
                        throw UnsupportedVoronoiKeepout();

                    cells.Add(opening);
                    area += opening.Area;
                    foundKeepoutOwner = true;
                    continue;
                }

                // Shrinking for the clipping trigger hides tangent and completely covered neighbors.
                var expanded = polygon.Shrink(-CellGridPiece.BoundaryTolerance);
                if (fieldKeepout.Contains(polygon.Vertices[0]) || fieldKeepout.Pieces.Any(side => side.Meets(expanded)))
                    throw UnsupportedVoronoiKeepout();
            }

            List<CellGridContour>? roundedClip = null;
            if (hits && round is { } rounded)
            {
                // A hit on the sharp polygon can leave the entire rounded opening inside the field.
                roundedClip = CellGridFreeClip.IntersectRounded(region, new(rounded.Core), rounded.Arcs);
                if (roundedClip is { Count: 1 } && Math.Abs(roundedClip[0].Area - rounded.Area) <= 1e-9 * Math.Max(1, rounded.Area))
                    hits = false;
            }
            if (!hits)
            {
                if (region.Contains(CellGridSnapGeometry.Centroid(cell.Corners)))
                {
                    if (rim is not null && !KeepsVoronoiRim(rim, spec.Web, cell.Corners, round?.Arcs))
                    {
                        WarnThinRim(index);
                        continue;
                    }
                    var site = ToSketch(cell.Site);
                    var opening = round is { } complete
                        ? new WholeGridCell(index, site, PlaceVoronoiRound(complete.Arcs), complete.Area)
                        : CreateWholePolygon(index, site, cell.Corners, cell.Area);
                    cells.Add(new(index, CellOpeningKind.Whole, opening.Center, [opening.Outline], opening.Area));
                    area += opening.Area;
                    whole++;
                }
                continue;
            }
            if (!free && !snap)
                continue;

            // Rounding the clipped sharp polygon also rounds the corners created by the inset.
            if (rim is not null && round.HasValue && RoundVoronoiCut(region, polygon, spec.CornerRadius) is { } cut)
            {
                if (!KeepsVoronoiRim(rim, spec.Web, default, cut.Arcs))
                    WarnThinRim(index);
                else if (cut.Area > MinimumVoronoiTrimmedArea)
                    AddClipped(index, cell.Site, PlaceVoronoiRound(cut.Arcs), cut.Area);
                continue;
            }

            var pieces = round.HasValue ? roundedClip : CellGridFreeClip.Intersect(region, polygon, default, null);
            if (pieces is { Count: 0 })
                continue;
            if (pieces is { Count: 1 } && pieces[0].Area > 0)
            {
                var clipped = pieces[0];
                if (rim is not null && !Array.TrueForAll(clipped.Pieces, piece => rim.KeepsWeb(piece, spec.Web)))
                {
                    WarnThinRim(index);
                    continue;
                }

                var outline = round.HasValue
                    ? PlaceClippedVoronoiRound(clipped.Pieces)
                    : new PlanarProfileLoop([.. clipped.Pieces.Select(ToSketchPiece)]);
                if (outline is not null)
                {
                    AddClipped(index, cell.Site, outline, clipped.Area);
                    continue;
                }
            }

            warnings.Add($"Cell ({index.I}, {index.J}) could not be trimmed to the field and was left solid.");
        }

        if (withKeepout && !foundKeepoutOwner)
            throw UnsupportedVoronoiKeepout();

        return new(cells.ToImmutable(), whole, cells.Count - whole, area, warnings.ToImmutable());

        void WarnThinRim(CellGridIndex index) =>
            warnings.Add($"Cell ({index.I}, {index.J}) would leave a rim thinner than the web and was left solid.");

        void AddClipped(CellGridIndex index, Vector2d site, PlanarProfileLoop outline, double openingArea)
        {
            cells.Add(new(index, CellOpeningKind.Free, ToSketch(site), [outline], openingArea));
            area += openingArea;
        }
    }

    private static NotSupportedException UnsupportedVoronoiKeepout() =>
        new("A rounded Voronoi Free keep-out must be strictly contained by one complete rounded opening or split it into two components without contacting another opening or the outer field.");

    private static void RequireConvexVoronoiOutline(ReadOnlySpan<PlanarProfileLoop> field, bool rounded, bool withKeepout,
        CancellationToken cancellationToken)
    {
        var error = withKeepout
            ? "Rounded Voronoi Free clipping requires one closed convex straight outer outline and one convex straight or contained circular keep-out."
            : rounded
                ? "Rounded Voronoi fields require one closed convex outline of straight edges without holes."
                : "Voronoi free clipping requires one closed convex outline of straight edges without holes.";
        if (field.Length > (withKeepout ? 2 : 1))
            throw new NotSupportedException(error);
        var allowedCircle = withKeepout;
        foreach (var loop in field)
        {
            if (allowedCircle && IsCircularVoronoiLoop(loop))
            {
                allowedCircle = false;
                continue;
            }
            RequireConvexVoronoiLoop(loop, error, cancellationToken);
        }
    }

    private static bool IsCircularVoronoiLoop(PlanarProfileLoop loop) =>
        loop is not null && loop.Segments is [ProfileArc arc] && Math.Abs(arc.SweepRadians) == Math.Tau;

    private static void RequireConvexVoronoiLoop(PlanarProfileLoop loop, string error, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(loop);
        var segments = loop.Segments;
        if (segments.Length < 3 || segments[^1] is not ProfileLine previous ||
            !previous.End.OffsetFrom(previous.Start).TryUnitize(out var previousDirection))
            throw new NotSupportedException(error);

        var vertices = new HashSet<Point2d>();
        var orientation = 0;
        var totalTurn = 0d;
        foreach (var segment in segments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (segment is not ProfileLine line || previous.End != line.Start || !vertices.Add(line.Start) ||
                !line.End.OffsetFrom(line.Start).TryUnitize(out var direction))
                throw new NotSupportedException(error);

            var cross = previousDirection.Cross(direction);
            var dot = previousDirection.Dot(direction);
            var sign = Math.Sign(cross);
            if (sign == 0 && dot <= 0 || sign != 0 && orientation != 0 && sign != orientation)
                throw new NotSupportedException(error);

            if (sign != 0)
                orientation = sign;
            totalTurn += Math.Atan2(cross, dot);
            previous = line;
            previousDirection = direction;
        }

        // Consistent turn alone also admits star polygons. A convex outline turns exactly once.
        if (Math.Abs(Math.Abs(totalTurn) - Math.Tau) > 1e-8)
            throw new NotSupportedException(error);
    }
}
