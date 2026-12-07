// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cell_grid.rs and cell_grid/lattice.rs::cells_in.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The treatment applied to an opening in a cell grid plan.</summary>
public enum CellOpeningKind
{
    /// <summary>The complete cell lies inside the field.</summary>
    Whole,
    /// <summary>The opening is trimmed to the drawn field.</summary>
    Free,
    /// <summary>The opening follows snapped lattice edges.</summary>
    Snapped,
    /// <summary>The largest accepted single-chord opening follows an unsnapped boundary.</summary>
    Fallback,
}

/// <summary>A cell that opens in a field.</summary>
/// <param name="Index">The signed lattice coordinates.</param>
/// <param name="Kind">The treatment applied at the field boundary.</param>
/// <param name="Center">The center of the full cell in sketch coordinates.</param>
/// <param name="Loops">The opening's counterclockwise boundaries and clockwise holes.</param>
/// <param name="Area">The signed sum of the loop areas in square model units.</param>
public sealed record CellGridOpening(CellGridIndex Index, CellOpeningKind Kind, Point2d Center,
    ImmutableArray<PlanarProfileLoop> Loops, double Area);

/// <summary>The openings and combined open area of a field.</summary>
/// <param name="Cells">The openings in lattice traversal order.</param>
/// <param name="WholeCount">The number of complete openings.</param>
/// <param name="PartialCount">The number of openings clipped by the field.</param>
/// <param name="OpenArea">The sum of the opening areas in square model units.</param>
/// <param name="Warnings">Diagnostics for approximated boundaries or cells whose pieces cannot be joined.</param>
public sealed record CellGridPlan(ImmutableArray<CellGridOpening> Cells, int WholeCount, int PartialCount,
    double OpenArea, ImmutableArray<string> Warnings)
{
    /// <summary>The number of partial openings selected by the single-chord rule.</summary>
    public int FallbackCount { get; init; }
}

public sealed partial class CellGridLattice
{
    private const int MaximumCandidates = 100_000;

    /// <summary>Plans openings in a field whose loops alternate between material and holes by nesting depth.</summary>
    /// <param name="field">The closed sketch-plane boundary loops in either winding.</param>
    /// <param name="cancellationToken">Requests cancellation while the field and its cells are processed.</param>
    /// <returns>The ordered openings and their combined area.</returns>
    /// <remarks>Line and circular boundaries remain analytic. Bézier and conic boundaries use certified
    /// chord tolerances. On a tiling lattice, eligible straight edges snap toward the material and
    /// partial openings follow lattice chords. Circles and regular polygons use the whole-cell rule for snap clipping.
    /// Voronoi fields support whole openings at outer and keep-out boundaries, or free clipping against
    /// a single closed convex outline of straight edges. Rounded Voronoi fields require zero margin and a
    /// single closed convex straight outer outline. Free clipping can subtract one convex straight keep-out,
    /// with Free clipping on both boundaries, when it forms a clockwise hole in one complete rounded opening
    /// or has four separated transverse crossings away from segment joins and leaves two counterclockwise
    /// components. The keep-out must clear the outer boundary and the sharp outlines of other cells.
    /// Rounded snap mode trims openings inside a one-web rim and rounds resulting corners where possible.
    /// If the inset uses up a field edge, snap keeps only whole openings and reports a warning.</remarks>
    /// <exception cref="ArgumentException">The field contains an invalid or unrepresentable boundary.</exception>
    /// <exception cref="InvalidOperationException">The candidate count exceeds 100,000.</exception>
    /// <exception cref="NotSupportedException">The Voronoi field's boundary or clipping mode is unsupported.</exception>
    /// <exception cref="OperationCanceledException">The supplied cancellation token was canceled.</exception>
    public CellGridPlan Plan(ReadOnlySpan<PlanarProfileLoop> field, CancellationToken cancellationToken = default)
    {
        var spec = Specification;
        if (spec.Shape == CellGridShape.Voronoi)
            return PlanVoronoi(field, cancellationToken);

        var tiling = spec.Shape is CellGridShape.Hexagon or CellGridShape.Square or CellGridShape.Triangle;
        var fieldClip = ResolveClip(spec.Clipping);
        var holeClip = ResolveClip(spec.KeepoutClipping ?? spec.Clipping);
        var region = CellGridField.Create(field, spec, _pitch, cancellationToken);
        var snap = fieldClip == CellGridClipping.Snap || holeClip == CellGridClipping.Snap;
        CellGridSnapTemplates[] templates = [];
        if (snap && region.Bounds is not null)
        {
            var lattice = new CellGridSnapLattice(spec.Shape, spec.Size, spec.Web, _pitch);
            region = region.Snap(lattice, _pitch, fieldClip == CellGridClipping.Snap,
                holeClip == CellGridClipping.Snap, spec.SnapInset, cancellationToken);
            var first = lattice.Partition(LocalCorners(default, default));
            templates = spec.Shape == CellGridShape.Triangle ? [first, lattice.Partition(LocalCorners(new(1, 0), default))] : [first];
        }
        if (region.Bounds is not { } bounds)
            return new([], 0, 0, 0, region.Warnings);
        var round = spec.Shape == CellGridShape.Circle;
        var radius = spec.Size / 2;
        var circlePolygon = round ? Polygon(radius / Math.Cos(Math.PI / 64), 64, -Math.PI / 2 + Math.PI / 64) : [];
        var checkClearance = region.HasCurvedChords || round || spec.Margin > 0;
        var cells = ImmutableArray.CreateBuilder<CellGridOpening>();
        var warnings = region.Warnings.ToBuilder();
        var area = 0d;
        var whole = 0;
        var fallback = 0;
        foreach (var index in Candidates(bounds))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var local = LocalCenter(index);
            var center = new Point2d(local.X, local.Y);
            var corners = round ? Array.ConvertAll(circlePolygon, p => center.Along(p, 1)) : LocalCorners(index, local);
            var polygon = new CellGridConvex(corners);
            var inner = polygon.Shrink(CellGridPiece.BoundaryTolerance);
            var hits = region.Hits(inner);
            if (checkClearance)
            {
                if (region.HasClearanceContact(round ? radius : null, center, polygon, inner, spec.Margin))
                {
                    if (hits.Count == 0)
                        hits.Add((false, false));
                }
                else if (!snap)
                    hits.Clear();
            }
            if (hits.Count == 0)
            {
                if (region.Contains(center))
                    Add(CreateWholeOpening(index));
                continue;
            }

            var clip = SelectClip(hits, fieldClip, holeClip);
            if (clip == CellGridClipping.Whole)
                continue;
            if (clip == CellGridClipping.Snap)
            {
                var key = templates.Length == 2 && IsOdd(index) ? 1 : 0;
                var cell = ClipSnapped(region, index, center, templates[key], hits.All(h => h.IsLatticeLine), out var refused);
                if (cell is not null)
                    Add(cell);
                if (refused)
                    warnings.Add($"Cell ({index.I}, {index.J}) has an unresolved snapped outline and was left solid.");
                continue;
            }
            var clipped = CellGridFreeClip.Intersect(region, polygon, center, round ? radius : null);
            if (clipped is null)
            {
                warnings.Add($"Cell ({index.I}, {index.J}) could not be trimmed and was left solid.");
                continue;
            }
            var openArea = clipped.Sum(loop => loop.Area);
            if (openArea <= 1e-9)
                continue;
            var loops = ImmutableArray.CreateBuilder<PlanarProfileLoop>(clipped.Count);
            foreach (var loop in clipped)
                loops.Add(new([.. loop.Pieces.Select(ToSketchPiece)]));
            Add(new(index, CellOpeningKind.Free, ToSketch(local), loops.MoveToImmutable(), openArea));
        }
        return new(cells.ToImmutable(), whole, cells.Count - whole, area, warnings.ToImmutable()) { FallbackCount = fallback };

        CellGridClipping ResolveClip(CellGridClipping clip) =>
            !tiling && clip == CellGridClipping.Snap ? CellGridClipping.Whole : clip;

        void Add(CellGridOpening opening)
        {
            cells.Add(opening);
            area += opening.Area;
            whole += opening.Kind == CellOpeningKind.Whole ? 1 : 0;
            fallback += opening.Kind == CellOpeningKind.Fallback ? 1 : 0;
        }
    }

    private CellGridOpening CreateWholeOpening(CellGridIndex index)
    {
        var whole = GetWholeCell(index);
        return new(index, CellOpeningKind.Whole, whole.Center, [whole.Outline], whole.Area);
    }

    private CellGridOpening? ClipSnapped(CellGridField region, CellGridIndex index, Point2d center,
        CellGridSnapTemplates template, bool allLatticeLines, out bool refused)
    {
        refused = false;
        if (allLatticeLines)
        {
            var tiles = new List<Point2d[]>();
            var area = 0d;
            foreach (var local in template.Tiles)
            {
                var tile = Move(local);
                if (!region.Contains(CellGridSnapGeometry.Centroid(tile)))
                    continue;
                tiles.Add(tile);
                area += CellGridSnapGeometry.Area(tile);
            }
            if (tiles.Count == 0)
                return null;
            if (area >= _area * (1 - 1e-9))
                return CreateWholeOpening(index);
            var united = CellGridTileUnion.Build(tiles);
            if (united is not { Count: > 0 })
            {
                refused = true;
                return null;
            }
            return CreatePolygonOpening(CellOpeningKind.Snapped, united, area);
        }

        // Candidates start with the complete cell, followed by single-chord pieces in descending area.
        for (var i = 0; i < template.Candidates.Length; i++)
        {
            var candidate = Move(template.Candidates[i]);
            if (!region.Holds(candidate))
                continue;
            return i == 0 ? CreateWholeOpening(index) : CreatePolygonOpening(CellOpeningKind.Fallback,
                [candidate], CellGridSnapGeometry.Area(candidate));
        }
        return null;

        Point2d[] Move(Point2d[] polygon) => Array.ConvertAll(polygon, p => new Point2d(p.X + center.X, p.Y + center.Y));

        CellGridOpening CreatePolygonOpening(CellOpeningKind kind, IReadOnlyList<Point2d[]> outlines, double area)
        {
            var loops = ImmutableArray.CreateBuilder<PlanarProfileLoop>(outlines.Count);
            foreach (var polygon in outlines)
            {
                var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(polygon.Length);
                for (var i = 0; i < polygon.Length; i++)
                    segments.Add(ToSketchPiece(new(polygon[i], polygon[CellGridSnapGeometry.Next(i, polygon.Length)])));
                loops.Add(new(segments.MoveToImmutable()));
            }
            return new(index, kind, ToSketch(new(center.X, center.Y)), loops.MoveToImmutable(), area);
        }
    }

    private PlanarProfileSegment ToSketchPiece(CellGridPiece piece)
    {
        if (!piece.IsArc)
            return new ProfileLine(ToSketch(new(piece.Start.X, piece.Start.Y)), ToSketch(new(piece.End.X, piece.End.Y)));
        return new ProfileArc(ToSketch(new(piece.Center.X, piece.Center.Y)), piece.Radius,
            piece.StartAngle + Specification.AngleRadians, piece.Sweep);
    }

    private static CellGridClipping SelectClip(List<(bool IsHole, bool IsLatticeLine)> hits, CellGridClipping field, CellGridClipping hole)
    {
        var fieldHit = hits.Exists(hit => !hit.IsHole);
        var holeHit = hits.Exists(hit => hit.IsHole);
        if (!holeHit)
            return field;
        if (!fieldHit)
            return hole;
        if (field == CellGridClipping.Whole || hole == CellGridClipping.Whole)
            return CellGridClipping.Whole;
        return field == CellGridClipping.Free || hole == CellGridClipping.Free ? CellGridClipping.Free : CellGridClipping.Snap;
    }

    private IEnumerable<CellGridIndex> Candidates(Bounds2d bounds)
    {
        var lo = bounds.Min;
        var hi = bounds.Max;
        var spec = Specification;
        var s = spec.Size;
        var shape = spec.Shape;
        if (shape == CellGridShape.Triangle)
        {
            var rt = s / 2 + spec.Web / 2;
            var dx = (2 * Sqrt3 * rt) / 2;
            var dy = 3 * rt;
            var (i0, i1) = Range((lo.X - s) / dx, (hi.X + s) / dx);
            var (j0, j1) = Range((lo.Y - s - rt) / dy, (hi.Y + s) / dy);
            if (i0 > i1 || j0 > j1)
                yield break;
            CheckCount(Count(i0, i1) * Count(j0, j1));
            for (var j = j0; j <= j1; j++)
                for (var i = i0; i <= i1; i++)
                    yield return new(i, j);
            yield break;
        }
        var round = shape == CellGridShape.Circle;
        var d = round ? s / (2 * Math.Cos(Math.PI / 64)) :
            shape == CellGridShape.RegularPolygon ? _outline.Max(point => Math.Sqrt(point.LengthSquared)) : s / 2;
        var hexagonal = shape is CellGridShape.Hexagon or CellGridShape.Voronoi;
        var staggered = hexagonal || shape != CellGridShape.Square && spec.CenterGrid == CellCenterGrid.Hexagonal;
        var extentX = hexagonal ? s / Sqrt3 : d;
        var step = staggered ? _pitch * Sqrt3 / 2 : _pitch;
        var (first, last) = Range((lo.X - extentX) / step, (hi.X + extentX) / step);
        if (staggered)
            CheckCount(Count(first, last) * ((hi.Y - lo.Y + 2 * d) / _pitch + 2), 4 * MaximumCandidates);
        else
        {
            var (j0, j1) = Range((lo.Y - d) / _pitch, (hi.Y + d) / _pitch);
            if (j0 > j1)
                yield break;
            CheckCount(Count(first, last) * Count(j0, j1));
        }
        var count = 0;
        for (var i = first; i <= last; i++)
        {
            var shift = staggered ? i * _pitch / 2 : 0;
            var (j0, j1) = Range((lo.Y - d - shift) / _pitch, (hi.Y + d - shift) / _pitch);
            for (var j = j0; j <= j1; j++)
            {
                CheckCount(++count);
                yield return new(i, j);
            }
        }

        static (long First, long Last) Range(double low, double high) => ((long)Math.Ceiling(low), (long)Math.Floor(high));
        static double Count(long low, long high) => Math.Max(0, (double)high - low + 1);

        static void CheckCount(double count, int limit = MaximumCandidates)
        {
            if (count > limit)
                throw new InvalidOperationException("The field reaches more than 100,000 cell candidates.");
        }
    }
}
