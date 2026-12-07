// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lattice and full openings in SolidCore's cell_grid.rs and cell_grid/lattice.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The shape of a cell with the specified inscribed diameter.</summary>
public enum CellGridShape
{
    /// <summary>A flat-top regular hexagon at zero rotation.</summary>
    Hexagon,
    /// <summary>An axis-aligned square at zero rotation.</summary>
    Square,
    /// <summary>An equilateral triangle that alternates its orientation.</summary>
    Triangle,
    /// <summary>A circle.</summary>
    Circle,
    /// <summary>A regular polygon with its bottom edge horizontal at zero rotation.</summary>
    RegularPolygon,
    /// <summary>A convex cell of seeded sites on a hexagonal lattice.</summary>
    Voronoi,
}

/// <summary>The lattice of centers for circles and regular polygons.</summary>
public enum CellCenterGrid
{
    /// <summary>Staggered columns on a hexagonal lattice.</summary>
    Hexagonal,
    /// <summary>Aligned rows and columns.</summary>
    Square,
}

/// <summary>The treatment of an opening at a field boundary.</summary>
public enum CellGridClipping
{
    /// <summary>Keeps complete openings.</summary>
    Whole,
    /// <summary>Adapts eligible straight edges to lattice lines or keeps a one-web rim for rounded Voronoi fields.</summary>
    Snap,
    /// <summary>Trims openings to an authored boundary.</summary>
    Free,
}

/// <summary>Represents a cell grid's geometry and boundary settings.</summary>
/// <param name="Shape">The cell shape.</param>
/// <param name="Sides">The regular polygon's side count, used when the shape is a regular polygon.</param>
/// <param name="CenterGrid">The layout of circle and regular polygon centers.</param>
/// <param name="Size">The inscribed diameter in model units.</param>
/// <param name="Web">The gap between neighbors in model units.</param>
/// <param name="AngleRadians">The rotation about the anchor.</param>
/// <param name="Anchor">The lattice center of index (0, 0) in the sketch plane.</param>
/// <param name="Clipping">The treatment at a field edge.</param>
/// <param name="KeepoutClipping">The treatment at a hole edge, or the field's setting when absent.</param>
/// <param name="SnapInset">The additional number of lattice lines a snapped field edge moves inward.</param>
/// <param name="Margin">The additional clearance required in whole-cell clipping.</param>
public sealed record CellGridSpecification(CellGridShape Shape = CellGridShape.Hexagon, int Sides = 8,
    CellCenterGrid CenterGrid = CellCenterGrid.Hexagonal, double Size = 5, double Web = 1.2,
    double AngleRadians = 0, Point2d Anchor = default, CellGridClipping Clipping = CellGridClipping.Snap,
    CellGridClipping? KeepoutClipping = null, int SnapInset = 0, double Margin = 0)
{
    internal const double DefaultVoronoiIrregularity = .7;

    /// <summary>Gets the seed that selects the site offsets of the Voronoi grid.</summary>
    public uint Seed { get; init; }

    /// <summary>Gets the fraction of half a pitch in which each Voronoi site may move, from zero through one.</summary>
    public double Irregularity { get; init; } = DefaultVoronoiIrregularity;

    /// <summary>Gets the requested corner radius of a complete Voronoi opening, in model units.</summary>
    /// <remarks>Zero produces a sharp opening. A positive radius is limited to 90 percent of the polygon centroid's
    /// clearance from its sides. A rounded field requires zero margin and a single convex straight outline.
    /// Whole clipping retains complete openings, free clipping cuts the rounded boundary as drawn, and snap clipping
    /// rounds eligible clipped corners inside a rim one web wide.</remarks>
    public double CornerRadius { get; init; }
}

/// <summary>Identifies a lattice cell by its two signed integer coordinates.</summary>
/// <param name="I">The first lattice coordinate.</param>
/// <param name="J">The second lattice coordinate.</param>
public readonly record struct CellGridIndex(long I, long J);

/// <summary>Represents a complete cell before intersections with a field boundary are applied.</summary>
/// <param name="Index">The integer lattice coordinates.</param>
/// <param name="Center">The cell center in sketch coordinates.</param>
/// <param name="Outline">The counterclockwise boundary in sketch coordinates.</param>
/// <param name="Area">The opening's area in square model units.</param>
public sealed record WholeGridCell(CellGridIndex Index, Point2d Center, PlanarProfileLoop Outline, double Area);

/// <summary>Evaluates indexed cell geometry in the sketch plane.</summary>
public sealed partial class CellGridLattice
{
    private const double Sqrt3 = 1.7320508075688772;
    private readonly Vector2d[] _outline;
    private readonly double _pitch;
    private readonly double _area;
    private readonly double _sine;
    private readonly double _cosine;

    /// <summary>Creates a lattice with stable centers computed directly from integer indices.</summary>
    /// <param name="specification">The grid dimensions, orientation, phase and boundary settings.</param>
    /// <exception cref="ArgumentException">A setting is outside the admitted grid range.</exception>
    public CellGridLattice(CellGridSpecification specification)
    {
        ArgumentNullException.ThrowIfNull(specification);
        Validate(specification);
        Specification = specification;
        (_sine, _cosine) = Math.SinCos(specification.AngleRadians);
        var s = specification.Size;
        var r = s / 2;
        _pitch = s + specification.Web;
        switch (specification.Shape)
        {
            case CellGridShape.Hexagon:
            case CellGridShape.Voronoi:
                _outline = Polygon(s / Sqrt3, 6, 0);
                _area = Sqrt3 / 2 * s * s;
                break;
            case CellGridShape.Square:
                _outline = [new(-r, -r), new(r, -r), new(r, r), new(-r, r)];
                _area = s * s;
                break;
            case CellGridShape.Triangle:
                _outline = [new(-Sqrt3 * r, -r), new(Sqrt3 * r, -r), new(0, 2 * r)];
                _area = 3 * Sqrt3 * r * r;
                break;
            case CellGridShape.RegularPolygon:
                var step = Math.PI / specification.Sides;
                _outline = Polygon(r / Math.Cos(step), specification.Sides, -Math.PI / 2 + step);
                _area = PolygonArea(_outline);
                _pitch = PolygonPitch(_outline, specification.CenterGrid, specification.Web);
                break;
            default:
                _outline = [];
                _area = Math.PI * r * r;
                break;
        }
    }

    /// <summary>The settings used to construct this lattice.</summary>
    public CellGridSpecification Specification { get; }

    /// <summary>Returns the center of an indexed cell in sketch coordinates.</summary>
    /// <param name="index">The signed integer coordinates of the cell.</param>
    /// <returns>The center after rotation and translation of the lattice.</returns>
    /// <remarks>For a Voronoi grid, this is the unshifted lattice center. The complete cell reports its shifted site.</remarks>
    public Point2d GetCenter(CellGridIndex index) => ToSketch(LocalCenter(index));

    /// <summary>Returns the complete centered opening at an index.</summary>
    /// <param name="index">The signed integer coordinates of the cell.</param>
    /// <returns>The counterclockwise outline and its area, including exact circular arcs for rounded Voronoi corners.</returns>
    /// <exception cref="ArithmeticException">The opening or its neighborhood cannot be represented at that index.</exception>
    public WholeGridCell GetWholeCell(CellGridIndex index)
    {
        if (Specification.Shape == CellGridShape.Voronoi)
        {
            if (ReadVoronoiCell(index) is not { } cell)
                throw new ArithmeticException("The Voronoi cell has no representable opening.");

            var site = ToSketch(cell.Site);
            if (Specification.CornerRadius > 0 && RoundVoronoiOpening(cell.Corners, Specification.CornerRadius) is { } round)
                return new(index, site, PlaceVoronoiRound(round.Arcs), round.Area);

            return CreateWholePolygon(index, site, cell.Corners, cell.Area);
        }

        var local = LocalCenter(index);
        var center = ToSketch(local);
        if (Specification.Shape == CellGridShape.Circle)
        {
            var radius = Specification.Size / 2;
            if (!(center.X - radius < center.X && center.X + radius > center.X &&
                  center.Y - radius < center.Y && center.Y + radius > center.Y))
                throw new ArithmeticException("The cell radius collapses at its sketch coordinates.");
            return new(index, center, new PlanarProfileLoop(
                [new ProfileArc(center, radius, Specification.AngleRadians, Math.Tau)]), _area);
        }
        return CreateWholePolygon(index, center, LocalCorners(index, local), _area);
    }

    private WholeGridCell CreateWholePolygon(CellGridIndex index, Point2d center, Point2d[] corners, double area)
    {
        for (var i = 0; i < corners.Length; i++)
            corners[i] = ToSketch(new(corners[i].X, corners[i].Y));
        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(corners.Length);
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % corners.Length];
            if (a == b)
                throw new ArithmeticException("A cell edge collapses at its sketch coordinates.");
            segments.Add(new ProfileLine(a, b));
        }
        return new(index, center, new PlanarProfileLoop(segments.MoveToImmutable()), area);
    }

    private Vector2d LocalCenter(CellGridIndex index)
    {
        var i = (double)index.I;
        var j = (double)index.J;
        if (Specification.Shape == CellGridShape.Triangle)
        {
            var r = Specification.Size / 2 + Specification.Web / 2;
            return new(i * (2 * Sqrt3 * r) / 2, j * (3 * r) + (IsOdd(index) ? r : 0));
        }
        if (Specification.Shape is CellGridShape.Hexagon or CellGridShape.Voronoi)
            return new(i * (_pitch * Sqrt3 / 2), i * _pitch / 2 + j * _pitch);
        if (Specification.Shape != CellGridShape.Square && Specification.CenterGrid == CellCenterGrid.Hexagonal)
            return new(i * _pitch * Sqrt3 / 2, i * _pitch / 2 + j * _pitch);
        return new(i * _pitch, j * _pitch);
    }

    private Point2d ToSketch(Vector2d point) => new(
        Specification.Anchor.X + (_cosine * point.X - _sine * point.Y),
        Specification.Anchor.Y + (_sine * point.X + _cosine * point.Y));

    private Point2d[] LocalCorners(CellGridIndex index, Vector2d local)
    {
        var sign = Specification.Shape == CellGridShape.Triangle && IsOdd(index) ? -1 : 1;
        var corners = new Point2d[_outline.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var p = _outline[i];
            corners[i] = new(local.X + p.X * sign, local.Y + p.Y * sign);
        }
        return corners;
    }

    private static bool IsOdd(CellGridIndex index) => ((index.I ^ index.J) & 1) != 0;

    private static Vector2d[] Polygon(double radius, int count, double start)
    {
        var result = new Vector2d[count];
        for (var i = 0; i < count; i++)
        {
            var angle = start + Math.Tau * i / count;
            var (sin, cos) = Math.SinCos(angle);
            result[i] = new(radius * cos, radius * sin);
        }
        return result;
    }

    private static double PolygonArea(ReadOnlySpan<Vector2d> points)
    {
        var area = 0d;
        for (var i = 1; i + 1 < points.Length; i++)
        {
            var a = points[i];
            var b = points[i + 1];
            var origin = points[0];
            area += (a.X - origin.X) * (b.Y - origin.Y) - (a.Y - origin.Y) * (b.X - origin.X);
        }
        return .5 * area;
    }

    private static double PolygonPitch(ReadOnlySpan<Vector2d> points, CellCenterGrid grid, double web)
    {
        ReadOnlySpan<(double Angle, double Reach)> directions = grid == CellCenterGrid.Hexagonal
            ? [(Math.PI / 2, 1), (Math.PI / 6, 1), (-Math.PI / 6, 1)]
            : [(0, 1), (Math.PI / 2, 1), (Math.PI / 4, 1.4142135623730951), (-Math.PI / 4, 1.4142135623730951)];
        var pitch = 0d;
        foreach (var (angle, reach) in directions)
        {
            var (sin, cos) = Math.SinCos(angle);
            var direction = new Vector2d(cos, sin);
            var lo = double.PositiveInfinity;
            var hi = double.NegativeInfinity;
            foreach (var point in points)
            {
                var t = point.Dot(direction);
                lo = Math.Min(lo, t);
                hi = Math.Max(hi, t);
            }
            pitch = Math.Max(pitch, (hi - lo + web) / reach);
        }
        return pitch;
    }

    private static void Validate(CellGridSpecification spec)
    {
        if (!Enum.IsDefined(spec.Shape) || !Enum.IsDefined(spec.CenterGrid) || !Enum.IsDefined(spec.Clipping) ||
            spec.KeepoutClipping is { } keepout && !Enum.IsDefined(keepout))
            throw new ArgumentException("A cell grid uses supported shape, center and clipping modes.", nameof(spec));
        if (!(spec.Size is >= 1e-3 and <= 1e9 && spec.Web is >= 1e-3 and <= 1e9 &&
              Math.Abs(spec.AngleRadians) <= 1e6 && Math.Abs(spec.Anchor.X) <= 1e9 && Math.Abs(spec.Anchor.Y) <= 1e9))
            throw new ArgumentException("The grid dimensions, angle or anchor exceed the admitted range.", nameof(spec));
        if (!(spec.Irregularity is >= 0 and <= 1))
            throw new ArgumentException("Voronoi irregularity must be finite and between zero and one.", nameof(spec));
        if (!(spec.CornerRadius is >= 0 and <= 1e9))
            throw new ArgumentException("Voronoi corner radius must be finite and between zero and one billion.", nameof(spec));
        if (spec.Shape == CellGridShape.RegularPolygon && spec.Sides is < 3 or > 64)
            throw new ArgumentException("A regular grid polygon uses three through 64 sides.", nameof(spec));
        if (spec.SnapInset is < 0 or > 1000 || spec.SnapInset > 0 && spec.Clipping != CellGridClipping.Snap)
            throw new ArgumentException("A nonzero inset requires snap clipping and at most 1000 lines.", nameof(spec));
        if (!(spec.Margin is >= 0 and <= 1e9) ||
            spec.Margin > 0 && (spec.Clipping != CellGridClipping.Whole ||
                                (spec.KeepoutClipping ?? spec.Clipping) != CellGridClipping.Whole))
            throw new ArgumentException("A nonzero margin requires whole clipping at both field and hole boundaries.", nameof(spec));
    }
}
