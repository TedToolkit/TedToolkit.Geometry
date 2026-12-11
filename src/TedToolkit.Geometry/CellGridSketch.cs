// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/cell_grid/sketch.rs and the sketch-grid methods of solidcore-ops/src/cell_grid.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Defines a closed sketched cell and its repeating lattice.</summary>
/// <param name="Profile">One loop of lines and circular arcs in cell coordinates.</param>
/// <param name="PitchX">The distance between cell origins in a row.</param>
/// <param name="PitchY">The distance between rows.</param>
/// <param name="Origin">The point placed at each lattice station. An absent value uses the region centroid.</param>
/// <param name="Stagger">The shift of each row as a fraction of <paramref name="PitchX"/>.</param>
/// <param name="CellAngleRadians">The turn of each profile about its own origin before the grid rotation.</param>
/// <param name="Flip">Whether to reflect cells in the vertical axis when the sum of their indices is odd.</param>
public sealed record SketchCell(PlanarProfileLoop Profile, double PitchX, double PitchY,
    Point2d? Origin = null, double Stagger = 0, double CellAngleRadians = 0, bool Flip = false);

/// <summary>Places a recurring sketched cell in a planar field.</summary>
public static class CellGridSketch
{
    /// <summary>The greatest allowed number of segments in the cell profile.</summary>
    public const int MaximumProfileSegments = 256;

    /// <summary>The greatest distance of any profile point from the cell origin, in model units.</summary>
    public const double MaximumReach = 1e6;

    private const double MinimumPitch = 1e-3;
    private const double MaximumCoordinate = 1e9;
    private const double MaximumAngle = 1e6;
    private const double JoinTolerance = 1e-4;
    private const double Touch = 1e-6;
    private const double Graze = 1e-9;
    private const int MaximumNeighbors = 2000;
    private const int MaximumNeighborRow = 100_000;
    private const int MaximumCandidates = 100_000;

    private readonly record struct Layout(double PitchX, double ShiftX, double PitchY)
    {
        internal Vector2d Center(CellGridIndex index) => new(index.I * PitchX + index.J * ShiftX, index.J * PitchY);
    }

    private readonly record struct Placement(Point2d Anchor, double Angle)
    {
        private readonly (double Sine, double Cosine) _turn = Math.SinCos(Angle);

        internal Point2d Apply(Vector2d point) => new(Anchor.X + (_turn.Cosine * point.X - _turn.Sine * point.Y),
            Anchor.Y + (_turn.Sine * point.X + _turn.Cosine * point.Y));
    }

    private sealed record Prepared(Layout Layout, CellGridContour Even, CellGridContour Odd, double Area, double Reach, bool Flip)
    {
        internal CellGridContour Select(CellGridIndex index) => Flip && ((index.I ^ index.J) & 1) != 0 ? Odd : Even;
    }

    /// <summary>Returns the origin of the sketched cell at a signed lattice index.</summary>
    /// <param name="specification">The grid angle and anchor, with shared placement settings.</param>
    /// <param name="cell">The cell that supplies pitch, stagger and placement settings.</param>
    /// <param name="index">The signed lattice coordinates.</param>
    /// <returns>The placed origin in field coordinates.</returns>
    /// <exception cref="ArgumentException">A layout or grid placement setting is invalid.</exception>
    public static Point2d GetCenter(CellGridSpecification specification, SketchCell cell, CellGridIndex index)
    {
        ValidatePlacement(specification);
        var layout = ReadLayout(cell);
        return new Placement(specification.Anchor, specification.AngleRadians).Apply(layout.Center(index));
    }

    /// <summary>Plans whole or freely clipped openings from the same sketched cell.</summary>
    /// <param name="field">The closed field and keep-out loops in sketch coordinates.</param>
    /// <param name="cell">The profile and repeating cell layout.</param>
    /// <param name="specification">The web, anchor, grid angle, clipping settings and whole-cell margin.</param>
    /// <param name="cancellationToken">Requests cancellation during validation and planning.</param>
    /// <returns>The openings in row and column order and their aggregate measures.</returns>
    /// <remarks>Free clipping follows conics and Béziers within 0.0001 model units. Whole clipping checks clearance from the original field curves.</remarks>
    /// <exception cref="ArgumentException">The profile, layout, field, or boundary settings are invalid.</exception>
    /// <exception cref="InvalidOperationException">The field reaches more than 100,000 candidate cells.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public static CellGridPlan Plan(ReadOnlySpan<PlanarProfileLoop> field, SketchCell cell, CellGridSpecification specification,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ValidatePlanningOptions(specification);
        var prepared = Prepare(cell, specification.Web, cancellationToken);
        var region = CellGridField.Create(field, specification, Math.Max(prepared.Layout.PitchX, prepared.Layout.PitchY),
            cancellationToken, distinguishMeasuredKeepouts: true);
        if (region.Bounds is not { } bounds)
            return new([], 0, 0, 0, region.Warnings);

        var placement = new Placement(specification.Anchor, specification.AngleRadians);
        var openings = ImmutableArray.CreateBuilder<CellGridOpening>();
        var warnings = region.Warnings.ToBuilder();
        var whole = 0;
        var openArea = 0d;
        foreach (var index in Candidates(prepared.Layout, bounds, prepared.Reach, cancellationToken))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var local = prepared.Layout.Center(index);
            var contour = Translate(prepared.Select(index), local);
            if (!region.HasSketchBoundary(contour.Bounds))
            {
                if (region.Contains(contour.Pieces[0].Start))
                    AddWhole();
                continue;
            }

            var clipped = CellGridFreeClip.Intersect(region, contour, cancellationToken);
            if (clipped is null)
            {
                warnings.Add($"Cell ({index.I}, {index.J}) could not be trimmed and was left solid.");
                continue;
            }
            if (IsUnchanged(contour, clipped, prepared.Area))
            {
                AddWhole();
                continue;
            }
            if (clipped.Count == 0 || !AllowsFreeClip(region, contour, clipped, specification))
                continue;
            var area = clipped.Sum(MeasureArea);
            if (area > Graze)
                Add(CellOpeningKind.Free, clipped, area);

            void AddWhole()
            {
                if (region.ClearsOriginalSketchBoundaries(contour, specification, cancellationToken))
                    Add(CellOpeningKind.Whole, [contour], prepared.Area);
            }

            void Add(CellOpeningKind kind, IReadOnlyList<CellGridContour> loops, double area)
            {
                var outlines = ImmutableArray.CreateBuilder<PlanarProfileLoop>(loops.Count);
                foreach (var loop in loops)
                {
                    var outline = ReadPlacedLoop(loop, placement);
                    if (!outline.IsClosed(JoinTolerance))
                    {
                        warnings.Add($"Cell ({index.I}, {index.J}) could not be expressed as a closed outline and was left solid.");
                        return;
                    }
                    outlines.Add(outline);
                }
                openings.Add(new(index, kind, placement.Apply(local), outlines.MoveToImmutable(), area));
                openArea += area;
                if (kind == CellOpeningKind.Whole)
                    whole++;
            }
        }
        return new(openings.ToImmutable(), whole, openings.Count - whole, openArea, warnings.ToImmutable());
    }

    internal static void ValidatePlanningOptions(CellGridSpecification specification)
    {
        ArgumentNullException.ThrowIfNull(specification);
        if (specification.Clipping == CellGridClipping.Snap || specification.KeepoutClipping == CellGridClipping.Snap)
            throw new ArgumentException("Snap needs the cell's own lattice chords. Use whole or free clipping.", nameof(specification));
        if (!(specification.Web is >= 0 and <= MaximumCoordinate))
            throw new ArgumentException("The sketch web must be from zero to one billion model units.", nameof(specification));
        ValidatePlacement(specification);
    }

    private static void ValidatePlacement(CellGridSpecification specification)
    {
        ArgumentNullException.ThrowIfNull(specification);
        if (!Enum.IsDefined(specification.Clipping) ||
            specification.KeepoutClipping is { } keepout && !Enum.IsDefined(keepout))
            throw new ArgumentException("A cell field uses a supported boundary clipping mode.", nameof(specification));
        if (specification.SnapInset is < 0 or > 1000 || specification.SnapInset > 0 && specification.Clipping != CellGridClipping.Snap)
            throw new ArgumentException("A nonzero snap inset requires snap clipping and at most 1000 lines.", nameof(specification));
        if (!(specification.Irregularity is >= 0 and <= 1 && specification.CornerRadius is >= 0 and <= MaximumCoordinate))
            throw new ArgumentException("The corner radius or irregularity exceeds the grid range.", nameof(specification));
        if (!(specification.Margin is >= 0 and <= MaximumCoordinate) || specification.Margin > 0 &&
            (specification.Clipping != CellGridClipping.Whole ||
             (specification.KeepoutClipping ?? specification.Clipping) != CellGridClipping.Whole))
            throw new ArgumentException("A positive margin requires whole clipping at the field and keep-out boundaries.", nameof(specification));
        if (!(Math.Abs(specification.AngleRadians) <= MaximumAngle && ValidPoint(specification.Anchor)))
            throw new ArgumentException("The grid angle or anchor exceeds the admitted range.", nameof(specification));
    }

    private static Layout ReadLayout(SketchCell cell)
    {
        ArgumentNullException.ThrowIfNull(cell);
        if (!(cell.PitchX is >= MinimumPitch and <= MaximumCoordinate && cell.PitchY is >= MinimumPitch and <= MaximumCoordinate &&
              cell.Stagger is >= 0 and <= 1 && Math.Abs(cell.CellAngleRadians) <= MaximumAngle &&
              (cell.Origin is not { } origin || ValidPoint(origin))))
            throw new ArgumentException("The sketch pitch, stagger, cell angle or origin exceeds the admitted range.", nameof(cell));
        return new(cell.PitchX, cell.Stagger * cell.PitchX, cell.PitchY);
    }

    private static bool ValidPoint(Point2d point) => Math.Abs(point.X) <= MaximumCoordinate && Math.Abs(point.Y) <= MaximumCoordinate;

    private static Prepared Prepare(SketchCell cell, double web, CancellationToken token)
    {
        var layout = ReadLayout(cell);
        ArgumentNullException.ThrowIfNull(cell.Profile);
        var segments = cell.Profile.Segments;
        if (segments.Length is 0 or > MaximumProfileSegments)
            throw new ArgumentException("A sketched cell profile must have between 1 and 256 segments.", nameof(cell));
        var pieces = new CellGridPiece[segments.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var segment = segments[i];
            CellGridField.ValidateSegment(segment);
            pieces[i] = segment switch
            {
                ProfileLine line => new(line.Start, line.End),
                ProfileArc arc => CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
                _ => throw new ArgumentException("A sketched cell profile uses lines and circular arcs.", nameof(cell)),
            };
        }
        if (!cell.Profile.IsClosed(JoinTolerance))
            throw new ArgumentException("The sketched cell profile must close within 0.0001 model units.", nameof(cell));
        CheckSelfContacts(pieces, token);

        var origin = cell.Origin ?? ReadCentroid(pieces);
        var even = Place(pieces, origin, cell.CellAngleRadians, false);
        var area = MeasureArea(even);
        if (!(double.IsFinite(area) && area >= MinimumPitch * MinimumPitch))
            throw new ArgumentException("The sketched cell does not enclose the minimum area of 0.000001 square model units.", nameof(cell));
        var reach = MeasureReach(even);
        if (!(reach <= MaximumReach))
            throw new ArgumentException("The sketched cell reaches more than one million model units from its origin.", nameof(cell));
        var odd = cell.Flip ? Place(pieces, origin, cell.CellAngleRadians, true) : even;
        if (area > layout.PitchX * layout.PitchY * (1 + Graze))
            throw new ArgumentException("The profile area is larger than the area available at the stated pitches.", nameof(cell));
        var prepared = new Prepared(layout, even, odd, area, reach, cell.Flip);
        CheckNeighbors(prepared, web, token);
        return prepared;
    }

    private static void CheckSelfContacts(CellGridPiece[] pieces, CancellationToken token)
    {
        var bounds = Array.ConvertAll(pieces, piece => piece.GetBounds());
        Span<Point2d> hits = stackalloc Point2d[4];
        for (var i = 0; i < pieces.Length - 1; i++)
        {
            token.ThrowIfCancellationRequested();
            var first = pieces[i];
            for (var j = i + 1; j < pieces.Length; j++)
            {
                if (!CellGridBoundaryIndex.Overlaps(bounds[i], bounds[j], 1e-9))
                    continue;
                var second = pieces[j];
                var next = j == i + 1 && first.End.DistanceTo(second.Start) <= Touch;
                var wraps = i == 0 && j == pieces.Length - 1 && second.End.DistanceTo(first.Start) <= Touch;
                var count = CellGridFreeClip.Intersections(first, second, hits);
                foreach (var hit in hits[..count])
                    if (!(next && hit.DistanceTo(first.End) <= Touch || wraps && hit.DistanceTo(second.End) <= Touch))
                        throw new ArgumentException($"The sketched cell crosses or touches itself at segments {i} and {j}.");
                if (count > 0 && (Owns(first, second) || Owns(second, first)))
                    throw new ArgumentException($"The sketched cell overlaps itself at segments {i} and {j}.");
            }
        }
    }

    private static Point2d ReadCentroid(CellGridPiece[] pieces)
    {
        var reference = pieces[0].Start;
        var area = 0d;
        var momentX = 0d;
        var momentY = 0d;
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var a = piece.Start.OffsetFrom(reference);
            var b = pieces[(i + 1) % pieces.Length].Start.OffsetFrom(reference);
            var triangle = .5 * a.Cross(b);
            area += triangle;
            momentX += (a.X + b.X) * triangle / 3;
            momentY += (a.Y + b.Y) * triangle / 3;
            if (!piece.IsArc)
                continue;
            var difference = AngleMinusSine(Math.Abs(piece.Sweep));
            var signedArea = Math.CopySign(.5 * piece.Radius * piece.Radius * difference, piece.Sweep);
            var half = Math.Sin(piece.Sweep / 2);
            var offset = 4 * piece.Radius * Math.Abs(half * half * half) / (3 * difference);
            var (sine, cosine) = Math.SinCos(piece.StartAngle + piece.Sweep / 2);
            var center = piece.Center.OffsetFrom(reference);
            area += signedArea;
            momentX += (center.X + cosine * offset) * signedArea;
            momentY += (center.Y + sine * offset) * signedArea;
        }
        if (!(Math.Abs(area) >= MinimumPitch * MinimumPitch))
            throw new ArgumentException("The sketched cell does not enclose the minimum area.");
        var centroid = reference.Along(new(momentX / area, momentY / area), 1);
        if (!(double.IsFinite(centroid.X) && double.IsFinite(centroid.Y)))
            throw new ArgumentException("The sketched cell centroid is outside the finite range.");
        return centroid;
    }

    private static double AngleMinusSine(double angle)
    {
        if (angle >= .1)
            return angle - Math.Sin(angle);
        var square = angle * angle;
        return angle * square / 6 * (1 - square / 20 * (1 - square / 42 * (1 - square / 72)));
    }

    private static double MeasureArea(CellGridContour contour)
    {
        var reference = contour.Pieces[0].Start;
        var area = 0d;
        foreach (var piece in contour.Pieces)
        {
            area += .5 * piece.Start.OffsetFrom(reference).Cross(piece.End.OffsetFrom(reference));
            if (piece.IsArc)
                area += Math.CopySign(.5 * piece.Radius * piece.Radius * AngleMinusSine(Math.Abs(piece.Sweep)), piece.Sweep);
        }
        return area;
    }

    private static double MeasureReach(CellGridContour contour)
    {
        var reach = 0d;
        foreach (var piece in contour.Pieces)
        {
            reach = Math.Max(reach, Math.Max(piece.Start.DistanceTo(default), piece.End.DistanceTo(default)));
            if (piece.IsArc && piece.IncludesAngle(Math.Atan2(piece.Center.Y, piece.Center.X), 0))
                reach = Math.Max(reach, piece.Center.DistanceTo(default) + piece.Radius);
        }
        return reach;
    }

    private static CellGridContour Place(CellGridPiece[] pieces, Point2d origin, double angle, bool flip)
    {
        var rotation = new Placement(default, angle);
        var contour = new CellGridContour(Array.ConvertAll(pieces, piece => piece.IsArc ? piece with
        {
            Start = Move(piece.Start), End = Move(piece.End), Center = Move(piece.Center),
            StartAngle = (flip ? Math.PI - piece.StartAngle : piece.StartAngle) + angle,
            Sweep = flip ? -piece.Sweep : piece.Sweep,
        } : new(Move(piece.Start), Move(piece.End))));
        return MeasureArea(contour) >= 0 ? contour : new([.. contour.Pieces.Reverse().Select(piece => piece.Reverse())]);

        Point2d Move(Point2d point)
        {
            var delta = point.OffsetFrom(origin);
            return rotation.Apply(flip ? new(-delta.X, delta.Y) : delta);
        }
    }

    private static CellGridContour Translate(CellGridContour contour, Vector2d offset) =>
        new(Array.ConvertAll(contour.Pieces, piece => piece with
        {
            Start = piece.Start.Along(offset, 1), End = piece.End.Along(offset, 1),
            Center = piece.IsArc ? piece.Center.Along(offset, 1) : default,
        }));

    private static PlanarProfileLoop ReadPlacedLoop(CellGridContour contour, Placement placement) =>
        new([.. contour.Pieces.Select(piece => piece.IsArc
            ? (PlanarProfileSegment)new ProfileArc(placement.Apply(piece.Center.OffsetFrom(default)), piece.Radius,
                piece.StartAngle + placement.Angle, piece.Sweep)
            : new ProfileLine(placement.Apply(piece.Start.OffsetFrom(default)), placement.Apply(piece.End.OffsetFrom(default))))]);

    private static bool IsUnchanged(CellGridContour cell, IReadOnlyList<CellGridContour> clips, double area) =>
        clips.Count == 1 && Math.Abs(MeasureArea(clips[0]) - area) <= Graze * area &&
        clips[0].Pieces.All(piece => cell.Pieces.Any(edge => Owns(edge, piece)));

    private static bool Owns(CellGridPiece outline, CellGridPiece piece)
    {
        const double tolerance = CellGridPiece.BoundaryTolerance;
        if (outline.IsArc != piece.IsArc)
            return false;
        if (outline.DistanceTo(piece.Start) > tolerance || outline.DistanceTo(piece.End) > tolerance)
            return false;
        if (!piece.IsArc)
            return true;
        if (outline.Center.DistanceTo(piece.Center) > tolerance || Math.Abs(outline.Radius - piece.Radius) > tolerance ||
            (outline.Sweep > 0) != (piece.Sweep > 0))
            return false;
        var offset = (outline.Sweep > 0 ? piece.StartAngle - outline.StartAngle : outline.StartAngle - piece.StartAngle) % Math.Tau;
        if (offset < 0)
            offset += Math.Tau;
        if ((Math.Tau - offset) * outline.Radius <= tolerance)
            offset = 0;
        return (offset + Math.Abs(piece.Sweep)) * outline.Radius <= Math.Abs(outline.Sweep) * outline.Radius + tolerance;
    }

    private static bool AllowsFreeClip(CellGridField region, CellGridContour cell, List<CellGridContour> clips,
        CellGridSpecification specification)
    {
        var fieldClip = specification.Clipping;
        var keepoutClip = specification.KeepoutClipping ?? fieldClip;
        if (fieldClip == keepoutClip)
            return fieldClip == CellGridClipping.Free;
        var field = false;
        var keepout = false;
        foreach (var clipped in clips)
        {
            foreach (var piece in clipped.Pieces)
            {
                var midpoint = piece.Midpoint;
                if (cell.Pieces.Any(edge => edge.DistanceTo(midpoint) <= 1e-7))
                    continue;
                var owner = region.IsSketchKeepoutBoundary(midpoint);
                field |= owner is not true;
                keepout |= owner is not false;
            }
        }
        return (!field && keepout || fieldClip == CellGridClipping.Free) && (!keepout || keepoutClip == CellGridClipping.Free);
    }

    private static List<CellGridIndex> Candidates(Layout layout, Bounds2d bounds, double reach, CancellationToken token)
    {
        var j0 = (long)Math.Ceiling((bounds.Min.Y - reach) / layout.PitchY);
        var j1 = (long)Math.Floor((bounds.Max.Y + reach) / layout.PitchY);
        if (j1 - j0 + 1 > 4 * MaximumCandidates)
            throw TooManyCandidates();
        var candidates = new List<CellGridIndex>();
        for (var j = j0; j <= j1; j++)
        {
            token.ThrowIfCancellationRequested();
            var shift = j * layout.ShiftX;
            var i0 = (long)Math.Ceiling((bounds.Min.X - reach - shift) / layout.PitchX);
            var i1 = (long)Math.Floor((bounds.Max.X + reach - shift) / layout.PitchX);
            if (i1 - i0 + 1 > MaximumCandidates - candidates.Count)
                throw TooManyCandidates();
            for (var i = i0; i <= i1; i++)
                candidates.Add(new(i, j));
        }
        return candidates;

        static InvalidOperationException TooManyCandidates() => new("The sketched field reaches more than 100,000 candidate cells.");
    }

    private static void CheckNeighbors(Prepared cell, double web, CancellationToken token)
    {
        var offsets = NeighborOffsets(cell, web, token);
        foreach (var index in offsets)
        {
            token.ThrowIfCancellationRequested();
            var translation = cell.Layout.Center(index);
            var odd = cell.Flip && ((index.I ^ index.J) & 1) != 0;
            CheckNeighbor(cell.Even, odd ? cell.Odd : cell.Even, translation, index, cell.Area, web, token);
            if (cell.Flip)
                CheckNeighbor(cell.Odd, odd ? cell.Even : cell.Odd, translation, index, cell.Area, web, token);
        }
    }

    private static List<CellGridIndex> NeighborOffsets(Prepared cell, double web, CancellationToken token)
    {
        var limit = 2 * cell.Reach + web;
        var layout = cell.Layout;
        var jMax = Math.Floor(limit / layout.PitchY);
        if (jMax > MaximumNeighborRow)
            throw new ArgumentException("The row pitch is too small for the sketched cell's neighbor search.");
        var offsets = new List<CellGridIndex>();
        for (var j = -(long)jMax; j <= (long)jMax; j++)
        {
            token.ThrowIfCancellationRequested();
            var shift = j * layout.ShiftX;
            var height = j * layout.PitchY;
            var half = Math.Sqrt(Math.Max(0, limit * limit - height * height)) * (1 + 1e-12) + 1e-9;
            var i0 = (long)Math.Ceiling((-half - shift) / layout.PitchX);
            var i1 = (long)Math.Floor((half - shift) / layout.PitchX);
            if (i1 - i0 + 1 - (j == 0 ? 1 : 0) > MaximumNeighbors - offsets.Count)
                throw new ArgumentException("The pitch puts more than 2,000 neighboring cells within reach.");
            for (var i = i0; i <= i1; i++)
            {
                if (i == 0 && j == 0)
                    continue;
                offsets.Add(new(i, j));
            }
        }
        return offsets;
    }

    private static void CheckNeighbor(CellGridContour cell, CellGridContour other, Vector2d offset, CellGridIndex index,
        double area, double web, CancellationToken token)
    {
        var shifted = new Bounds2d(other.Bounds.Min.Along(offset, 1), other.Bounds.Max.Along(offset, 1));
        if (!CellGridBoundaryIndex.Overlaps(cell.Bounds, shifted, Math.Max(web, Touch)))
            return;
        var neighbor = Translate(other, offset);
        var boxes = Array.ConvertAll(neighbor.Pieces, piece => piece.GetBounds());
        var distance = Math.BitIncrement(Math.Max(web, Touch));
        foreach (var first in cell.Pieces)
        {
            token.ThrowIfCancellationRequested();
            var bounds = first.GetBounds();
            for (var i = 0; i < neighbor.Pieces.Length && distance > 0; i++)
                if (CellGridBoundaryIndex.Overlaps(bounds, boxes[i], distance))
                    distance = Math.Min(distance, CellGridFreeClip.BoundaryDistance(first, neighbor.Pieces[i]));
            if (distance == 0)
                break;
        }
        if (distance > Touch)
        {
            if (cell.Contains(neighbor.Pieces[0].Start) || neighbor.Contains(cell.Pieces[0].Start))
                throw Overlap(index);
        }
        else
        {
            var shared = CellGridFreeClip.Intersect(neighbor, cell, token);
            if (shared is null)
                throw new ArgumentException($"The pitch gives an unresolved neighbor contact at ({index.I}, {index.J}).");
            if (shared.Sum(MeasureArea) > Graze * area)
                throw Overlap(index);
        }
        if (!(distance >= web - Graze))
            throw new ArgumentException($"The pitch brings neighbor ({index.I}, {index.J}) closer than the specified web of {web:G}.");

        static ArgumentException Overlap(CellGridIndex offset) =>
            new($"The sketch overlaps its neighbor at lattice offset ({offset.I}, {offset.J}). Increase the pitch or adjust the layout.");
    }
}
