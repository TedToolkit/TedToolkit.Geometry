// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts field preparation and nesting in SolidCore's cell_grid.rs, region.rs and exact.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed class CellGridField
{
    private const int MaximumBoundaryPieces = 100_000;
    private const double ClipChord = 1e-4;
    private const double ClearanceChord = 1e-3;
    private const double Graze = 1e-9;
    private enum MeasuredBoundary { Unknown, Field, Keepout }

    private readonly (CellGridContour Outer, List<CellGridContour> Holes)[] _parts;
    private readonly CellGridPiece[] _pieces;
    private readonly bool[] _keepout;
    private readonly CellGridBoundaryIndex _pieceIndex;
    private readonly CellGridMeasuredEdge[] _edges;
    private readonly CellGridBoundaryIndex _edgeIndex;
    private readonly MeasuredBoundary[]? _measuredBoundaries;

    private CellGridField((CellGridContour Outer, List<CellGridContour> Holes)[] parts, CellGridMeasuredEdge[] edges,
        CellGridBoundaryIndex edgeIndex, double pitch, bool flattened, ImmutableArray<string> warnings,
        MeasuredBoundary[]? measuredBoundaries = null)
    {
        HasCurvedChords = flattened;
        Warnings = warnings;
        _parts = parts;
        var pieces = new List<CellGridPiece>();
        var keepout = new List<bool>();
        foreach (var (outer, holes) in _parts)
        {
            Bounds = Bounds is { } bounds ? bounds.Union(outer.Bounds) : outer.Bounds;
            Add(outer, false);
            foreach (var hole in holes)
                Add(hole, true);
        }
        _pieces = pieces.ToArray();
        _keepout = keepout.ToArray();
        _pieceIndex = new(Array.ConvertAll(_pieces, p => p.GetBounds()), pitch);
        _edges = edges;
        _edgeIndex = edgeIndex;
        _measuredBoundaries = measuredBoundaries;

        void Add(CellGridContour loop, bool isHole)
        {
            pieces.AddRange(loop.Pieces);
            for (var i = 0; i < loop.Pieces.Length; i++)
                keepout.Add(isHole);
        }
    }

    internal Bounds2d? Bounds { get; }
    internal bool HasCurvedChords { get; }
    internal ImmutableArray<string> Warnings { get; }
    internal CellGridContour? SingleKeepout => _parts.Length == 1 && _parts[0].Holes.Count == 1 ? _parts[0].Holes[0] : null;

    internal static CellGridField Create(ReadOnlySpan<PlanarProfileLoop> field, CellGridSpecification spec,
        double pitch, CancellationToken cancellationToken, bool distinguishMeasuredKeepouts = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (field.Length > 2000)
            throw new ArgumentException("A cell field supports at most 2000 loops.", nameof(field));
        var turn = -spec.AngleRadians;
        var (sine, cosine) = Math.SinCos(turn);
        var shift = Rotate(new(-spec.Anchor.X, -spec.Anchor.Y));
        var loops = new List<CellGridContour>(field.Length);
        var edges = new List<CellGridMeasuredEdge>();
        var edgeRanges = distinguishMeasuredKeepouts ? new List<(int Start, int Count)>(field.Length) : null;
        var total = 0;
        var flattened = false;
        foreach (var loop in field)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ArgumentNullException.ThrowIfNull(loop);
            if (!loop.IsClosed(1e-4))
                throw new ArgumentException("Every field loop must be nonempty and closed within 0.0001 units.", nameof(field));
            var firstEdge = edges.Count;
            var pieces = new List<CellGridPiece>();
            var loopFlattened = false;
            foreach (var segment in loop.Segments)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ValidateSegment(segment);
                switch (segment)
                {
                    case ProfileLine line:
                        var straight = new CellGridPiece(Move(line.Start), Move(line.End));
                        pieces.Add(straight);
                        edges.Add(new(straight));
                        break;
                    case ProfileArc arc:
                        var circular = CellGridPiece.Arc(Move(arc.Center), arc.Radius, arc.StartAngleRadians + turn, arc.SweepRadians)
                            with { Start = Move(arc.Start), End = Move(arc.End) };
                        pieces.Add(circular);
                        edges.Add(new(circular));
                        break;
                    default:
                        flattened = loopFlattened = true;
                        var points = CellGridFlattening.Flatten(segment, ClipChord);
                        for (var i = 1; i < points.Length; i++)
                            pieces.Add(new(Move(points[i - 1]), Move(points[i])));
                        PlanarProfileSegment moved = segment switch
                        {
                            ProfileConic c => new ProfileConic(Move(c.First), Move(c.Apex), Move(c.Last), c.Weight),
                            ProfileBezier b => new ProfileBezier([.. b.Controls.Select(Move)]),
                            _ => throw new ArgumentException("The field uses an unsupported segment.", nameof(field)),
                        };
                        var chords = CellGridFlattening.Flatten(moved, ClearanceChord);
                        edges.Add(new(chords));
                        break;
                }
                if (pieces.Count > MaximumBoundaryPieces - total)
                    throw new ArgumentException("The field exceeds 100,000 boundary pieces.", nameof(field));
            }
            total += pieces.Count;
            var contour = new CellGridContour(pieces.ToArray(), loopFlattened);
            if (Math.Abs(contour.Area) > CellGridPiece.BoundaryTolerance * CellGridPiece.BoundaryTolerance)
            {
                loops.Add(contour);
                edgeRanges?.Add((firstEdge, edges.Count - firstEdge));
            }
        }
        var boundaryEdges = edges.ToArray();
        var loopBoundaries = flattened && edgeRanges is not null ? new MeasuredBoundary[loops.Count] : null;
        var parts = Nest(loops.ToArray(), loopBoundaries);
        MeasuredBoundary[]? measuredBoundaries = null;
        if (loopBoundaries is not null && edgeRanges is not null)
        {
            measuredBoundaries = new MeasuredBoundary[boundaryEdges.Length];
            for (var i = 0; i < loopBoundaries.Length; i++)
            {
                var (start, count) = edgeRanges[i];
                measuredBoundaries.AsSpan(start, count).Fill(loopBoundaries[i]);
            }
        }
        ImmutableArray<string> warnings = flattened
            ? ["Curves other than lines and arcs are followed with a 0.0001-unit chord tolerance when trimmed."] : [];
        return new(parts, boundaryEdges, new(Array.ConvertAll(boundaryEdges, e => e.Bounds), 2 * pitch),
            pitch, flattened, warnings, measuredBoundaries);

        Point2d Rotate(Point2d p) => new(cosine * p.X - sine * p.Y, sine * p.X + cosine * p.Y);
        Point2d Move(Point2d p)
        {
            var q = Rotate(p);
            return new(q.X + shift.X, q.Y + shift.Y);
        }
    }

    internal CellGridField Snap(CellGridSnapLattice lattice, double pitch, bool fields, bool keepouts, int inset,
        CancellationToken cancellationToken)
    {
        var warnings = Warnings.ToBuilder();
        var parts = new (CellGridContour Outer, List<CellGridContour> Holes)[_parts.Length];
        for (var i = 0; i < parts.Length; i++)
        {
            var (outer, holes) = _parts[i];
            var snappedOuter = Apply(outer, fields, inset);
            var snappedHoles = new List<CellGridContour>(holes.Count);
            foreach (var hole in holes)
                snappedHoles.Add(Apply(hole, keepouts, 0));
            parts[i] = (snappedOuter, snappedHoles);
        }
        return new(parts, _edges, _edgeIndex, pitch, HasCurvedChords, warnings.ToImmutable());

        CellGridContour Apply(CellGridContour loop, bool enabled, int lines)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var result = CellGridBoundarySnap.Apply(loop, lattice, enabled, lines, cancellationToken, out var warning);
            if (warning is not null)
                warnings.Add($"A loop {warning} and was kept as drawn.");
            return result;
        }
    }

    internal CellGridField? InsetConvexOutline(double web, double pitch, CancellationToken cancellationToken)
    {
        const double tolerance = CellGridPiece.BoundaryTolerance;
        var pieces = _parts[0].Outer.Pieces;
        var directions = new Vector2d[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!pieces[i].End.OffsetFrom(pieces[i].Start).TryUnitize(out directions[i]))
                return null;
        }

        var joints = new Point2d[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = CellGridSnapGeometry.Next(i, pieces.Length);
            var u = directions[i];
            var v = directions[next];
            var nu = new Vector2d(-u.Y, u.X);
            var nv = new Vector2d(-v.Y, v.X);
            var corner = pieces[i].End;
            var end = corner.Along(nu, web);
            var start = pieces[next].Start.Along(nv, web);
            if (end.DistanceTo(start) <= tolerance)
            {
                joints[i] = end;
                continue;
            }

            var denominator = 1 + nu.Dot(nv);
            if (!(denominator > 1e-9))
                return null;

            joints[i] = corner.Along(nu + nv, web / denominator);
            if (!joints[i].IsFinite)
                return null;
        }

        var inset = new CellGridPiece[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var start = joints[CellGridSnapGeometry.Previous(i, pieces.Length)];
            var end = joints[i];
            // An exhausted side makes the native inset fall back to keeping only whole cells.
            if (!(end.OffsetFrom(start).Dot(directions[i]) > tolerance))
                return null;
            inset[i] = new(start, end);
        }

        var outer = new CellGridContour(inset);
        return outer.Area > 0 && double.IsFinite(outer.Area)
            ? new([(outer, [])], _edges, _edgeIndex, pitch, HasCurvedChords, Warnings)
            : null;
    }

    internal bool KeepsWeb(CellGridPiece opening, double web, bool outerOnly = false)
    {
        Span<Point2d> intersections = stackalloc Point2d[4];
        foreach (var i in _pieceIndex.Near(CellGridBoundaryIndex.Grow(opening.GetBounds(), web)))
        {
            if (outerOnly && _keepout[i])
                continue;

            var boundary = _pieces[i];
            if (CellGridFreeClip.Intersections(opening, boundary, intersections) != 0 ||
                !(opening.DistanceToDisjointPiece(boundary) >= web - CellGridPiece.BoundaryTolerance))
                return false;
        }
        return true;
    }

    internal bool ContainsOuter(Point2d point) => _parts.Any(part => part.Outer.Contains(point));

    internal bool Contains(Point2d p)
    {
        foreach (var (outer, holes) in _parts)
            if (outer.Contains(p) && !holes.Any(hole => hole.Contains(p)))
                return true;
        return false;
    }

    internal List<(bool IsHole, bool IsLatticeLine)> Hits(CellGridConvex polygon)
    {
        var hits = new List<(bool IsHole, bool IsLatticeLine)>();
        foreach (var i in _pieceIndex.Near(polygon.Bounds))
            if (_pieces[i].Meets(polygon))
                hits.Add((_keepout[i], _pieces[i].IsLatticeLine));
        return hits;
    }

    internal bool Holds(Point2d[] corners) =>
        Hits(new CellGridConvex(corners).Shrink(CellGridPiece.BoundaryTolerance)).Count == 0
        && Contains(CellGridSnapGeometry.Centroid(corners));

    internal CellGridPiece[] NearbyPieces(Bounds2d bounds) =>
        _pieceIndex.Near(bounds).Select(i => _pieces[i]).ToArray();

    internal bool HasSketchBoundary(Bounds2d bounds) =>
        _pieceIndex.Near(CellGridBoundaryIndex.Grow(bounds, CellGridPiece.BoundaryTolerance)).Count > 0;

    internal bool? IsSketchKeepoutBoundary(Point2d point)
    {
        const double reach = 1e-6;
        var nearest = reach;
        bool? keepout = null;
        foreach (var i in _pieceIndex.Near(CellGridBoundaryIndex.Grow(new(point), reach)))
        {
            var distance = _pieces[i].DistanceTo(point);
            if (distance <= reach && (!keepout.HasValue || distance < nearest))
            {
                nearest = distance;
                keepout = _keepout[i];
            }
        }
        return keepout;
    }

    internal bool KeepsSketchMargin(CellGridContour cell, double margin, CancellationToken token)
    {
        var limit = margin - Graze;
        foreach (var i in _pieceIndex.Near(CellGridBoundaryIndex.Grow(cell.Bounds, margin)))
        {
            token.ThrowIfCancellationRequested();
            foreach (var piece in cell.Pieces)
                if (!(CellGridFreeClip.BoundaryDistance(piece, _pieces[i]) > limit))
                    return false;
        }
        return true;
    }

    internal bool ClearsOriginalSketchBoundaries(CellGridContour cell, CellGridSpecification spec, CancellationToken token)
    {
        if (!HasCurvedChords)
            return spec.Margin <= 0 || KeepsSketchMargin(cell, spec.Margin, token);
        var fieldWhole = spec.Clipping == CellGridClipping.Whole;
        var keepoutWhole = (spec.KeepoutClipping ?? spec.Clipping) == CellGridClipping.Whole;
        if (!fieldWhole && !keepoutWhole)
            return true;
        var curvesOnly = spec.Margin == 0;
        var limit = curvesOnly ? 0 : spec.Margin - Graze;
        var search = CellGridBoundaryIndex.Grow(cell.Bounds, Math.Max(0, limit) + 4 * ClearanceChord);
        foreach (var i in _edgeIndex.Near(search))
        {
            token.ThrowIfCancellationRequested();
            var edge = _edges[i];
            var boundary = _measuredBoundaries?[i] ?? MeasuredBoundary.Unknown;
            var usesWhole = boundary switch
            {
                MeasuredBoundary.Field => fieldWhole,
                MeasuredBoundary.Keepout => keepoutWhole,
                _ => fieldWhole || keepoutWhole,
            };
            if (!usesWhole || curvesOnly && !edge.IsCurve)
                continue;
            foreach (var piece in cell.Pieces)
                if (edge.WithinPiece(piece, limit, token))
                    return false;
        }
        return true;
    }

    internal bool HasClearanceContact(double? radius, Point2d center, CellGridConvex polygon, CellGridConvex inner, double margin)
    {
        var bounds = radius is { } r ? new Bounds2d(center.X - r, center.Y - r, center.X + r, center.Y + r) : polygon.Bounds;
        foreach (var i in _edgeIndex.Near(CellGridBoundaryIndex.Grow(bounds, margin + 4 * ClearanceChord)))
        {
            var edge = _edges[i];
            if (radius is { } circle)
            {
                var shrunk = Math.Max(0, circle - CellGridPiece.BoundaryTolerance);
                var limit = margin > 0 ? Math.Max(shrunk, circle + margin - Graze) : shrunk;
                if (edge.WithinPoint(center, limit))
                    return true;
            }
            else if (edge.WithinPolygon(inner, 0) || margin > 0 && edge.WithinPolygon(polygon, margin - Graze))
                return true;
        }
        return false;
    }

    internal static void ValidateSegment(PlanarProfileSegment segment)
    {
        var valid = segment switch
        {
            ProfileLine line => ValidPoint(line.Start) && ValidPoint(line.End) && line.Start != line.End,
            ProfileArc arc => ValidPoint(arc.Center) && arc.Radius is >= 1e-12 and <= 1e9 &&
                Math.Abs(arc.StartAngleRadians) <= 1e6 && Math.Abs(arc.SweepRadians) is >= 1e-12 and <= Math.Tau + 1e-12,
            ProfileConic conic => conic.Weight is >= 1e-12 and <= 1e12 &&
                ValidControls([conic.First, conic.Apex, conic.Last]),
            ProfileBezier bezier => ValidControls(bezier.Controls.AsSpan()),
            _ => false,
        };
        if (!valid)
            throw new ArgumentException("A cell field segment is collapsed or outside its admitted numeric range.");

        static bool ValidPoint(Point2d p) => Math.Abs(p.X) <= 1e9 && Math.Abs(p.Y) <= 1e9;

        static bool ValidControls(ReadOnlySpan<Point2d> points)
        {
            var distinct = false;
            foreach (var p in points)
            {
                if (!ValidPoint(p))
                    return false;
                distinct |= p != points[0];
            }
            return distinct;
        }
    }

    private static (CellGridContour Outer, List<CellGridContour> Holes)[] Nest(CellGridContour[] loops,
        Span<MeasuredBoundary> measuredBoundaries)
    {
        var containers = new List<int>[loops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            var list = containers[i] = [];
            var probe = loops[i].InteriorProbe();
            var area = Math.Abs(loops[i].Area);
            for (var j = 0; j < loops.Length; j++)
                if (j != i && Math.Abs(loops[j].Area) > area && loops[j].Contains(probe))
                    list.Add(j);
        }
        var parts = new SortedDictionary<int, (CellGridContour Outer, List<CellGridContour> Holes)>();
        for (var i = 0; i < loops.Length; i++)
        {
            var isField = (containers[i].Count & 1) == 0;
            if (!measuredBoundaries.IsEmpty)
                measuredBoundaries[i] = isField ? MeasuredBoundary.Field : MeasuredBoundary.Keepout;
            if (isField)
                parts.Add(i, (loops[i].Oriented(true), []));
        }
        for (var i = 0; i < loops.Length; i++)
        {
            if ((containers[i].Count & 1) == 0)
                continue;
            var owner = -1;
            foreach (var j in containers[i])
                if (parts.ContainsKey(j) && (owner < 0 || Math.Abs(loops[j].Area) < Math.Abs(loops[owner].Area)))
                    owner = j;
            if (owner >= 0)
                parts[owner].Holes.Add(loops[i].Oriented(false));
        }
        return [.. parts.Values];
    }

    private sealed class CellGridMeasuredEdge
    {
        private readonly CellGridPiece _piece;
        private readonly Point2d[]? _chords;

        internal CellGridMeasuredEdge(CellGridPiece piece)
        {
            _piece = piece;
            Bounds = piece.GetBounds();
        }

        internal CellGridMeasuredEdge(Point2d[] chords)
        {
            _chords = chords;
            var bounds = new Bounds2d(chords[0]);
            foreach (var point in chords.AsSpan(1))
                bounds = bounds.Include(point);
            Bounds = CellGridBoundaryIndex.Grow(bounds, 2 * ClearanceChord);
        }

        internal Bounds2d Bounds { get; }

        internal bool IsCurve => _chords is not null;

        internal bool WithinPiece(CellGridPiece piece, double limit, CancellationToken token)
        {
            if (_chords is null)
                return !(CellGridFreeClip.BoundaryDistance(piece, _piece) > limit);
            // Each original curve and its measured chords are within ClearanceChord of each other.
            // Debit that enclosure before concluding that the complete cell is clear of the curve.
            for (var i = 1; i < _chords.Length; i++)
            {
                if ((i & 127) == 0)
                    token.ThrowIfCancellationRequested();
                if (!(piece.DistanceToSegment(_chords[i - 1], _chords[i]) - ClearanceChord > limit))
                    return true;
            }
            return false;
        }

        internal bool WithinPoint(Point2d point, double limit)
        {
            if (_chords is null)
                return !(_piece.DistanceTo(point) > limit);
            for (var i = 1; i < _chords.Length; i++)
                if (!(CellGridPiece.ToSegment(point, _chords[i - 1], _chords[i]) - ClearanceChord > limit))
                    return true;
            return false;
        }

        internal bool WithinPolygon(CellGridConvex polygon, double limit)
        {
            if (polygon.Contains(_chords is null ? _piece.Start : _chords[0]))
                return true;
            var points = polygon.Vertices;
            for (var k = 0; k < points.Length; k++)
            {
                var a = points[k];
                var b = points[(k + 1) % points.Length];
                if (_chords is null)
                {
                    if (!(_piece.DistanceToSegment(a, b) > limit))
                        return true;
                    continue;
                }
                for (var i = 1; i < _chords.Length; i++)
                    if (!(new CellGridPiece(_chords[i - 1], _chords[i]).DistanceToSegment(a, b) - ClearanceChord > limit))
                        return true;
            }
            return false;
        }
    }
}

internal sealed class CellGridContour
{
    internal CellGridContour(CellGridPiece[] pieces, bool flattened = false)
    {
        Pieces = pieces;
        HasCurvedChords = flattened;
        for (var i = 0; i < pieces.Length; i++)
        {
            var start = pieces[(i + pieces.Length - 1) % pieces.Length].End;
            if (start != pieces[i].Start && start.DistanceTo(pieces[i].Start) <= CellGridPiece.BoundaryTolerance)
                pieces[i] = pieces[i] with { Start = start };
        }
        Bounds = pieces[0].GetBounds();
        var origin = pieces[0].Start;
        foreach (var piece in pieces)
        {
            Bounds = Bounds.Union(piece.GetBounds());
            Area += piece.AreaTerm(origin);
        }
    }

    internal CellGridPiece[] Pieces { get; }
    internal bool HasCurvedChords { get; }
    internal Bounds2d Bounds { get; }
    internal double Area { get; }

    internal bool Contains(Point2d p)
    {
        if (!CellGridBoundaryIndex.Overlaps(Bounds, new Bounds2d(p)))
            return false;
        var odd = false;
        foreach (var piece in Pieces)
            odd ^= piece.RayParity(p);
        return odd;
    }

    internal CellGridContour Oriented(bool counterclockwise) =>
        (Area > 0) == counterclockwise ? this : new([.. Pieces.Reverse().Select(piece => piece.Reverse())], HasCurvedChords);

    internal Point2d InteriorProbe()
    {
        var first = Oriented(true).Pieces[0];
        var midpoint = first.Midpoint;
        var direction = first.DirectionAt(midpoint);
        return midpoint.Along(new(-direction.Y, direction.X), 1e-4);
    }
}

internal sealed class CellGridBoundaryIndex
{
    private readonly Bounds2d[] _boxes;
    private readonly List<int>?[] _bands;
    private readonly double _low;
    private readonly double _height = 1;

    internal CellGridBoundaryIndex(Bounds2d[] boxes, double pitch)
    {
        _boxes = boxes;
        if (boxes.Length == 0)
        {
            _bands = [null];
            return;
        }
        _low = boxes.Min(b => b.Min.Y);
        var span = boxes.Max(b => b.Max.Y) - _low;
        var count = Math.Min((int)Math.Clamp(Math.Ceiling(span / pitch), 1, 4096), Math.Max(1, 4_000_000 / boxes.Length));
        _height = span > 0 ? span / count : 1;
        _bands = new List<int>[count];
        for (var i = 0; i < boxes.Length; i++)
            for (var row = Band(boxes[i].Min.Y); row <= Band(boxes[i].Max.Y); row++)
                (_bands[row] ??= []).Add(i);
    }

    internal SortedSet<int> Near(Bounds2d bounds)
    {
        var found = new SortedSet<int>();
        for (var row = Band(bounds.Min.Y); row <= Band(bounds.Max.Y); row++)
            if (_bands[row] is { } entries)
                foreach (var i in entries)
                    if (Overlaps(bounds, _boxes[i]))
                        found.Add(i);
        return found;
    }

    internal static Bounds2d Grow(Bounds2d bounds, double amount) => new(
        bounds.Min.X - amount, bounds.Min.Y - amount, bounds.Max.X + amount, bounds.Max.Y + amount);

    internal static bool Overlaps(Bounds2d a, Bounds2d b, double tolerance = 0) =>
        a.Min.X <= b.Max.X + tolerance && b.Min.X <= a.Max.X + tolerance &&
        a.Min.Y <= b.Max.Y + tolerance && b.Min.Y <= a.Max.Y + tolerance;

    private int Band(double y) => (int)Math.Clamp(Math.Floor((y - _low) / _height), 0, _bands.Length - 1);
}
