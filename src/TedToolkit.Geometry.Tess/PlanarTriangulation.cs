// Adapts the constraint recovery and even-odd region fill in SolidCore's solidcore-tess/src/mesher/cdt.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal sealed class PlanarTriangulation(List<Point2d> points)
{
    private readonly PlanarPredicates _predicates = new(points);
    private readonly List<ChartTriangle> _triangles = [];
    private readonly Dictionary<Side, Incidence> _sides = [];
    private readonly Dictionary<Side, int> _constraints = [];
    private Dictionary<Side, int>? _repeatedAuthoredSides;
    private HashSet<Point2d>? _locations;

    internal static ChartTriangle[]? Triangulate(List<Point2d> points, int[][] loops)
    {
        var mesh = Create(points, loops);
        return mesh is not null && mesh.Interior() is { } interior ? interior.Select(mesh.GetTriangle).ToArray() : null;
    }

    internal static ChartTriangle[]? TriangulateOmittingCrossingSides(List<Point2d> points, int boundaryCount)
    {
        if (boundaryCount < 3 || boundaryCount > points.Count || points.Any(p => !p.IsFinite))
            return null;
        var mesh = new PlanarTriangulation(points);
        if (!mesh.BuildHull())
            return null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        var omitted = false;
        for (var a = 0; a < boundaryCount; a++)
        {
            var b = (a + 1) % boundaryCount;
            var boundary = Side.Of(a, b);
            if (mesh._constraints.Keys.Any(side => mesh.Crosses(boundary, side)))
            {
                omitted = true;
                continue;
            }
            if (!mesh.Constrain(a, b))
                return null;
        }
        if (!omitted)
            return null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        return mesh.FirstReachedInterior();
    }

    private ChartTriangle[] FirstReachedInterior()
    {
        // An omitted crossing side can leave an open constraint chain. Native lenient region
        // classification keeps the parity first reached from the hull in that case.
        var visited = new bool[_triangles.Count];
        var pending = new Stack<(int Triangle, sbyte Parity)>();
        foreach (var (side, use) in _sides)
            if (use.Second < 0)
                pending.Push((use.First, Across(side, -1)));
        var inside = new List<ChartTriangle>();
        while (pending.TryPop(out var step))
        {
            var (index, parity) = step;
            if (visited[index])
                continue;
            visited[index] = true;
            var triangle = _triangles[index];
            if (parity > 0)
                inside.Add(triangle);
            for (var i = 0; i < 3; i++)
            {
                var side = triangle.GetSide(i);
                var next = _sides[side].Other(index);
                if (next >= 0 && !visited[next])
                    pending.Push((next, Across(side, parity)));
            }
        }
        return [.. inside];
    }

    internal static ChartTriangle[]? TriangulateBand(IReadOnlyList<Point2d> chart, int[][] loops,
        List<(int A, int B)> stairs, Vector2d scale)
    {
        var points = new List<Point2d>();
        var original = new List<int>();
        var slots = new Dictionary<Point2d, int>();
        var constraints = new List<(int A, int B)>();
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
                constraints.Add((Add(loop[i]), Add(loop[(i + 1) % loop.Length])));
        var authoredCount = constraints.Count;
        foreach (var (a, b) in stairs)
            constraints.Add((Add(a), Add(b)));
        if (points.Count < 3 || points.Any(p => !p.IsFinite))
            return null;

        var mesh = new PlanarTriangulation(points);
        if (!mesh.BuildHull())
            return null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        for (var i = 0; i < constraints.Count; i++)
        {
            var (a, b) = constraints[i];
            if (a != b && !mesh.Constrain(a, b, authored: i < authoredCount))
                return null;
        }
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        return mesh.Interior()?.Select(index =>
        {
            var (a, b, c) = mesh.GetTriangle(index);
            return new ChartTriangle(original[a], original[b], original[c]);
        }).ToArray();

        int Add(int index)
        {
            var uv = chart[index];
            var p = new Point2d(uv.X * scale.X, uv.Y * scale.Y);
            if (slots.TryGetValue(p, out var slot))
                return slot;
            slot = points.Count;
            slots.Add(p, slot);
            points.Add(p);
            original.Add(index);
            return slot;
        }
    }

    internal static PlanarTriangulation? Create(List<Point2d> points, int[][] loops)
    {
        if (points.Count < 3 || points.Any(p => !double.IsFinite(p.X) || !double.IsFinite(p.Y)))
            return null;

        var mesh = new PlanarTriangulation(points);
        if (!mesh.BuildHull())
            return null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
                if (!mesh.Constrain(loop[i], loop[(i + 1) % loop.Length]))
                    return null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        return mesh;
    }

    internal static ChartTriangle[]? TriangulateClipped(List<Point2d> points, IReadOnlyList<Side> boundaries,
        Func<Point2d, bool> contains)
    {
        if (points.Count < 3)
            return [];
        var mesh = new PlanarTriangulation(points);
        if (!mesh.BuildHull())
            return mesh._triangles.Count == 0 ? [] : null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        foreach (var side in boundaries)
            if (!mesh.Constrain(side.A, side.B, authored: false))
                return null;
        mesh.Legalize(new Queue<Side>(mesh._sides.Keys));
        return mesh.ClippedInterior(contains);
    }

    private ChartTriangle[] ClippedInterior(Func<Point2d, bool> contains)
    {
        // Crossing an unconstrained side keeps the same classification in every region.
        var visited = new bool[_triangles.Count];
        var pending = new Queue<int>();
        var inside = new List<ChartTriangle>();
        for (var seed = 0; seed < visited.Length; seed++)
        {
            if (visited[seed])
                continue;
            var face = _triangles[seed];
            var a = points[face.A];
            var b = points[face.B];
            var c = points[face.C];
            var keep = contains(new(a.X / 3 + b.X / 3 + c.X / 3, a.Y / 3 + b.Y / 3 + c.Y / 3));
            visited[seed] = true;
            pending.Enqueue(seed);
            while (pending.TryDequeue(out var index))
            {
                var triangle = _triangles[index];
                if (keep)
                    inside.Add(triangle);
                for (var i = 0; i < 3; i++)
                {
                    var next = AcrossInterior(triangle.GetSide(i), index);
                    if (next < 0 || visited[next])
                        continue;
                    visited[next] = true;
                    pending.Enqueue(next);
                }
            }
        }
        return [.. inside];
    }

    internal ChartTriangle GetTriangle(int index) => _triangles[index];

    internal bool IsConstraint(Side side) => _constraints.ContainsKey(side);

    internal int AcrossInterior(Side side, int triangle) => IsConstraint(side) ? -1 : _sides[side].Other(triangle);

    internal bool Insert(Point2d location, int hint)
    {
        if (!TryAddPoint(location))
            return false;
        var vertex = points.Count;
        points.Add(location);
        var located = Walk(vertex, hint, _triangles.Count);
        if (!located.IsInside)
            foreach (var candidate in Interior() ?? [])
                if (Contains(_triangles[candidate], vertex, out var boundary, out _))
                {
                    located = new(candidate, boundary);
                    break;
                }
        if (!located.IsInside || located.Side is { } side && AcrossInterior(side, located.Triangle) < 0)
        {
            DiscardPoint();
            _locations!.Remove(location);
            return false;
        }
        var insertion = InsertAt(vertex, located);
        Legalize(new(insertion.OppositeSides));
        return true;
    }

    internal ChartLocation LocateForShaping(Point2d point, int hint)
    {
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y))
            return new(-1, null);
        var index = points.Count;
        points.Add(point);
        var location = Walk(index, hint, 4096);
        DiscardPoint();
        return location;
    }

    internal Insertion? InsertForShaping(Point2d point, ChartLocation location)
    {
        if (!TryAddPoint(point))
            return null;
        var vertex = points.Count;
        points.Add(point);
        return InsertAt(vertex, location);
    }

    internal Insertion? SplitCapRing(Point2d point, Side side, int inside, int apex)
    {
        if (!_constraints.TryGetValue(side, out var direction) || !_sides.TryGetValue(side, out var uses) ||
            uses.Second < 0 || (uses.First != inside && uses.Second != inside) || !TryAddPoint(point))
            return null;
        var vertex = points.Count;
        points.Add(point);
        var insideCorner = _triangles[inside].Opposite(side);
        var outsideCorner = _triangles[uses.Other(inside)].Opposite(side);
        if (!KeepsWinding(insideCorner) || !KeepsWinding(outsideCorner) || !KeepsWinding(apex))
        {
            DiscardPoint();
            _locations!.Remove(point);
            return null;
        }

        var addedInside = _triangles.Count + (uses.First == inside ? 0 : 1);
        _ = InsertAt(vertex, new(inside, side));
        _constraints.Remove(side);
        var first = Side.Of(side.A, vertex);
        var second = Side.Of(side.B, vertex);
        _constraints.Add(first, direction);
        _constraints.Add(second, ((direction & 1) << 1) | ((direction & 2) >> 1));
        if (_repeatedAuthoredSides is { } repeated && repeated.Remove(side, out var count))
        {
            repeated.Add(first, count);
            repeated.Add(second, count);
        }
        return new([inside, addedInside], [Side.Of(side.A, insideCorner), Side.Of(side.B, insideCorner)]);

        bool KeepsWinding(int opposite)
        {
            var sign = _predicates.Orientation(side.A, side.B, opposite);
            return sign != 0 && _predicates.Orientation(side.A, vertex, opposite) == sign &&
                _predicates.Orientation(vertex, side.B, opposite) == sign;
        }
    }

    private bool TryAddPoint(Point2d point)
    {
        _locations ??= new(points);
        return double.IsFinite(point.X) && double.IsFinite(point.Y) && _locations.Add(point);
    }

    private void DiscardPoint()
    {
        points.RemoveAt(points.Count - 1);
        _predicates.DiscardLastPoint();
    }

    private Insertion InsertAt(int vertex, ChartLocation location)
    {
        var triangle = location.Triangle;
        var firstNew = _triangles.Count;
        if (location.Side is not { } side)
        {
            var face = _triangles[triangle];
            RemoveSides(triangle);
            Set(triangle, new(face.A, face.B, vertex));
            Add(new(face.B, face.C, vertex));
            Add(new(face.C, face.A, vertex));
            return new([triangle, firstNew, firstNew + 1], [face.GetSide(0), face.GetSide(1), face.GetSide(2)]);
        }

        var uses = _sides[side];
        var a = _triangles[uses.First].Opposite(side);
        var b = _triangles[uses.Second].Opposite(side);
        RemoveSides(uses.First);
        RemoveSides(uses.Second);
        Set(uses.First, Counterclockwise(Side.Of(side.A, vertex), a));
        Add(Counterclockwise(Side.Of(side.B, vertex), a));
        Set(uses.Second, Counterclockwise(Side.Of(side.A, vertex), b));
        Add(Counterclockwise(Side.Of(side.B, vertex), b));
        return new([uses.First, firstNew, uses.Second, firstNew + 1],
            [Side.Of(side.A, a), Side.Of(side.B, a), Side.Of(side.A, b), Side.Of(side.B, b)]);
    }

    private ChartLocation Walk(int vertex, int hint, int maximumSteps)
    {
        // Constraints keep the walk in the region that requested the point.
        var index = hint;
        for (var step = 0; step < maximumSteps; step++)
        {
            if (Contains(_triangles[index], vertex, out var onSide, out var exit))
                return new(index, onSide);
            var next = AcrossInterior(exit, index);
            if (next < 0)
                return new(index, exit, IsBeyond: true);
            index = next;
        }
        return new(-1, null);
    }

    private bool Contains(ChartTriangle face, int vertex, out Side? boundary, out Side exit)
    {
        boundary = null;
        exit = default;
        var a = face.C;
        for (var i = 0; i < 3; i++)
        {
            var b = face.GetVertex(i);
            var orientation = _predicates.Orientation(a, b, vertex);
            if (orientation < 0)
            {
                exit = Side.Of(a, b);
                return false;
            }
            if (orientation == 0)
                boundary = Side.Of(a, b);
            a = b;
        }
        return true;
    }

    private bool BuildHull()
    {
        // Lexicographic insertion grows the convex hull. The visible chain is incident to
        // the last inserted point, so the walk only visits edges that leave the hull.
        var order = Enumerable.Range(0, points.Count).OrderBy(i => points[i].X).ThenBy(i => points[i].Y).ToArray();
        var apex = 2;
        var orientation = _predicates.Orientation(order[0], order[1], order[apex]);
        while (orientation == 0 && ++apex < order.Length)
            orientation = _predicates.Orientation(order[0], order[1], order[apex]);
        if (orientation == 0)
            return false;

        var previous = new int[points.Count];
        var next = new int[points.Count];
        var last = order[apex];
        var lower = orientation > 0 ? order[0] : order[apex - 1];
        var upper = orientation > 0 ? order[apex - 1] : order[0];
        Link(last, lower);
        Link(upper, last);
        for (var i = 1; i < apex; i++)
        {
            var from = orientation > 0 ? order[i - 1] : order[i];
            var to = orientation > 0 ? order[i] : order[i - 1];
            Link(from, to);
            Add(new(from, to, last));
        }

        for (var i = apex + 1; i < order.Length; i++)
        {
            var point = order[i];
            var start = last;
            var end = last;
            while (_predicates.Orientation(previous[start], start, point) < 0)
                start = previous[start];
            while (_predicates.Orientation(end, next[end], point) < 0)
                end = next[end];
            if (start == end)
                return false;
            for (var current = start; current != end; current = next[current])
                Add(new(next[current], current, point));
            Link(start, point);
            Link(point, end);
            last = point;
        }
        return true;

        void Link(int a, int b)
        {
            next[a] = b;
            previous[b] = a;
        }
    }

    private bool Constrain(int from, int to, bool authored = true)
    {
        if (from == to)
            return false;
        var boundary = Side.Of(from, to);
        if (!_sides.ContainsKey(boundary) && !Recover(boundary))
            return false;
        // A slit is traversed in both directions and bounds the region on neither side.
        var priorDirections = _constraints.GetValueOrDefault(boundary);
        _constraints[boundary] = priorDirections | (from == boundary.A ? 1 : 2);
        // Authored constraints are inserted before band stairs. The first use is implicit in the
        // direction mask, so only repeated chart sides need a second record.
        if (authored && priorDirections != 0)
        {
            var repeated = _repeatedAuthoredSides ??= [];
            repeated[boundary] = repeated.GetValueOrDefault(boundary, 1) + 1;
        }
        return true;
    }

    private bool Recover(Side boundary)
    {
        // Connecting through an existing intermediate vertex would split a shared sample span.
        for (var i = 0; i < points.Count; i++)
            if (i != boundary.A && i != boundary.B && WithinBounds(boundary, points[i]) &&
                _predicates.Orientation(boundary.A, boundary.B, i) == 0)
                return false;

        var crossed = new Queue<Side>(_sides.Keys.Where(side => Crosses(boundary, side)));
        if (crossed.Count == 0 || crossed.Any(side => _constraints.ContainsKey(side)))
            return false;

        // Rotate the free diagonals out of the constraint corridor. A concave quadrilateral
        // waits until a neighboring flip makes its diagonal flippable.
        var stalled = 0;
        var limit = (long)(_sides.Count + 1) * (_sides.Count + 1);
        while (crossed.TryDequeue(out var side))
        {
            if (limit-- == 0)
                return false;
            if (!_sides.TryGetValue(side, out var uses) || !TryDiagonal(side, uses, out var diagonal))
            {
                crossed.Enqueue(side);
                if (++stalled >= crossed.Count)
                    return false;
                continue;
            }

            stalled = 0;
            Flip(side, uses, diagonal);
            if (Crosses(boundary, diagonal))
                crossed.Enqueue(diagonal);
        }
        return _sides.ContainsKey(boundary);
    }

    private bool Crosses(Side first, Side second)
    {
        if (first.A == second.A || first.A == second.B || first.B == second.A || first.B == second.B)
            return false;
        return _predicates.Orientation(first.A, first.B, second.A) *
                _predicates.Orientation(first.A, first.B, second.B) < 0 &&
            _predicates.Orientation(second.A, second.B, first.A) *
                _predicates.Orientation(second.A, second.B, first.B) < 0;
    }

    private bool WithinBounds(Side side, Point2d point)
    {
        var a = points[side.A];
        var b = points[side.B];
        return Math.Min(a.X, b.X) <= point.X && point.X <= Math.Max(a.X, b.X) &&
            Math.Min(a.Y, b.Y) <= point.Y && point.Y <= Math.Max(a.Y, b.Y);
    }

    private void Legalize(Queue<Side> pending)
    {
        while (pending.TryDequeue(out var side))
        {
            if (_constraints.ContainsKey(side) || !_sides.TryGetValue(side, out var uses) ||
                !TryDiagonal(side, uses, out var diagonal))
                continue;
            var triangle = _triangles[uses.First];
            var opposite = _triangles[uses.Second].Opposite(side);
            if (_predicates.InCircle(triangle.A, triangle.B, triangle.C, opposite) <= 0)
                continue;

            Flip(side, uses, diagonal);
            for (var i = 0; i < 3; i++)
            {
                pending.Enqueue(_triangles[uses.First].GetSide(i));
                pending.Enqueue(_triangles[uses.Second].GetSide(i));
            }
        }
    }

    private bool TryDiagonal(Side side, Incidence uses, out Side diagonal)
    {
        diagonal = default;
        if (uses.Second < 0)
            return false;
        var a = _triangles[uses.First].Opposite(side);
        var b = _triangles[uses.Second].Opposite(side);
        diagonal = Side.Of(a, b);
        return _predicates.Orientation(a, b, side.A) * _predicates.Orientation(a, b, side.B) < 0;
    }

    internal bool TryFlipInSpace(Side side, IReadOnlyList<Point3d> positions, out (int First, int Second) changed)
    {
        changed = default;
        if (IsConstraint(side) || !_sides.TryGetValue(side, out var uses) || !TryDiagonal(side, uses, out var diagonal))
            return false;
        var a = positions[side.A];
        var b = positions[side.B];
        var c = positions[diagonal.A];
        var d = positions[diagonal.B];
        if (a == b || a == c || a == d || b == c || b == d || c == d || _sides.ContainsKey(diagonal))
            return false;
        var oppositeAngles = TriangleShapeGeometry.Angle(c, a, b) + TriangleShapeGeometry.Angle(d, a, b);
        if (oppositeAngles <= Math.PI * (1 + 1e-12))
            return false;
        Flip(side, uses, diagonal);
        changed = (uses.First, uses.Second);
        return true;
    }

    private void Flip(Side side, Incidence uses, Side diagonal)
    {
        RemoveSides(uses.First);
        RemoveSides(uses.Second);
        Set(uses.First, Counterclockwise(diagonal, side.A));
        Set(uses.Second, Counterclockwise(diagonal, side.B));
    }

    private ChartTriangle Counterclockwise(Side side, int other) =>
        _predicates.Orientation(side.A, side.B, other) > 0 ? new(side.A, side.B, other) : new(side.B, side.A, other);

    private void Add(ChartTriangle triangle)
    {
        var index = _triangles.Count;
        _triangles.Add(default);
        Set(index, triangle);
    }

    private void Set(int index, ChartTriangle triangle)
    {
        _triangles[index] = triangle;
        for (var i = 0; i < 3; i++)
        {
            var side = triangle.GetSide(i);
            _sides[side] = _sides.TryGetValue(side, out var use) ? new(use.First, index) : new(index, -1);
        }
    }

    private void RemoveSides(int index)
    {
        var triangle = _triangles[index];
        for (var i = 0; i < 3; i++)
        {
            var side = triangle.GetSide(i);
            var use = _sides[side];
            var other = use.Other(index);
            if (other < 0)
                _sides.Remove(side);
            else
                _sides[side] = new(other, -1);
        }
    }

    internal int[]? Interior()
    {
        // Start from the unbounded face and flip parity only across boundary constraints.
        const sbyte exterior = -1;
        var parity = new sbyte[_triangles.Count];
        var pending = new Queue<int>();
        foreach (var (side, use) in _sides)
            if (use.Second < 0 && !Visit(use.First, Across(side, exterior)))
                return null;

        var inside = new List<int>();
        while (pending.TryDequeue(out var index))
        {
            var triangle = _triangles[index];
            if (parity[index] > 0)
                inside.Add(index);
            for (var i = 0; i < 3; i++)
            {
                var side = triangle.GetSide(i);
                var next = _sides[side].Other(index);
                if (next >= 0 && !Visit(next, Across(side, parity[index])))
                    return null;
            }
        }
        // SolidCore's closed_boundary counts every authored run of a side. The direction mask
        // controls parity but cannot distinguish a slit from additional uses in either direction.
        if (_repeatedAuthoredSides is { } repeated)
            foreach (var (side, expected) in repeated)
            {
                var use = _sides[side];
                var retained = (parity[use.First] > 0 ? 1 : 0) + (use.Second >= 0 && parity[use.Second] > 0 ? 1 : 0);
                if (retained != expected)
                    return null;
            }
        return inside.Count == 0 ? null : [.. inside];

        bool Visit(int index, sbyte value)
        {
            if (parity[index] != 0)
                return parity[index] == value;
            parity[index] = value;
            pending.Enqueue(index);
            return true;
        }
    }

    private sbyte Across(Side side, sbyte parity) =>
        _constraints.TryGetValue(side, out var direction) && direction != 3 ? (sbyte)-parity : parity;

    internal readonly record struct ChartTriangle(int A, int B, int C)
    {
        internal int GetVertex(int index) => index switch { 0 => A, 1 => B, _ => C };

        internal int Opposite(Side side) => A != side.A && A != side.B ? A : B != side.A && B != side.B ? B : C;

        internal Side GetSide(int index) => index switch
        {
            0 => Side.Of(A, B),
            1 => Side.Of(B, C),
            _ => Side.Of(C, A),
        };
    }

    internal readonly record struct ChartLocation(int Triangle, Side? Side, bool IsBeyond = false)
    {
        internal bool IsInside => Triangle >= 0 && !IsBeyond;
    }

    internal readonly record struct Insertion(int[] ChangedTriangles, Side[] OppositeSides);

    internal readonly record struct Side(int A, int B)
    {
        internal static Side Of(int a, int b) => a < b ? new(a, b) : new(b, a);
    }

    private readonly record struct Incidence(int First, int Second)
    {
        internal int Other(int index) => First == index ? Second : First;
    }
}
