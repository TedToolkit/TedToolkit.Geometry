namespace TedToolkit.Geometry;

internal readonly record struct PlanarSegment(Point2d Start, Point2d End)
{
    internal Vector2d Direction => Offset(End, Start);
    internal Point2d At(double parameter) => Start.Along(Direction, parameter);
    internal double Length => LengthOf(Direction);

    internal static Vector2d Offset(Point2d a, Point2d b) => new(a.X - b.X, a.Y - b.Y);
    internal static double Cross(Vector2d a, Vector2d b) => a.X * b.Y - a.Y * b.X;
    internal static double Dot(Vector2d a, Vector2d b) => a.X * b.X + a.Y * b.Y;
    internal static double LengthOf(Vector2d value) => double.Hypot(value.X, value.Y);

    internal void AddCrossings(PlanarSegment other, double tolerance, List<double> parameters)
    {
        var a = Direction;
        var b = other.Direction;
        var length = LengthOf(a);
        var otherLength = LengthOf(b);
        if (length <= tolerance || otherLength <= tolerance)
            return;
        var first = new Vector2d(a.X / length, a.Y / length);
        var second = new Vector2d(b.X / otherLength, b.Y / otherLength);
        var from = Offset(other.Start, Start);
        var determinant = Cross(first, second);
        if (Math.Abs(determinant) > 32 * (double.BitIncrement(1d) - 1))
        {
            var firstDistance = Cross(from, second) / determinant;
            var secondDistance = Cross(from, first) / determinant;
            if (firstDistance >= -tolerance && firstDistance <= length + tolerance &&
                secondDistance >= -tolerance && secondDistance <= otherLength + tolerance)
                parameters.Add(Math.Clamp(firstDistance / length, 0, 1));
        }
        else if (Math.Abs(Cross(first, from)) <= tolerance)
        {
            var start = Dot(first, from);
            var end = Dot(first, Offset(other.End, Start));
            if (Math.Min(start, end) <= length + tolerance && Math.Max(start, end) >= -tolerance)
            {
                parameters.Add(Math.Clamp(start / length, 0, 1));
                parameters.Add(Math.Clamp(end / length, 0, 1));
            }
        }
    }

    internal bool Contains(Point2d point, double tolerance)
    {
        var d = Direction;
        var length = LengthOf(d);
        var offset = Offset(point, Start);
        if (length == 0)
            return LengthOf(offset) <= tolerance;
        var unit = new Vector2d(d.X / length, d.Y / length);
        var along = Dot(unit, offset);
        return along >= -tolerance && along <= length + tolerance && Math.Abs(Cross(unit, offset)) <= tolerance;
    }
}

internal sealed class PlanarArrangement
{
    internal sealed record Cell(Point2d[][] Loops, Point2d Interior);

    private readonly double _epsilon;
    private readonly Point2d[][] _boundary;
    private readonly PlanarSegment[] _segments;

    internal PlanarArrangement(Point2d[][] boundary, IReadOnlyList<PlanarSegment> cuts, double epsilon)
    {
        _boundary = boundary;
        _epsilon = epsilon;
        _segments = [.. Segments(boundary), .. cuts];
    }

    internal static IEnumerable<PlanarSegment> Segments(IEnumerable<Point2d[]> loops)
    {
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
                yield return new(loop[i], loop[(i + 1) % loop.Length]);
    }

    internal static bool Contains(Point2d point, Point2d[][] loops, double tolerance, bool includeBoundary)
    {
        if (Segments(loops).Any(segment => segment.Contains(point, tolerance)))
            return includeBoundary;
        return Inside(point, loops[0]) && !loops.Skip(1).Any(hole => Inside(point, hole));
    }

    internal static ParameterInterval[] Clip(PlanarSegment trace, Point2d[][] loops, double epsilon)
    {
        var parameters = new List<double> { 0, 1 };
        foreach (var boundary in Segments(loops))
            trace.AddCrossings(boundary, epsilon, parameters);
        parameters.Sort();
        var intervals = new List<ParameterInterval>();
        for (var i = 1; i < parameters.Count; i++)
        {
            var min = parameters[i - 1];
            var max = parameters[i];
            if ((max - min) * trace.Length > epsilon && Contains(trace.At(double.Lerp(min, max, .5)), loops, epsilon, true))
                intervals.Add(new(min, max));
        }
        return intervals.ToArray();
    }

    internal Cell[] Build(CancellationToken cancellationToken = default)
    {
        var vertices = new List<Point2d>();
        var neighbors = new List<List<int>>();
        var edges = new HashSet<(int A, int B)>();
        foreach (var segment in _segments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var breaks = new List<double> { 0, 1 };
            foreach (var candidate in _segments)
                segment.AddCrossings(candidate, _epsilon, breaks);
            breaks.Sort();
            var start = GetVertex(segment.Start);
            foreach (var cut in breaks.Skip(1))
            {
                var end = GetVertex(segment.At(cut));
                if (end == start)
                    continue;
                if (edges.Add((Math.Min(start, end), Math.Max(start, end))))
                {
                    neighbors[start].Add(end);
                    neighbors[end].Add(start);
                }
                start = end;
            }
        }

        for (var i = 0; i < vertices.Count; i++)
        {
            var center = vertices[i];
            neighbors[i].Sort((a, b) => Angle(vertices[a], center).CompareTo(Angle(vertices[b], center)));
        }
        var used = new HashSet<(int, int)>();
        var cycles = new List<(Point2d[] Polygon, double Area, Point2d Left)>();
        for (var i = 0; i < vertices.Count; i++)
            foreach (var j in neighbors[i])
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (used.Contains((i, j)))
                    continue;
                var polygon = new List<Point2d>();
                var a = i;
                var b = j;
                while (used.Add((a, b)))
                {
                    polygon.Add(vertices[a]);
                    var around = neighbors[b];
                    var next = (around.IndexOf(a) + around.Count - 1) % around.Count;
                    (a, b) = (b, around[next]);
                }
                var ring = polygon.ToArray();
                var area = SignedArea(ring);
                if (FindLeftPoint(ring, out var point))
                    cycles.Add((ring, Math.Abs(area) > _epsilon * _epsilon ? area : 0, point));
            }

        var positive = cycles.Where(cycle => cycle.Area > 0 && Contains(cycle.Left, _boundary, 0, false))
            .OrderBy(cycle => cycle.Area).ToArray();
        var holes = positive.Select(_ => new List<Point2d[]>()).ToArray();
        foreach (var cycle in cycles)
        {
            // A detached slit has a zero-area circuit, with each of its edges used in both directions.
            if (cycle.Area > 0 || !Contains(cycle.Left, _boundary, 0, false))
                continue;
            var parent = Array.FindIndex(positive, face => Inside(cycle.Left, face.Polygon));
            if (parent >= 0)
                holes[parent].Add(cycle.Polygon);
        }
        return positive.Select((cycle, i) => new Cell([cycle.Polygon, .. holes[i]], cycle.Left)).ToArray();

        int GetVertex(Point2d point)
        {
            var vertex = vertices.FindIndex(existing => PlanarSegment.LengthOf(PlanarSegment.Offset(existing, point)) <= _epsilon);
            if (vertex >= 0)
                return vertex;
            vertices.Add(point);
            neighbors.Add([]);
            return vertices.Count - 1;
        }

        bool FindLeftPoint(Point2d[] ring, out Point2d point)
        {
            // Keep the test point in the local sector of a half-edge even for a narrow face.
            foreach (var edge in Segments([ring]).OrderByDescending(edge => edge.Length))
            {
                var length = edge.Length;
                var d = edge.Direction;
                var mid = edge.At(.5);
                var step = length / 8;
                foreach (var (start, end) in edges)
                {
                    var segment = new PlanarSegment(vertices[start], vertices[end]);
                    if (segment.Contains(mid, _epsilon))
                        continue;
                    var line = segment.Direction;
                    var at = Math.Clamp(PlanarSegment.Dot(PlanarSegment.Offset(mid, segment.Start), line) /
                        PlanarSegment.Dot(line, line), 0, 1);
                    var distance = PlanarSegment.LengthOf(PlanarSegment.Offset(mid, segment.At(at)));
                    step = Math.Min(step, distance / 4);
                }
                if (step > _epsilon)
                {
                    point = mid.Along(new(-d.Y / length, d.X / length), step);
                    return true;
                }
            }
            point = default;
            return false;
        }
    }

    internal static Point2d[][][] JoinCells(IEnumerable<Cell> cells, double epsilon, CancellationToken cancellationToken)
    {
        var boundary = new HashSet<PlanarSegment>();
        foreach (var cell in cells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var segment in Segments(cell.Loops))
                if (!boundary.Remove(new(segment.End, segment.Start)) && !boundary.Add(segment))
                    throw new ArithmeticException("Two selected regions use the same directed contour segment.");
        }

        var outgoing = new Dictionary<Point2d, List<Point2d>>();
        foreach (var edge in boundary)
        {
            if (!outgoing.TryGetValue(edge.Start, out var ends))
                outgoing.Add(edge.Start, ends = []);
            ends.Add(edge.End);
        }

        var contours = new List<(Point2d[] Ring, double Area)>();
        while (outgoing.Count > 0)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (start, ends) = outgoing.First();
            var next = ends[0];
            var previous = start;
            var ring = new List<Point2d> { start };
            Remove(start, next, ends);
            while (next != start)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ring.Add(next);
                if (!outgoing.TryGetValue(next, out ends))
                    throw new ArithmeticException("The selected contour is open.");
                var from = next;
                // At a point shared by separate components, follow the first clockwise ray from the incident edge.
                next = ends.Count == 1 ? ends[0] : ends.MinBy(end => ClockwiseTurn(previous, from, end));
                Remove(from, next, ends);
                previous = from;
            }

            for (var i = 0; i < ring.Count && ring.Count >= 3; i++)
            {
                var a = ring[(i + ring.Count - 1) % ring.Count];
                var b = ring[i];
                var c = ring[(i + 1) % ring.Count];
                if (PlanarSegment.Dot(PlanarSegment.Offset(b, a), PlanarSegment.Offset(c, b)) > 0 &&
                    new PlanarSegment(a, c).Contains(b, epsilon))
                {
                    ring.RemoveAt(i);
                    i = Math.Max(-1, i - 2);
                }
            }
            var points = ring.ToArray();
            if (points.Length < 3 || points.Distinct().Count() != points.Length)
                throw new ArithmeticException("The selected contour does not bound a simple region.");
            var area = SignedArea(points);
            if (!(Math.Abs(area) > epsilon * epsilon) || !double.IsFinite(area))
                throw new ArithmeticException("The selected contour has no measurable area.");
            contours.Add((points, area));
        }

        var outlines = contours.Where(contour => contour.Area > 0).OrderBy(contour => contour.Area).ToArray();
        var polygons = outlines.Select(contour => new List<Point2d[]> { contour.Ring }).ToArray();
        foreach (var (hole, area) in contours)
        {
            if (area > 0)
                continue;
            var parent = Array.FindIndex(outlines, contour => Inside(hole[0], contour.Ring));
            if (parent < 0)
                throw new ArithmeticException("A selected hole has no enclosing contour.");
            polygons[parent].Add(hole);
        }
        return Array.ConvertAll(polygons, polygon => polygon.ToArray());

        void Remove(Point2d start, Point2d end, List<Point2d> ends)
        {
            ends.Remove(end);
            if (ends.Count == 0)
                outgoing.Remove(start);
        }

        static double ClockwiseTurn(Point2d previous, Point2d from, Point2d end)
        {
            var incoming = PlanarSegment.Offset(previous, from);
            var outgoing = PlanarSegment.Offset(end, from);
            var angle = Math.Atan2(PlanarSegment.Cross(outgoing, incoming), PlanarSegment.Dot(incoming, outgoing));
            return angle <= 0 ? angle + Math.Tau : angle;
        }
    }

    private static double Angle(Point2d point, Point2d center) => Math.Atan2(point.Y - center.Y, point.X - center.X);

    private static bool Inside(Point2d point, Point2d[] loop)
    {
        var inside = false;
        foreach (var edge in Segments([loop]))
        {
            var a = edge.Start;
            var b = edge.End;
            if ((a.Y > point.Y) != (b.Y > point.Y) &&
                point.X < double.Lerp(a.X, b.X, (point.Y - a.Y) / (b.Y - a.Y)))
                inside = !inside;
        }
        return inside;
    }

    private static double SignedArea(Point2d[] loop)
    {
        var twiceArea = 0d;
        foreach (var edge in Segments([loop]))
            twiceArea += PlanarSegment.Cross(PlanarSegment.Offset(edge.Start, loop[0]), PlanarSegment.Offset(edge.End, loop[0]));
        return twiceArea / 2;
    }
}
