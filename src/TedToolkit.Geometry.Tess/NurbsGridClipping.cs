namespace TedToolkit.Geometry.Tess;

// Joins boundary chains and grid corners in the same order as nurbs-grid-mesh/src/trim.rs.
internal sealed class NurbsGridClipping(BSplineSurface surface, NurbsMeshGrid grid, bool reverse)
{
    private const double PerimeterEpsilon = 1e-12;
    private readonly List<double> _u = [.. grid.ParametersU];
    private readonly List<double> _v = [.. grid.ParametersV];
    private readonly List<NurbsTrimVertex> _vertices = [];
    private readonly List<NurbsMeshTriangle> _triangles = [];
    private readonly Dictionary<int, List<BoundaryPoint[]>> _chains = [];
    private readonly Dictionary<int, Point3d> _cutCorners = [];
    private int[] _gridIds = [];
    private int _boundaryVertexCount;
    private int _dropped;

    internal TrimmedNurbsMesh Build(List<NurbsTrimVertex[]> loops)
    {
        var epsilon = new Vector2d(1e-9 * (_u[^1] - _u[0]), 1e-9 * (_v[^1] - _v[0]));
        FitLoopsToGrid(loops, epsilon);
        OrientLoops(loops);
        _gridIds = new int[_u.Count * _v.Count];
        Array.Fill(_gridIds, -1);
        var scanLines = new List<(Point2d A, Point2d B)>?[_v.Count - 1];
        var cuts = new List<(double T, SurfaceParameterAxis Axis, double Parameter)>();
        foreach (var loop in loops)
        {
            var ring = SplitBoundary(loop, epsilon, cuts);
            CollectChains(ring, scanLines);
        }
        _boundaryVertexCount = _vertices.Count;

        FillWholeCells(scanLines);
        var polygons = new List<CellPolygon>();
        foreach (var (key, chains) in _chains.OrderBy(pair => pair.Key))
            JoinChains(key, chains, polygons);
        EvaluateGridCorners();
        foreach (var polygon in polygons)
        {
            var normal = _cutCorners[polygon.Cell + _v.Count + 1].OffsetFrom(_cutCorners[polygon.Cell])
                .Cross(_cutCorners[polygon.Cell + 1].OffsetFrom(_cutCorners[polygon.Cell + _v.Count]));
            NurbsCutCellTriangulation.Triangulate(polygon.Indices, _vertices, normal, AddTriangle);
        }
        return new([.. _vertices], [.. _triangles])
        {
            GridSize = (_u.Count, _v.Count),
            CappedSpans = grid.CappedSpans,
            RefinedLines = grid.RefinedLines,
            DroppedDegenerateTriangles = _dropped,
            RefinementLimitReached = grid.RefinementLimitReached,
        };
    }

    private void FitLoopsToGrid(List<NurbsTrimVertex[]> loops, Vector2d epsilon)
    {
        for (var round = 0; round <= loops.Count; round++)
        {
            var added = false;
            foreach (var loop in loops)
                for (var i = 0; i < loop.Length; i++)
                {
                    var (u, v) = loop[i].Parameters;
                    loop[i] = loop[i] with { Parameters = new(Nudge(_u, u, epsilon.X), Nudge(_v, v, epsilon.Y)) };
                }

            // Every loop needs a crossing so its chains can be joined at the cell perimeter.
            foreach (var loop in loops)
            {
                var u0 = loop.Min(p => p.Parameters.X);
                var u1 = loop.Max(p => p.Parameters.X);
                var v0 = loop.Min(p => p.Parameters.Y);
                var v1 = loop.Max(p => p.Parameters.Y);
                if (CrossesLine(_u, u0, u1) || CrossesLine(_v, v0, v1))
                    continue;
                if ((u1 - u0) * epsilon.Y >= (v1 - v0) * epsilon.X)
                    AddLine(_u, Middle(u0, u1));
                else
                    AddLine(_v, Middle(v0, v1));
                added = true;
            }
            if (!added)
                return;
            if ((long)_u.Count * _v.Count > grid.PointLimit)
                throw new NurbsTrimRefusal(NurbsMeshingFailureKind.GridLimit,
                    new InvalidOperationException("The trimmed NURBS grid exceeds the point budget."));
        }
        throw new NurbsTrimRefusal(NurbsMeshingFailureKind.LoopInsideCell,
            new ArgumentException("A trim loop could not be split across the grid.", "boundaries"));

        static bool CrossesLine(List<double> lines, double start, double end)
        {
            var after = LineIndex(lines, start) + 1;
            return after < lines.Count && lines[after] < end;
        }

        static void AddLine(List<double> lines, double value)
        {
            var index = lines.BinarySearch(value);
            if (index < 0)
                lines.Insert(~index, value);
        }
    }

    private static double Nudge(List<double> lines, double t, double epsilon)
    {
        var i = LineIndex(lines, t);
        if (Math.Abs(t - lines[i]) < epsilon)
            return i == lines.Count - 1 ? lines[i] - Offset(lines[i] - lines[i - 1])
                : lines[i] + Offset(lines[i + 1] - lines[i]);
        if (i + 1 < lines.Count && Math.Abs(lines[i + 1] - t) < epsilon)
            return lines[i + 1] - Offset(lines[i + 1] - lines[i]);
        return t;

        double Offset(double width) => Math.Min(2 * epsilon, width * .25);
    }

    private static void OrientLoops(List<NurbsTrimVertex[]> loops)
    {
        var areas = new double[loops.Count];
        var outer = 0;
        for (var i = 0; i < loops.Count; i++)
        {
            var loop = loops[i];
            var a = loop[0].Parameters;
            for (var j = 1; j < loop.Length - 1; j++)
                areas[i] += PlanarSegment.Cross(loop[j].Parameters.OffsetFrom(a), loop[j + 1].Parameters.OffsetFrom(a));
            if (Math.Abs(areas[i]) >= Math.Abs(areas[outer]))
                outer = i;
        }
        for (var i = 0; i < loops.Count; i++)
            if ((i == outer) != (areas[i] > 0))
                Array.Reverse(loops[i]);
    }

    private List<BoundaryPoint> SplitBoundary(NurbsTrimVertex[] loop, Vector2d epsilon,
        List<(double T, SurfaceParameterAxis Axis, double Parameter)> cuts)
    {
        var ring = new List<BoundaryPoint>(loop.Length);
        for (var i = 0; i < loop.Length; i++)
        {
            var a = loop[i];
            var b = loop[(i + 1) % loop.Length];
            ring.Add(new(AddVertex(a), a.Parameters, false));
            cuts.Clear();
            Crossings(_u, a.Parameters.X, b.Parameters.X, SurfaceParameterAxis.U);
            Crossings(_v, a.Parameters.Y, b.Parameters.Y, SurfaceParameterAxis.V);
            cuts.Sort((x, y) => x.T != y.T ? x.T.CompareTo(y.T) : x.Axis.CompareTo(y.Axis));
            var offset = b.Parameters.OffsetFrom(a.Parameters);
            foreach (var (t, axis, parameter) in cuts)
            {
                var at = a.Parameters.Along(offset, t);
                at = axis == SurfaceParameterAxis.U ? at with { X = parameter } : at with { Y = parameter };
                var previous = ring[^1];
                if (previous.Border && Math.Abs(previous.Parameters.X - at.X) < epsilon.X &&
                    Math.Abs(previous.Parameters.Y - at.Y) < epsilon.Y)
                    continue;
                var from = a.Position;
                var to = b.Position;
                var point = from.Along(to.OffsetFrom(from), t);
                if (!point.IsFinite)
                    point = new(double.Lerp(from.X, to.X, t), double.Lerp(from.Y, to.Y, t), double.Lerp(from.Z, to.Z, t));
                ring.Add(new(AddVertex(new(at, point)), at, true));
            }
        }
        return ring;

        void Crossings(List<double> lines, double a, double b, SurfaceParameterAxis axis)
        {
            var start = LineIndex(lines, a);
            var end = LineIndex(lines, b);
            for (var i = Math.Min(start, end) + 1; i <= Math.Max(start, end); i++)
                cuts.Add(((lines[i] - a) / (b - a), axis, lines[i]));
        }
    }

    private void CollectChains(List<BoundaryPoint> ring, List<(Point2d A, Point2d B)>?[] scanLines)
    {
        var start = ring.FindIndex(p => p.Border);
        if (start < 0)
            throw new NurbsTrimRefusal(NurbsMeshingFailureKind.LoopInsideCell,
                new ArgumentException("A trim loop has no grid crossing.", "boundaries"));
        var current = new List<BoundaryPoint> { ring[start] };
        for (var i = 1; i <= ring.Count; i++)
        {
            var next = ring[(start + i) % ring.Count];
            var a = current[^1].Parameters;
            var b = next.Parameters;
            var scan = CellIndex(_v, Middle(a.Y, b.Y));
            (scanLines[scan] ??= []).Add((a, b));
            current.Add(next);
            if (!next.Border)
                continue;
            var first = current[0].Parameters;
            var second = current[1].Parameters;
            var column = CellIndex(_u, Middle(first.X, second.X));
            var row = CellIndex(_v, Middle(first.Y, second.Y));
            var key = column * _v.Count + row;
            if (!_chains.TryGetValue(key, out var chains))
                _chains.Add(key, chains = []);
            chains.Add([.. current]);
            current.Clear();
            current.Add(next);
        }
    }

    private void FillWholeCells(List<(Point2d A, Point2d B)>?[] scanLines)
    {
        var crossings = new List<double>();
        for (var j = 0; j < scanLines.Length; j++)
        {
            if (scanLines[j] is not { } scan)
                continue;
            crossings.Clear();
            var v = Middle(_v[j], _v[j + 1]);
            foreach (var (a, b) in scan)
                if ((a.Y <= v) != (b.Y <= v))
                    crossings.Add(a.X + (v - a.Y) / (b.Y - a.Y) * (b.X - a.X));
            crossings.Sort();
            var crossed = 0;
            for (var i = 0; i < _u.Count - 1; i++)
            {
                var u = Middle(_u[i], _u[i + 1]);
                while (crossed < crossings.Count && crossings[crossed] < u)
                    crossed++;
                if ((crossed & 1) == 0 || _chains.ContainsKey(i * _v.Count + j))
                    continue;
                var a = GridVertex(i, j);
                var b = GridVertex(i + 1, j);
                var c = GridVertex(i + 1, j + 1);
                var d = GridVertex(i, j + 1);
                _triangles.Add(Wound(a, b, c));
                _triangles.Add(Wound(a, c, d));
            }
        }
    }

    private void JoinChains(int key, List<BoundaryPoint[]> chains, List<CellPolygon> polygons)
    {
        var i = key / _v.Count;
        var j = key % _v.Count;
        (int U, int V)[] corners = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
        foreach (var corner in corners)
            _cutCorners.TryAdd(corner.U * _v.Count + corner.V, default);
        var bounds = new Cell(_u[i], _u[i + 1], _v[j], _v[j + 1]);
        var entries = chains.Select(chain => bounds.PerimeterParameter(chain[0].Parameters)).ToArray();
        var used = new bool[chains.Count];
        var polygon = new List<int>();
        for (var first = 0; first < chains.Count; first++)
        {
            if (used[first])
                continue;
            polygon.Clear();
            var current = first;
            do
            {
                used[current] = true;
                var chain = chains[current];
                foreach (var node in chain)
                    polygon.Add(node.Id);
                var exit = bounds.PerimeterParameter(chain[^1].Parameters);
                var next = -1;
                var nearest = double.PositiveInfinity;
                for (var k = 0; k < entries.Length; k++)
                {
                    var distance = PerimeterDistance(exit, entries[k]);
                    if (distance > PerimeterEpsilon && distance < nearest)
                        (next, nearest) = (k, distance);
                }
                if (next < 0 || used[next] && next != first)
                    throw new NurbsTrimRefusal(NurbsMeshingFailureKind.OpenCell,
                        new ArgumentException($"The trim chains leave cell ({i}, {j}) open.", "boundaries"), (i, j));
                var firstCorner = (int)Math.Floor(exit) + 1;
                for (var k = firstCorner; k < firstCorner + 4; k++)
                {
                    var distance = k - exit;
                    if (distance > PerimeterEpsilon && distance < nearest - PerimeterEpsilon)
                    {
                        var (u, v) = corners[k % 4];
                        polygon.Add(GridVertex(u, v));
                    }
                }
                current = next;
            } while (current != first);
            polygons.Add(new(key, [.. polygon]));
        }
    }

    private void EvaluateGridCorners()
    {
        var sampler = new SplineGridRows(surface, [.. _v]);
        var row = new Point3d[_v.Count];
        var wanted = new bool[_v.Count];
        for (var i = 0; i < _u.Count; i++)
        {
            var start = i * _v.Count;
            var any = false;
            for (var j = 0; j < _v.Count; j++)
            {
                wanted[j] = _gridIds[start + j] >= 0 || _cutCorners.ContainsKey(start + j);
                any |= wanted[j];
            }
            if (!any)
                continue;
            sampler.Evaluate(_u[i], row, wanted);
            for (var j = 0; j < _v.Count; j++)
            {
                if (_gridIds[start + j] is >= 0 and var id)
                    _vertices[id] = _vertices[id] with { Position = row[j] };
                if (_cutCorners.ContainsKey(start + j))
                    _cutCorners[start + j] = row[j];
            }
        }
        // Whole cells already have winding assigned. Filter their triangles after filling grid positions.
        _dropped = _triangles.RemoveAll(triangle => IsDegenerate(triangle.A, triangle.B, triangle.C));
    }

    private int GridVertex(int i, int j)
    {
        ref var id = ref _gridIds[i * _v.Count + j];
        if (id < 0)
            id = AddVertex(new(new(_u[i], _v[j]), default));
        return id;
    }

    private int AddVertex(NurbsTrimVertex vertex)
    {
        var id = _vertices.Count;
        _vertices.Add(vertex);
        return id;
    }

    private bool IsDegenerate(int a, int b, int c)
    {
        var start = _vertices[a].Position;
        var ab = _vertices[b].Position.OffsetFrom(start);
        var ac = _vertices[c].Position.OffsetFrom(start);
        var scale = Math.Max(ab.MaximumMagnitude, ac.MaximumMagnitude);
        if (scale == 0 || !double.IsFinite(scale))
            return true;
        ab = ab.Divide(scale);
        ac = ac.Divide(scale);
        var longest = Math.Max(ab.LengthSquared, Math.Max(ac.LengthSquared, ac.Subtract(ab).LengthSquared));
        return ab.Cross(ac).LengthSquared <= 1e-24 * longest * longest;
    }

    private void AddTriangle(int a, int b, int c)
    {
        if (IsDegenerate(a, b, c) || IsRoundedBoundaryCoincidence(a, b) ||
            IsRoundedBoundaryCoincidence(b, c) || IsRoundedBoundaryCoincidence(a, c))
            _dropped++;
        else
            _triangles.Add(Wound(a, b, c));
    }

    private bool IsRoundedBoundaryCoincidence(int a, int b)
    {
        if ((a < _boundaryVertexCount) == (b < _boundaryVertexCount))
            return false;
        // A displaced UV can put an authored point beside its grid copy even though their
        // spatial coordinates agree up to the rounding in the two evaluation paths.
        var p = _vertices[a].Position;
        var q = _vertices[b].Position;
        return Close(p.X, q.X) && Close(p.Y, q.Y) && Close(p.Z, q.Z);

        static bool Close(double x, double y) =>
            Math.Max(x, y) <= Math.BitIncrement(Math.BitIncrement(Math.Min(x, y)));
    }

    private NurbsMeshTriangle Wound(int a, int b, int c) => reverse ? new(a, c, b) : new(a, b, c);

    private static int LineIndex(List<double> lines, double t)
    {
        var index = lines.BinarySearch(t);
        return index >= 0 ? index : Math.Max(0, ~index - 1);
    }

    private static int CellIndex(List<double> lines, double t) => Math.Min(lines.Count - 2, LineIndex(lines, t));
    private static double Middle(double a, double b) =>
        double.IsFinite(a + b) ? (a + b) * .5 : a + (b - a) * .5;

    private static double PerimeterDistance(double start, double end)
    {
        var distance = end - start;
        return distance < 0 ? distance + 4 : distance;
    }

    private readonly record struct BoundaryPoint(int Id, Point2d Parameters, bool Border);
    private readonly record struct CellPolygon(int Cell, int[] Indices);

    private readonly record struct Cell(double U0, double U1, double V0, double V1)
    {
        internal double PerimeterParameter(Point2d point)
        {
            var bottom = Math.Abs(point.Y - V0);
            var right = Math.Abs(point.X - U1);
            var top = Math.Abs(point.Y - V1);
            var left = Math.Abs(point.X - U0);
            var nearest = Math.Min(Math.Min(bottom, right), Math.Min(top, left));
            if (nearest == bottom)
                return (point.X - U0) / (U1 - U0);
            if (nearest == right)
                return 1 + (point.Y - V0) / (V1 - V0);
            if (nearest == top)
                return 2 + (U1 - point.X) / (U1 - U0);
            return 3 + (V1 - point.Y) / (V1 - V0);
        }
    }
}
