namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed class NaturalFaceAssembly(SolidBoundary boundary, Bounds2d domain, bool closedU, bool closedV,
        double tolerance, CancellationToken cancellationToken)
    {
        private readonly Dictionary<BoundaryLine, SortedSet<double>> _lineKnots = [];
        private readonly Dictionary<BoundarySpan, List<int>> _spanEdges = [];
        private readonly Dictionary<Point2d, List<int>> _chartVertices = [];
        private readonly List<ChartVertex> _vertices = [];
        private readonly List<ChartEdge> _edges = [];

        public (BrepEdgeId?[] Start, BrepEdgeId?[] End) Build(BSplineSurface[] patches)
        {
            foreach (var patch in patches)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var side in Sides(patch.ActiveSurfaceBounds))
                {
                    var line = CanonicalLine(side);
                    if (!_lineKnots.TryGetValue(line, out var breaks))
                        _lineKnots.Add(line, breaks = []);
                    breaks.Add(side.Minimum);
                    breaks.Add(side.Maximum);
                }
            }

            var loops = new FaceSide[patches.Length][];
            for (var i = 0; i < patches.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                loops[i] = ReadFaceSides(patches[i]);
            }

            // A local pole split can end at the middle of a neighbouring face. The neighbour
            // acquires two trim segments there without acquiring a new support face.
            var vertices = new BrepVertexId?[_vertices.Count];
            var edges = new BrepEdgeId?[_edges.Count];
            for (var i = 0; i < edges.Length; i++)
            {
                var edge = _edges[i];
                if (!edge.Collapsed)
                    edges[i] = boundary.AddSplineEdge(edge.Curve, Vertex(edge.Start), Vertex(edge.End));
            }
            for (var i = 0; i < patches.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trims = Array.ConvertAll(loops[i], side => new BrepTrim(edges[side.Edge],
                    edges[side.Edge] is null ? Vertex(_edges[side.Edge].Start) : null, side.Reversed,
                    new LineSegment3d(new(side.Start.X, side.Start.Y, 0), new(side.End.X, side.End.Y, 0))));
                boundary.AddTrimmedFace(patches[i], trims);
            }
            return (Rim(domain.Min.X), Rim(domain.Max.X));

            BrepVertexId Vertex(int index)
            {
                var root = Root(index);
                return vertices[root] ??= boundary.AddVertex(_vertices[root].Position, allowCoincident: true);
            }

            BrepEdgeId?[] Rim(double u)
            {
                var line = CanonicalLine(new(true, u, domain.Min.Y, domain.Max.Y, false));
                return _spanEdges.Where(pair => pair.Key.Line == line).OrderBy(pair => pair.Key.Minimum)
                    .SelectMany(pair => pair.Value.Select(index => edges[index])).ToArray();
            }
        }

        private FaceSide[] ReadFaceSides(BSplineSurface patch)
        {
            var result = new List<FaceSide>();
            foreach (var side in Sides(patch.ActiveSurfaceBounds))
            {
                var line = CanonicalLine(side);
                var breaks = _lineKnots[line].GetViewBetween(side.Minimum, side.Maximum).ToArray();
                var iso = side.ConstantU ? patch.CreateIsoCurveAtU(side.Fixed) : patch.CreateIsoCurveAtV(side.Fixed);
                for (var piece = 1; piece < breaks.Length; piece++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var index = side.Reversed ? breaks.Length - piece : piece;
                    var (min, max) = (breaks[index - 1], breaks[index]);
                    var start = side.PointAt(min);
                    var end = side.PointAt(max);
                    var curve = (min == iso.DomainStart && max == iso.DomainEnd ? iso : iso.Extract(new(min, max)))
                        .Reparameterize(new(0, 1));
                    var edge = ReadEdge(new(line, min, max), start, end, curve);
                    result.Add(new(edge, start, end, side.Reversed));
                }
            }
            return result.ToArray();
        }

        private int ReadEdge(BoundarySpan span, Point2d first, Point2d last, BSplineCurve curve)
        {
            var startPosition = curve.Evaluate(0);
            var endPosition = curve.Evaluate(1, SplineKnotSide.Left);
            var start = ReadVertex(first, startPosition);
            var end = ReadVertex(last, endPosition);
            var collapsed = FitsSweepPoint(curve, startPosition, tolerance);
            if (!_spanEdges.TryGetValue(span, out var candidates))
                _spanEdges.Add(span, candidates = []);
            foreach (var index in candidates)
            {
                var existing = _edges[index];
                if (existing.Start == start && existing.End == end && existing.Collapsed == collapsed &&
                    (collapsed || existing.Curve.FitsAlignedCurve(curve, tolerance)))
                    return index;
            }
            if (collapsed)
            {
                var a = Root(start);
                var b = Root(end);
                if (a != b)
                    _vertices[Math.Max(a, b)].Parent = Math.Min(a, b);
            }
            var id = _edges.Count;
            _edges.Add(new(curve, start, end, collapsed));
            candidates.Add(id);
            return id;
        }

        private int ReadVertex(Point2d uv, Point3d position)
        {
            var key = new Point2d(closedU && uv.X == domain.Max.X ? domain.Min.X : uv.X,
                closedV && uv.Y == domain.Max.Y ? domain.Min.Y : uv.Y);
            if (!_chartVertices.TryGetValue(key, out var candidates))
                _chartVertices.Add(key, candidates = []);
            foreach (var index in candidates)
                if (_vertices[index].Position.OffsetFrom(position).Length <= tolerance)
                    return index;
            var vertex = _vertices.Count;
            _vertices.Add(new(position, vertex));
            candidates.Add(vertex);
            return vertex;
        }

        private int Root(int index)
        {
            while (index != _vertices[index].Parent)
            {
                _vertices[index].Parent = _vertices[_vertices[index].Parent].Parent;
                index = _vertices[index].Parent;
            }
            return index;
        }

        private BoundaryLine CanonicalLine(PatchSide side) => new(side.ConstantU, side.ConstantU
            ? closedU && side.Fixed == domain.Max.X ? domain.Min.X : side.Fixed
            : closedV && side.Fixed == domain.Max.Y ? domain.Min.Y : side.Fixed);

        private static PatchSide[] Sides(Bounds2d bounds) =>
        [
            new(false, bounds.Min.Y, bounds.Min.X, bounds.Max.X, false),
            new(true, bounds.Max.X, bounds.Min.Y, bounds.Max.Y, false),
            new(false, bounds.Max.Y, bounds.Min.X, bounds.Max.X, true),
            new(true, bounds.Min.X, bounds.Min.Y, bounds.Max.Y, true),
        ];

        private sealed class ChartVertex(Point3d position, int parent)
        {
            public Point3d Position { get; } = position;
            public int Parent { get; set; } = parent;
        }

        private readonly record struct PatchSide(bool ConstantU, double Fixed, double Minimum, double Maximum, bool Reversed)
        {
            public Point2d PointAt(double parameter) => ConstantU ? new(Fixed, parameter) : new(parameter, Fixed);
        }

        private readonly record struct BoundaryLine(bool ConstantU, double Fixed);
        private readonly record struct BoundarySpan(BoundaryLine Line, double Minimum, double Maximum);
        private readonly record struct ChartEdge(BSplineCurve Curve, int Start, int End, bool Collapsed);
        private readonly record struct FaceSide(int Edge, Point2d Start, Point2d End, bool Reversed);
    }
}
