// Keeps the shared boundary incidence described by SolidCore's solidcore-tess/src/mesher/cdt.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        // Separate chart diagonals that weld to the same two boundary nodes. A periodic
        // face can contribute more than one diagonal, so preserve each pair of chart endpoints.
        private void SeparateSharedDiagonals(List<TriangleParameters> parameters)
        {
            var boundary = new HashSet<PlanarTriangulation.Side>();
            var nodes = new HashSet<int>();
            foreach (var edge in _edges)
            {
                if (edge.Vertices.IsDefaultOrEmpty)
                    continue;
                var a = CoincidentRoot(edge.Vertices[0]);
                nodes.Add(a);
                foreach (var vertex in edge.Vertices.AsSpan(1..))
                {
                    var b = CoincidentRoot(vertex);
                    nodes.Add(b);
                    boundary.Add(PlanarTriangulation.Side.Of(a, b));
                    a = b;
                }
            }

            var counts = new Dictionary<PlanarTriangulation.Side, int>();
            var chartUses = new Dictionary<ChartDiagonal, int>();
            for (var i = 0; i < _triangles.Count; i++)
            {
                var t = _triangles[i];
                var uv = parameters[i];
                Read(t.A, t.B, uv.A, uv.B, t.Face);
                Read(t.B, t.C, uv.B, uv.C, t.Face);
                Read(t.C, t.A, uv.C, uv.A, t.Face);
            }
            var splits = new Dictionary<ChartDiagonal, Node>();
            foreach (var (key, uses) in chartUses)
            {
                if (uses != 2 || counts[key.Side] <= 2)
                    continue;
                var midpoint = Lerp(key.First, key.Second, .5);
                if (midpoint == key.First || midpoint == key.Second)
                    continue;
                var surface = body.GetFace(new(key.Face)).Surface;
                var domain = surface.ActiveSurfaceBounds;
                var uv = domain.Clamp(PeriodicFaceChart.FromSurface(surface).Wrap(midpoint, domain));
                splits.Add(key, new(midpoint, Add(surface.Evaluate(uv.X, uv.Y))));
            }
            if (splits.Count == 0)
                return;

            var triangles = new List<MeshTriangle>(_triangles.Count + 2 * splits.Count);
            var chart = new List<TriangleParameters>(triangles.Capacity);
            for (var i = 0; i < _triangles.Count; i++)
            {
                var t = _triangles[i];
                var uv = parameters[i];
                Append(new(uv.A, t.A), new(uv.B, t.B), new(uv.C, t.C), t.Face);
            }
            _triangles.Clear();
            _triangles.AddRange(triangles);
            parameters.Clear();
            parameters.AddRange(chart);

            void Read(int a, int b, Point2d uva, Point2d uvb, int face)
            {
                a = CoincidentRoot(a);
                b = CoincidentRoot(b);
                if (a == b || !nodes.Contains(a) || !nodes.Contains(b))
                    return;
                var side = PlanarTriangulation.Side.Of(a, b);
                if (boundary.Contains(side))
                    return;
                counts[side] = counts.GetValueOrDefault(side) + 1;
                var key = ReadChartDiagonal(a, b, uva, uvb, face);
                chartUses[key] = chartUses.GetValueOrDefault(key) + 1;
            }

            void Append(Node a, Node b, Node c, int face)
            {
                // Each split consumes one original side. Its children can only split the other original sides.
                if (Split(a, b, c) || Split(b, c, a) || Split(c, a, b))
                    return;
                triangles.Add(new(a.Vertex, b.Vertex, c.Vertex, face));
                chart.Add(new(a.Uv, b.Uv, c.Uv));

                bool Split(Node first, Node second, Node opposite)
                {
                    var key = ReadChartDiagonal(CoincidentRoot(first.Vertex), CoincidentRoot(second.Vertex), first.Uv, second.Uv, face);
                    if (!splits.TryGetValue(key, out var middle))
                        return false;
                    Append(first, middle, opposite, face);
                    Append(middle, second, opposite, face);
                    return true;
                }
            }
        }

        private static ChartDiagonal ReadChartDiagonal(int a, int b, Point2d first, Point2d second, int face) =>
            a <= b ? new(new(a, b), face, first, second) : new(new(b, a), face, second, first);

        private readonly record struct ChartDiagonal(PlanarTriangulation.Side Side, int Face, Point2d First, Point2d Second);
    }
}
