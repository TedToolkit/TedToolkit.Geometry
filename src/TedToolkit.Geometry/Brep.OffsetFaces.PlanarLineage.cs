// Carries the support and step-edge identities of the local move in SolidCore's offset/offset_geometry_creation.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PlanarMoveEdge(int First, int Second, BrepVertexId Start, BrepVertexId End);

    private void ReadSweptPlanarLineage(Brep result, PlanarCellSupport[] supports, PlanarCellSupport[] resultSupports,
        Point3d origin, double distance, double epsilon, SupportOffsetLineage lineage, CancellationToken cancellationToken)
    {
        var shift = Array.ConvertAll(supports, support => support.IsStationary ? 0 : distance);
        var sourceEdges = new PlanarMoveEdge[_edges.Length];
        var continuations = new List<Point3d[]>?[_faces.Length];
        var stepVertices = new Dictionary<BrepVertexId, List<Vector3d>>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = GetRadialEdgeUses(new(i));
            var (first, second) = (uses[0].Face.Index, uses[1].Face.Index);
            var edge = _edges[i];
            var (start, end) = (edge.StartVertex!.Value, edge.EndVertex!.Value);
            sourceEdges[i] = new(first, second, start, end);
            if (shift[first] == shift[second])
                continue;

            var (moving, stationary) = shift[first] != 0 ? (first, second) : (second, first);
            var move = supports[moving].Normal.Scale(distance);
            if (supports[moving].IsCoincidentWith(supports[stationary], epsilon))
            {
                AddStepVertex(start, move);
                AddStepVertex(end, move);
            }
            else if (distance > 0 && Math.Abs(supports[stationary].Normal.Dot(supports[moving].Normal)) <= Math.ScaleB(1, -40))
            {
                var a = GetVertex(start).Point;
                var b = GetVertex(end).Point;
                (continuations[stationary] ??= []).Add([a, b, b.Along(move, 1), a.Along(move, 1)]);
            }
        }

        var faces = new int[result._faces.Length][];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var support = resultSupports[i];
            var frame = Frame3d.FromPlane(support.Normal, 0);
            var patches = new List<(int Face, Point2d[][] Loops)>();
            for (var j = 0; j < supports.Length; j++)
            {
                var old = supports[j];
                if (!support.IsCoincidentWith(old with { Level = old.Level + shift[j] }, epsilon))
                    continue;
                patches.Add((j, ReadLoops(this, j, old.Normal.Scale(shift[j]))));
                if (continuations[j] is { } extensions)
                    foreach (var extension in extensions)
                        patches.Add((j, [Array.ConvertAll(extension, Project)]));
            }
            // Test complete planar cells, so a shared endpoint, perimeter, or hole cannot claim a face.
            if (patches.Count == 0)
            {
                faces[i] = [];
                continue;
            }
            var cuts = patches.SelectMany(patch => PlanarArrangement.Segments(patch.Loops)).ToArray();
            var cells = new PlanarArrangement(ReadLoops(result, i, default), cuts, epsilon).Build(cancellationToken);
            faces[i] = [..patches.Where(patch => cells.Any(cell =>
                    PlanarArrangement.Contains(cell.Interior, patch.Loops, epsilon, includeBoundary: false)))
                .Select(patch => patch.Face).Distinct().Order()];

            Point2d Project(Point3d point)
            {
                var offset = point.OffsetFrom(origin);
                return new(offset.Dot(frame.XAxis), offset.Dot(frame.YAxis));
            }

            Point2d[][] ReadLoops(Brep body, int face, Vector3d move) =>
                [..body._faces[face].Loops.ToArray().Select(id => body.GetLoop(id).Edges.ToArray()
                    .Select(use =>
                    {
                        var edge = body.GetEdge(use.Edge);
                        var vertex = use.IsReversed ? edge.EndVertex : edge.StartVertex;
                        return Project(body.GetVertex(vertex!.Value).Point.Along(move, 1));
                    })
                    .ToArray())];
        }

        var edges = new int[result._edges.Length][];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var boundary = result._edges[i];
            var a = result.GetVertex(boundary.StartVertex!.Value).Point;
            var b = result.GetVertex(boundary.EndVertex!.Value).Point;
            var uses = result.GetRadialEdgeUses(new(i));
            var left = faces[uses[0].Face.Index];
            var right = faces[uses[1].Face.Index];
            var sources = new List<int>();
            for (var j = 0; j < sourceEdges.Length; j++)
            {
                var old = sourceEdges[j];
                var (first, second) = (old.First, old.Second);
                var n0 = supports[first].Normal;
                var n1 = supports[second].Normal;
                var start = GetVertex(old.Start).Point;
                var end = GetVertex(old.End).Point;
                var onFirst = left.Contains(first) || right.Contains(first);
                var onSecond = left.Contains(second) || right.Contains(second);
                if (supports[first].IsCoincidentWith(supports[second], epsilon) && shift[first] != shift[second])
                {
                    if (onFirst && Overlaps(a, b, start.Along(n0, shift[first]), end.Along(n0, shift[first])) ||
                        onSecond && Overlaps(a, b, start.Along(n1, shift[second]), end.Along(n1, shift[second])))
                        sources.Add(j);
                    continue;
                }
                if (!onFirst || !onSecond)
                    continue;
                if (left.Contains(first) && right.Contains(second) || left.Contains(second) && right.Contains(first))
                {
                    var dot = n0.Dot(n1);
                    var denominator = n0.Cross(n1).LengthSquared;
                    var translation = denominator > 1e-20
                        ? n0.Scale((shift[first] - shift[second] * dot) / denominator)
                            .Add(n1.Scale((shift[second] - shift[first] * dot) / denominator))
                        : n0.Scale(shift[first]);
                    if (Overlaps(a, b, start.Along(translation, 1), end.Along(translation, 1)))
                        sources.Add(j);
                }
                else if (left.Length == 0 || right.Length == 0)
                {
                    // A coplanar division on a remaining side can become the rail at an exterior step corner.
                    if (ContinuesRail(old.Start, start, end, a, b) || ContinuesRail(old.End, end, start, a, b))
                        sources.Add(j);
                }
            }
            edges[i] = sources.ToArray();
        }
        lineage.Set(faces, edges);

        void AddStepVertex(BrepVertexId vertex, Vector3d move)
        {
            if (!stepVertices.TryGetValue(vertex, out var moves))
                stepVertices.Add(vertex, moves = []);
            moves.Add(move);
        }

        bool ContinuesRail(BrepVertexId vertex, Point3d endpoint, Point3d other, Point3d a, Point3d b) =>
            stepVertices.TryGetValue(vertex, out var moves) && moves.Any(move => move.TryNormalizeDirection(out var axis) &&
                other.OffsetFrom(endpoint).Cross(axis).Length <= epsilon && Overlaps(a, b, endpoint, endpoint.Along(move, 1)));

        bool Overlaps(Point3d a, Point3d b, Point3d start, Point3d end)
        {
            var span = end.OffsetFrom(start);
            if (!span.TryNormalizeDirection(out var axis))
                return false;
            var u = a.OffsetFrom(start);
            var v = b.OffsetFrom(start);
            if (u.Cross(axis).Length > epsilon || v.Cross(axis).Length > epsilon)
                return false;
            var t0 = u.Dot(axis);
            var t1 = v.Dot(axis);
            return Math.Min(span.Length, Math.Max(t0, t1)) - Math.Max(0, Math.Min(t0, t1)) > epsilon;
        }
    }
}
