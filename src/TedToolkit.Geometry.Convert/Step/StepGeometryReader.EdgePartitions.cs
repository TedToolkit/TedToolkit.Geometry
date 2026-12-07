// Adapts shared STEP edge splitting in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private sealed partial class StepFaceTopology
    {
        private readonly Dictionary<StepBandHit, int> _seamVertices = [];
        private readonly Dictionary<int, EdgePartition> _partitions = [];

        internal void PartitionEdges(IEnumerable<StepBandHit> hits)
        {
            foreach (var group in hits.Distinct().GroupBy(hit => hit.Edge))
            {
                var edge = Edges[group.Key];
                var modeled = Modeled[group.Key];
                var interior = new List<(double Parameter, int Vertex)>();
                var rounding = 16 * (double.BitIncrement(1) - 1) * Math.Max(modeled.Interval.Length, modeled.Interval.MaximumMagnitude);
                foreach (var hit in group.OrderBy(hit => hit.Parameter))
                {
                    int vertex;
                    if (hit.Parameter == edge.Start)
                        vertex = edge.StartVertex!.Value;
                    else if (hit.Parameter == edge.End)
                        vertex = edge.EndVertex!.Value;
                    else if (interior.Count > 0 && hit.Parameter - interior[^1].Parameter <= rounding)
                        vertex = interior[^1].Vertex;
                    else
                    {
                        vertex = AddVertex(modeled.Curve.Evaluate(hit.Parameter));
                        interior.Add((hit.Parameter, vertex));
                    }
                    _seamVertices.Add(hit, vertex);
                }
                if (interior.Count == 0)
                    continue;
                interior.Add((edge.End, edge.EndVertex!.Value));
                var pieces = new int[interior.Count];
                var start = edge.Start;
                var from = edge.StartVertex!.Value;
                for (var i = 0; i < pieces.Length; i++)
                {
                    var (end, to) = interior[i];
                    var definition = edge with { Start = start, End = end, StartVertex = from, EndVertex = to };
                    if (i == 0)
                    {
                        pieces[i] = group.Key;
                        Edges[group.Key] = definition;
                        Modeled[group.Key] = modeled with { Interval = new(start, end) };
                    }
                    else
                    {
                        pieces[i] = Edges.Count;
                        AddEdge(definition);
                    }
                    (start, from) = (end, to);
                }
                _partitions.Add(group.Key, new(modeled.Interval, pieces));
            }
        }

        internal int SeamVertex(StepBandHit hit) => _seamVertices[hit];

        internal void SnapPoleVertex(StepPoleCut pole)
        {
            var index = SeamVertex(pole.Hit);
            var vertex = Vertex(index);
            var gap = Read(vertex.Point).OffsetFrom(pole.Point).Length;
            _vertices[index] = vertex with { Point = Write(pole.Point), Tolerance = Math.Max(vertex.Tolerance, 1.5 * gap) };
        }

        internal int StartVertex(FaceBoundaryUse use)
        {
            var edge = Edges[use.Edge];
            return (use.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value;
        }

        internal StepFaceBounds ExpandEdgeUses(StepFaceBounds bounds)
        {
            if (_partitions.Count == 0)
                return bounds;
            return bounds with { Edges = bounds.Edges.Select(Expand).ToList() };

            FaceBoundaryUse[] Expand(FaceBoundaryUse[] loop)
            {
                var uses = new List<FaceBoundaryUse>(loop.Length);
                foreach (var use in loop)
                {
                    if (!_partitions.TryGetValue(use.Edge, out var split))
                    {
                        uses.Add(use);
                        continue;
                    }
                    var pieces = split.Pieces;
                    for (var i = 0; i < pieces.Length; i++)
                        uses.Add(use with { Edge = pieces[use.IsReversed ? pieces.Length - 1 - i : i], UnsplitInterval = split.Original });
                }
                return [.. uses];
            }
        }

        private readonly record struct EdgePartition(ParameterInterval Original, int[] Pieces);
    }
}
