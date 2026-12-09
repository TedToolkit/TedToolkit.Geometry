// Adapts meet, edge_between, and join_vertices in solidcore-step/src/topology.rs. See NOTICE.

using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private Dictionary<ulong, List<ulong>> ReadProtectedEdgeEnds()
    {
        var partners = new Dictionary<ulong, List<ulong>>();
        var points = new Dictionary<ulong, Point3d?>();
        foreach (var entity in _exchange.Entities.Values)
        {
            if (entity.Name != "EDGE_CURVE" ||
                entity.Parameters.ElementAtOrDefault(1) is not StepParameter.Reference start ||
                entity.Parameters.ElementAtOrDefault(2) is not StepParameter.Reference end || start.Id == end.Id)
                continue;
            if (Point(start.Id) is { } first && Point(end.Id) is { } last && first == last)
                continue;
            AddPartner(start.Id, end.Id);
            AddPartner(end.Id, start.Id);
        }
        return partners;

        Point3d? Point(ulong id)
        {
            if (points.TryGetValue(id, out var point))
                return point;
            try
            {
                point = ReadEdgeVertex(id).Point;
            }
            catch (StepGeometryException)
            {
                // An unused malformed edge still supplies a conservative incidence guard.
                point = null;
            }
            points.Add(id, point);
            return point;
        }

        void AddPartner(ulong vertex, ulong partner)
        {
            if (!partners.TryGetValue(vertex, out var list))
                partners.Add(vertex, list = []);
            list.Add(partner);
        }
    }

    private sealed partial class StepFaceTopology
    {
        private readonly List<int> _vertexParents = [];
        private readonly Dictionary<int, List<ulong>> _vertexMembers = [];

        internal bool MeetVertices(StepVertex first, StepVertex last)
        {
            if (first.Id == last.Id)
                return true;
            var a = VertexRoot(IndexVertex(first));
            var b = VertexRoot(IndexVertex(last));
            if (a == b)
                return true;
            var aMembers = _vertexMembers.GetValueOrDefault(a) ?? [first.Id];
            var bMembers = _vertexMembers.GetValueOrDefault(b) ?? [last.Id];
            if (aMembers.Count < bMembers.Count)
                (a, b, aMembers, bMembers) = (b, a, bMembers, aMembers);

            var kept = _vertices[a];
            var removed = _vertices[b];
            var uncertainty = reader.Context.DistanceUncertaintyMillimeters ?? 1e-7;
            var firstReach = Math.Max(uncertainty, kept.Tolerance);
            var lastReach = Math.Max(uncertainty, removed.Tolerance);
            if (!Read(kept.Point).TryGetMergedTolerance(Read(removed.Point), firstReach, lastReach, out var mergedTolerance) ||
                !double.IsFinite(mergedTolerance) || HasEdgeBetween(bMembers, a))
                return false;

            while (_vertexParents.Count < _vertices.Count)
                _vertexParents.Add(_vertexParents.Count);
            _vertexParents[b] = a;
            aMembers.AddRange(bMembers);
            _vertexMembers[a] = aMembers;
            _vertexMembers.Remove(b);
            var tolerance = kept.Point == removed.Point ? Math.Max(kept.Tolerance, removed.Tolerance) : mergedTolerance;
            _vertices[a] = kept with { Tolerance = tolerance };
            return true;
        }

        internal void ApplyVertexJoins(IEnumerable<StepFaceBounds> bounds)
        {
            if (_vertexMembers.Count == 0)
                return;
            for (var i = 0; i < Edges.Count; i++)
            {
                var edge = Edges[i];
                Edges[i] = edge with
                {
                    StartVertex = VertexRoot(edge.StartVertex!.Value),
                    EndVertex = VertexRoot(edge.EndVertex!.Value),
                };
            }
            foreach (var id in _vertexIndices.Keys.ToArray())
                _vertexIndices[id] = VertexRoot(_vertexIndices[id]);
            _vertexParents.Clear();
            _vertexMembers.Clear();
            CompactVertices(bounds.SelectMany(bound => bound.Vertices));
        }

        private void RaiseEndpointReach(int vertex, double reach, bool useUncertaintyFloor = true)
        {
            if (reach == 0)
                return;
            var root = VertexRoot(vertex);
            var kept = _vertices[root];
            var displacement = Read(kept.Point).OffsetFrom(Read(_vertices[vertex].Point)).Length;
            var uncertainty = reader.Context.DistanceUncertaintyMillimeters ?? 1e-7;
            var required = useUncertaintyFloor ? Math.Max(uncertainty, displacement + reach) : displacement + reach;
            _vertices[root] = kept with { Tolerance = Math.Max(kept.Tolerance, required) };
        }

        private bool HasEdgeBetween(List<ulong> members, int other)
        {
            var partners = reader._protectedEdgeEnds.Value;
            foreach (var id in members)
            {
                if (!partners.TryGetValue(id, out var ends))
                    continue;
                foreach (var end in ends)
                    if (_vertexIndices.TryGetValue(end, out var index) && VertexRoot(index) == other)
                        return true;
            }
            return false;
        }

        private int VertexRoot(int vertex)
        {
            while (vertex < _vertexParents.Count && _vertexParents[vertex] != vertex)
            {
                _vertexParents[vertex] = _vertexParents[_vertexParents[vertex]];
                vertex = _vertexParents[vertex];
            }
            return vertex;
        }
    }
}
