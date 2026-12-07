namespace TedToolkit.Geometry;

public static partial class PlanarProfileBoolean
{
    private sealed partial class ProfileArrangement
    {
        private IEnumerable<PlanarProfileLoop> Assemble(List<PlanarProfileSegment> segments)
        {
            var vertices = new List<Point2d>();
            var index = new Dictionary<(long X, long Y), List<int>>();
            var outgoing = new Dictionary<int, List<int>>();
            var edges = new (int Start, int End)[segments.Count];
            for (var i = 0; i < segments.Count; i++)
            {
                CheckWork();
                var start = Vertex(segments[i].Start);
                var end = Vertex(segments[i].End);
                edges[i] = (start, end);
                if (!outgoing.TryGetValue(start, out var adjacent))
                    outgoing.Add(start, adjacent = []);
                adjacent.Add(i);
            }

            var used = new bool[edges.Length];
            for (var first = 0; first < edges.Length; first++)
            {
                if (used[first])
                    continue;
                CheckWork();
                var path = new List<PlanarProfileSegment>();
                var visited = new Dictionary<int, int> { [edges[first].Start] = 0 };
                var next = first;
                while (next >= 0)
                {
                    CheckWork();
                    var edge = edges[next];
                    used[next] = true;
                    var incoming = segments[next];
                    path.Add(incoming);
                    if (visited.TryGetValue(edge.End, out var loopStart))
                    {
                        var ring = path.GetRange(loopStart, path.Count - loopStart);
                        yield return new([.. MergeStraightNeighbors(ring)]);
                        if (loopStart == 0)
                            break;
                        path.RemoveRange(loopStart, path.Count - loopStart);
                        foreach (var id in visited.Where(entry => entry.Value > loopStart).Select(entry => entry.Key).ToArray())
                            visited.Remove(id);
                    }
                    else
                        visited.Add(edge.End, path.Count);
                    next = NextEdge(edge.End, incoming);
                    if (next < 0)
                        throw new NotSupportedException("Planar Boolean boundary fragments do not close.");
                }
            }

            int NextEdge(int at, PlanarProfileSegment incoming)
            {
                if (!outgoing.TryGetValue(at, out var candidates))
                    return -1;
                var back = incoming.Evaluate(1 - 1e-4).OffsetFrom(incoming.End);
                var best = -1;
                var bestTurn = double.PositiveInfinity;
                foreach (var entry in candidates)
                {
                    if (used[entry])
                        continue;
                    var segment = segments[entry];
                    var forward = segment.Evaluate(1e-4).OffsetFrom(segment.Start);
                    var turn = Math.Atan2(forward.Cross(back), forward.Dot(back));
                    if (turn < 0)
                        turn += Math.Tau;
                    if (turn < bestTurn)
                        (best, bestTurn) = (entry, turn);
                }
                return best;
            }

            int Vertex(Point2d point)
            {
                var x = (long)Math.Floor(point.X / _join);
                var y = (long)Math.Floor(point.Y / _join);
                var best = -1;
                var nearest = _join;
                for (var i = x - 1; i <= x + 1; i++)
                for (var j = y - 1; j <= y + 1; j++)
                {
                    if (!index.TryGetValue((i, j), out var candidates))
                        continue;
                    foreach (var candidate in candidates)
                    {
                        var distance = vertices[candidate].DistanceTo(point);
                        if (distance < nearest)
                            (nearest, best) = (distance, candidate);
                    }
                }
                if (best >= 0)
                    return best;
                if (!index.TryGetValue((x, y), out var bucket))
                    index.Add((x, y), bucket = []);
                var id = vertices.Count;
                vertices.Add(point);
                bucket.Add(id);
                return id;
            }
        }

        private List<PlanarProfileSegment> MergeStraightNeighbors(List<PlanarProfileSegment> ring)
        {
            var merged = new List<PlanarProfileSegment>();
            foreach (var segment in ring)
            {
                if (merged.Count != 0 && TryJoin(merged[^1], segment) is { } line)
                {
                    _history?.JoinLines((ProfileLine)merged[^1], (ProfileLine)segment, line);
                    merged[^1] = line;
                }
                else
                    merged.Add(segment);
            }
            if (merged.Count > 1 && TryJoin(merged[^1], merged[0]) is { } closing)
            {
                _history?.JoinLines((ProfileLine)merged[^1], (ProfileLine)merged[0], closing);
                merged[0] = closing;
                merged.RemoveAt(merged.Count - 1);
            }
            return merged;

            ProfileLine? TryJoin(PlanarProfileSegment first, PlanarProfileSegment second)
            {
                if (first is not ProfileLine a || second is not ProfileLine b || a.End.DistanceTo(b.Start) > _join)
                    return null;
                var d = a.End.OffsetFrom(a.Start);
                var e = b.End.OffsetFrom(b.Start);
                var chord = b.End.OffsetFrom(a.Start);
                var length = chord.Length;
                if (!(d.Dot(e) > 0 && Math.Abs(d.Cross(chord)) <= length * _contact &&
                      Math.Abs(b.Start.OffsetFrom(a.Start).Cross(chord)) <= length * _contact))
                    return null;
                return new(a.Start, b.End);
            }
        }
    }
}
