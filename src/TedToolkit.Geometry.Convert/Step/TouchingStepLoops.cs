// Adapts solidcore-step/src/assembly/touching.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

internal readonly record struct StepLoopPosition(int Loop, int Trim);
internal readonly record struct StepLoopWalk(int RetainedLoop, StepLoopPosition[] Trims);
internal sealed record StepLoopJoinPlan(List<StepLoopWalk> Walks, int[] UnjoinedVertices);

internal static class TouchingStepLoops
{
    internal static StepLoopJoinPlan Plan(IReadOnlyList<int?[]> starts, int outer, bool[] sound,
        Func<StepLoopPosition, StepLoopPosition, bool> samePlace)
    {
        var passes = new SortedDictionary<int, List<StepLoopPosition>>();
        for (var loop = 0; loop < starts.Count; loop++)
        {
            for (var trim = 0; trim < starts[loop].Length; trim++)
            {
                if (starts[loop][trim] is not int vertex)
                    continue;
                if (!passes.TryGetValue(vertex, out var at))
                    passes.Add(vertex, at = []);
                at.Add(new(loop, trim));
            }
        }

        var parent = Enumerable.Range(0, starts.Count).ToArray();
        var blocked = new bool[starts.Count];
        var partners = new Dictionary<StepLoopPosition, StepLoopPosition>();
        var touches = new List<(int Vertex, int Loop)>();
        foreach (var (vertex, at) in passes)
        {
            var first = at[0];
            if (at.All(pass => pass.Loop == first.Loop))
                continue;
            touches.Add((vertex, first.Loop));
            var second = at[1];
            var root = Find(first.Loop);
            var canJoin = at.Count == 2 && sound[first.Loop] && sound[second.Loop] &&
                Find(second.Loop) != root && samePlace(first, second);
            foreach (var pass in at)
            {
                var other = Find(pass.Loop);
                if (other == root)
                    continue;
                blocked[root] |= blocked[other];
                parent[other] = root;
            }

            // A cycle or ambiguous contact leaves the entire connected component intact.
            if (!canJoin)
            {
                blocked[root] = true;
                continue;
            }
            partners.Add(first, second);
            partners.Add(second, first);
        }
        var unjoined = touches.Where(touch => blocked[Find(touch.Loop)]).Select(touch => touch.Vertex).ToArray();
        if (partners.Count == 0)
            return new([], unjoined);

        var retained = new SortedDictionary<int, int>();
        for (var i = 0; i < starts.Count; i++)
        {
            var root = Find(i);
            if (blocked[root])
                continue;
            if (i == outer || !retained.ContainsKey(root))
                retained[root] = i;
        }

        var visited = new bool[starts.Count];
        var walks = new List<StepLoopWalk>();
        foreach (var loop in retained.Values)
        {
            var walk = new List<StepLoopPosition>();
            var pending = new Stack<(int Loop, int Start, int Visited)>();
            pending.Push((loop, 0, 0));
            visited[loop] = true;
            while (pending.TryPop(out var state))
            {
                var (current, start, done) = state;
                var length = starts[current].Length;
                for (; done < length; done++)
                {
                    var position = new StepLoopPosition(current, (start + done) % length);
                    if (partners.TryGetValue(position, out var next) && !visited[next.Loop])
                    {
                        visited[next.Loop] = true;
                        pending.Push((current, start, done));
                        pending.Push((next.Loop, next.Trim, 0));
                        break;
                    }
                    walk.Add(position);
                }
            }
            if (walk.Count > starts[loop].Length)
                walks.Add(new(loop, [.. walk]));
        }
        return new(walks, unjoined);

        int Find(int loop)
        {
            while (parent[loop] != loop)
            {
                parent[loop] = parent[parent[loop]];
                loop = parent[loop];
            }
            return loop;
        }
    }
}
