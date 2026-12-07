// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's fixed-point reduction and closed_boundary in solidcore-tess/src/mesher/mod.rs. See NOTICE.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    internal static bool HasExactReducedBoundaryIncidence(int[] sampleRoots, int[] chartRoots,
        ReadOnlySpan<ChartTriangle> triangles, IReadOnlyDictionary<Side, int> expected)
    {
        if (expected.Count == 0)
            return true;
        var remaining = new Dictionary<Side, int>(expected);
        foreach (var (a, b, c) in triangles)
        {
            if (sampleRoots[a] == sampleRoots[b] || sampleRoots[b] == sampleRoots[c] || sampleRoots[c] == sampleRoots[a])
                continue;
            if (!Consume(a, b) || !Consume(b, c) || !Consume(c, a))
                return false;
        }
        return remaining.Values.All(count => count == 0);

        bool Consume(int a, int b)
        {
            var side = Side.Of(FindReducedChartRoot(chartRoots, a), FindReducedChartRoot(chartRoots, b));
            if (!remaining.TryGetValue(side, out var count))
                return true;
            // Keep satisfied sides in the count so later facets can still overfill them.
            if (count == 0)
                return false;
            remaining[side] = count - 1;
            return true;
        }
    }

    private static int FindReducedChartRoot(int[] chartRoots, int index)
    {
        while (chartRoots[index] != index)
        {
            chartRoots[index] = chartRoots[chartRoots[index]];
            index = chartRoots[index];
        }
        return index;
    }

    private sealed partial class Plan
    {
        private bool FollowsReducedBoundary(int[][] rings, ChartSpan?[][] spans, List<int> vertices,
            ChartTriangle[] triangles)
        {
            var sampleRoots = vertices.Select(CoincidentRoot).ToArray();
            var chartRoots = Enumerable.Range(0, vertices.Count).ToArray();
            foreach (var ring in rings)
                for (var i = 0; i < ring.Length; i++)
                {
                    var a = ring[i];
                    var b = ring[(i + 1) % ring.Length];
                    if (_vertices[sampleRoots[a]] != _vertices[sampleRoots[b]])
                        continue;
                    var first = FindReducedChartRoot(chartRoots, a);
                    var second = FindReducedChartRoot(chartRoots, b);
                    chartRoots[Math.Max(first, second)] = Math.Min(first, second);
                }

            // Consecutive copies of a pole collapse in the boundary quotient. Nonadjacent seam
            // copies keep their distinct chart addresses even when they share spatial samples.
            var expected = new Dictionary<Side, int>();
            for (var loop = 0; loop < rings.Length; loop++)
            {
                var ring = rings[loop];
                for (var i = 0; i < ring.Length; i++)
                {
                    var a = FindReducedChartRoot(chartRoots, ring[i]);
                    var b = FindReducedChartRoot(chartRoots, ring[(i + 1) % ring.Length]);
                    if (spans[loop][i] is null || a == b)
                        continue;
                    // Count each directed occurrence before comparing undirected facet incidence.
                    var side = Side.Of(a, b);
                    expected[side] = expected.GetValueOrDefault(side) + 1;
                }
            }
            return HasExactReducedBoundaryIncidence(sampleRoots, chartRoots, triangles, expected);
        }
    }
}
