namespace TedToolkit.Geometry.Tests.BrepTests;

internal static class HealingTopologyCases
{
    private const double Small = .0001;
    private const double Short = .0000001;

    internal static Brep Create(string name)
    {
        ((double X, double Y, double Tolerance)[] Points, (int First, int Last)[][] Wires) fixture = name switch
        {
            "cluster" => ([(0,0,Small), (.00002,0,Small), (.00003,0,Small), (.01,0,Small)], []),
            "strict" => ([(0,0,Small), (2*Small,0,Small), (1,0,Small)], []),
            "cell-boundary" => ([(0,0,Small), (2.9999,0,.00015), (3.0001,0,.00015), (12,0,Small)], []),
            "diagonal-boundary" => ([(0,0,Small), (2.9999,2.9999,.00015), (3.0001,3.0001,.00015), (12,12,Small)], []),
            "wire-join" => ([(0,0,.0003), (-1,0,Small), (.0002,0,.0003), (1,0,Small)], [[(0,1)], [(2,3)]]),
            "wire-retrim" => ([(.0002,0,.0003), (-1,0,Small), (0,0,.0003), (1,0,Small)], [[(0,1)], [(2,3)]]),
            "point-wire" => ([(0,0,.0003), (.0002,0,.0003), (1,0,Small)], [[(1,2)]]),
            "disjoint-pairs" => ([(0,0,Small), (.00002,0,Small), (.00003,0,Small), (1,0,Small), (1.00002,0,Small)], []),
            "short-chain" => ([(0,0,Small), (Short,0,2*Small), (2*Short,0,3*Small), (1,0,Small)], [[(0,1), (1,2), (2,3)]]),
            "single-terminal" => ([(0,0,Small), (Short,0,Small)], [[(0,1)]]),
            "closed-wire" => ([(0,0,Small)], [[(0,0)]]),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var vertices = fixture.Points.Select(p => new BrepVertex(new(p.X, p.Y, 0)) { Tolerance = p.Tolerance }).ToArray();
        var usedVertices = new HashSet<int>();
        var edges = new List<BrepEdge>();
        var shells = new List<BrepShell>();
        foreach (var wire in fixture.Wires)
        {
            var members = new List<BrepEdgeId>();
            foreach (var (first, last) in wire)
            {
                usedVertices.Add(first);
                usedVertices.Add(last);
                var start = vertices[first].Point;
                var end = first == last ? start with { X = start.X + Short } : vertices[last].Point;
                members.Add(new(edges.Count));
                edges.Add(new(new LineSegment3d(start, end), new(0, 1), new(first), new(last)) { Tolerance = Small });
            }
            shells.Add(new(new(0), [], members.ToArray()));
        }
        for (var i = 0; i < vertices.Length; i++)
            if (!usedVertices.Contains(i))
                shells.Add(new(new(0), [], null, new(i)));
        return new(vertices, edges.ToArray(), [], [], shells.ToArray(),
            [new(true, Enumerable.Range(0, shells.Count).Select(i => new BrepShellId(i)).ToArray())]);
    }

    internal static async Task CompareTopology(Brep body, int[] vertexSources, int[] edgeSources,
        IReadOnlyDictionary<string, double[]> expected, string name)
    {
        var vertices = body.Vertices.ToArray();
        var edges = body.Edges.ToArray();
        List<double> observedVertices = [];
        List<double> observedEdges = [];
        for (var i = 0; i < vertices.Length; i++)
        {
            var vertex = vertices[i];
            observedVertices.AddRange([vertexSources[i], vertex.Point.X, vertex.Point.Y, vertex.Point.Z, vertex.Tolerance]);
        }
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            observedEdges.AddRange([edgeSources[i], vertexSources[edge.StartVertex!.Value.Index],
                vertexSources[edge.EndVertex!.Value.Index], edge.Interval.Min, edge.Interval.Max]);
        }
        await CompareNumbers(observedVertices, expected[$"{name}-vertices"], "vertices");
        await CompareNumbers(observedEdges, expected[$"{name}-intervals"], "edge connectivity and intervals");
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
    }

    internal static async Task CompareNumbers(IEnumerable<double> actual, double[] expected, string observation)
    {
        var values = actual.ToArray();
        await Assert.That(values.Length).IsEqualTo(expected.Length).Because(observation);
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(expected[i]).Within(1e-11).Because($"{observation}, index {i}");
    }
}
