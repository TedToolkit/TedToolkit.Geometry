using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

public sealed partial record BrepRecord
{
    /// <summary>Copies the record with topology indices in first-appearance order.</summary>
    /// <returns>The same geometry and incidence with remapped references. The exterior region comes first.</returns>
    /// <remarks>Walks regions, shells, and their faces, then the face loops in each first side's direction.
    /// Wire edges and point shells follow face topology. Unreferenced entries follow live entries in their
    /// original order. The remap preserves local loop and trim indices and each edge's radial cycle.</remarks>
    /// <exception cref="ArgumentException">The source record has invalid structure.</exception>
    public BrepRecord CanonicalizeTopology()
    {
        ValidateStructure();
        var regions = Regions.OrderBy(region => !region.IsExterior).ToArray();
        return RenumberTopology(regions, includeUnreferenced: true).Record;
    }

    internal BrepRecord CopyShellAsMaterial(ShellUseRecord inside)
    {
        var outside = inside with { IsReversed = !inside.IsReversed };
        RegionRecord[] regions = [new(true, false, [outside]), new(false, false, [inside])];
        return RenumberTopology(regions, includeUnreferenced: false).Record;
    }

    private (BrepRecord Record, List<int> Faces, List<int> Edges, List<int> Vertices) RenumberTopology(
        IReadOnlyList<RegionRecord> regions, bool includeUnreferenced)
    {
        var shells = new TopologyOrder(Shells.Length);
        var faces = new TopologyOrder(Faces.Length);
        var loops = new TopologyOrder(Loops.Length);
        var edges = new TopologyOrder(Edges.Length);
        var vertices = new TopologyOrder(Vertices.Length);
        var reversed = new bool[Faces.Length];
        foreach (var region in regions)
            foreach (var use in region.Shells)
            {
                if (!shells.Visit(use.Shell))
                    continue;
                foreach (var side in Shells[use.Shell].Faces)
                    if (faces.Visit(side.Face))
                        reversed[side.Face] = use.IsReversed ^ side.IsReversed;
            }
        foreach (var index in faces.Order)
            foreach (var loop in Faces[index].Loops)
            {
                loops.Visit(loop);
                var trims = Loops[loop].Trims;
                for (var i = 0; i < trims.Length; i++)
                    edges.Visit(trims[reversed[index] ? trims.Length - 1 - i : i].Edge);
            }
        foreach (var index in shells.Order)
            foreach (var edge in Shells[index].WireEdges)
                edges.Visit(edge);
        if (includeUnreferenced)
            edges.Finish();
        foreach (var index in edges.Order)
        {
            vertices.Visit(Edges[index].StartVertex);
            vertices.Visit(Edges[index].EndVertex);
        }
        if (includeUnreferenced)
            loops.Finish();
        foreach (var index in loops.Order)
        {
            var loop = Loops[index];
            vertices.Visit(loop.Vertex);
            foreach (var trim in loop.Trims)
                vertices.Visit(trim.SingularVertex);
        }
        foreach (var index in shells.Order)
            vertices.Visit(Shells[index].Vertex);
        if (includeUnreferenced)
        {
            vertices.Finish();
            faces.Finish();
            shells.Finish();
        }

        // Moving the exterior first can change the primary occurrence. The cycle is reanchored below.
        Func<int, int> mapVertex = vertices.Map, mapEdge = edges.Map, mapLoop = loops.Map, mapFace = faces.Map, mapShell = shells.Map;
        var result = this with
        {
            Vertices = [.. vertices.Order.Select(index => Vertices[index])],
            Edges = [.. edges.Order.Select(index => RemapEdge(Edges[index], mapVertex, mapFace))],
            Loops = [.. loops.Order.Select(index => RemapLoop(Loops[index], mapVertex, mapEdge))],
            Faces = [.. faces.Order.Select(index => RemapFace(Faces[index], mapLoop))],
            Shells = [.. shells.Order.Select(index => RemapShell(Shells[index], mapVertex, mapFace, mapEdge))],
            Regions = [.. regions.Select(region => RemapRegion(region, mapShell))],
        };
        return (result.ReanchorRadialUses(), faces.Order, edges.Order, vertices.Order);
    }

    private static EdgeRecord RemapEdge(EdgeRecord edge, Func<int, int> vertex, Func<int, int> face) => edge with
    {
        StartVertex = MapNullable(edge.StartVertex, vertex),
        EndVertex = MapNullable(edge.EndVertex, vertex),
        Uses = edge.Uses?.Select(use => use with { Face = face(use.Face) }).Where(use => use.Face >= 0).ToImmutableArray(),
    };

    private static LoopRecord RemapLoop(LoopRecord loop, Func<int, int> vertex, Func<int, int> edge) => loop with
    {
        Vertex = MapNullable(loop.Vertex, vertex),
        Trims = [.. loop.Trims.Select(trim => trim with
        {
            Edge = MapNullable(trim.Edge, edge),
            SingularVertex = MapNullable(trim.SingularVertex, vertex),
        })],
    };

    private static FaceRecord RemapFace(FaceRecord face, Func<int, int> loop) => face with { Loops = [.. face.Loops.Select(loop)] };

    private static ShellRecord RemapShell(ShellRecord shell, Func<int, int> vertex, Func<int, int> face, Func<int, int> edge) => shell with
    {
        Vertex = MapNullable(shell.Vertex, vertex),
        Faces = [.. shell.Faces.Select(side => side with { Face = face(side.Face) })],
        WireEdges = [.. shell.WireEdges.Select(edge)],
    };

    private static RegionRecord RemapRegion(RegionRecord region, Func<int, int> shell) => region with
    {
        Shells = [.. region.Shells.Select(use => use with { Shell = shell(use.Shell) })],
    };

    private static int? MapNullable(int? index, Func<int, int> map) => index is { } value ? map(value) : null;

    private sealed class TopologyOrder(int count)
    {
        private readonly int[] _indices = new int[count];

        internal List<int> Order { get; } = new(count);

        internal bool Visit(int index)
        {
            if (_indices[index] != 0)
                return false;
            Order.Add(index);
            _indices[index] = Order.Count;
            return true;
        }

        internal void Visit(int? index)
        {
            if (index.HasValue)
                Visit(index.Value);
        }

        internal int Map(int index) => _indices[index] - 1;


        internal void Finish()
        {
            for (var index = 0; index < _indices.Length; index++)
                Visit(index);
        }
    }
}
