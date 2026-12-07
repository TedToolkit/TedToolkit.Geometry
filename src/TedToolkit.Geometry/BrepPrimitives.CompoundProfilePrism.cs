namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Unites planar material and extrudes each separated region along the placement normal.</summary>
    /// <param name="regions">Closed profile regions with their holes. Overlapping inputs merge before extrusion.</param>
    /// <param name="frame">The orthonormal placement frame.</param>
    /// <param name="lowerLevel">The signed normal level of the first cap.</param>
    /// <param name="upperLevel">The signed normal level of the last cap, above the first.</param>
    /// <param name="cancellationToken">Cancels region normalization and solid assembly.</param>
    /// <returns>A manifold body retaining every separated material component.</returns>
    /// <exception cref="ArgumentException">No regions were supplied, the profile is invalid, or a cap cannot be placed.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The cap levels are invalid.</exception>
    /// <exception cref="NotSupportedException">The normalized material is empty, touches at a boundary, or cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep CreateCompoundProfilePrism(ReadOnlySpan<PlanarProfileRegion> regions, Frame3d frame, double lowerLevel,
        double upperLevel, CancellationToken cancellationToken = default)
    {
        var pieces = PlanarProfileBoolean.NormalizeForExtrusion(regions, cancellationToken);
        var solids = new List<Brep>(pieces.Length);
        foreach (var region in pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            solids.Add(CreateProfilePrism(region, frame, lowerLevel, upperLevel));
        }
        if (solids.Count == 1)
            return solids[0];

        // The planar check established separation at every level of the prismatic sweep.
        // Append closed components with distinct IDs and a shared exterior region.
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var shells = new List<BrepShell>();
        var material = new List<BrepRegion>();
        var exterior = new List<BrepShellId>();
        foreach (var solid in solids)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (vertexOffset, edgeOffset, loopOffset, faceOffset, shellOffset) =
                (vertices.Count, edges.Count, loops.Count, faces.Count, shells.Count);
            foreach (var vertex in solid.Vertices)
                vertices.Add(vertex);
            foreach (var edge in solid.Edges)
                edges.Add(edge with { StartVertex = VertexId(edge.StartVertex), EndVertex = VertexId(edge.EndVertex) });
            foreach (var loop in solid.Loops)
                loops.Add(new(Enumerable.Range(0, loop.TrimCount).Select(i =>
                {
                    var trim = loop.GetTrim(i);
                    return trim with { Edge = trim.Edge is { } id ? new BrepEdgeId(id.Index + edgeOffset) : null,
                        SingularVertex = VertexId(trim.SingularVertex) };
                }).ToArray(), VertexId(loop.Vertex)));
            foreach (var face in solid.Faces)
                faces.Add(face.WithLoops(face.Loops.ToArray().Select(id => new BrepLoopId(id.Index + loopOffset)).ToArray()));

            var regionMap = new int[solid.Regions.Length];
            for (var i = 0; i < regionMap.Length; i++)
            {
                var region = solid.Regions[i];
                var shellIds = region.Shells.ToArray().Select(id => new BrepShellId(id.Index + shellOffset)).ToArray();
                if (region.IsExterior)
                    exterior.AddRange(shellIds);
                else
                {
                    regionMap[i] = material.Count + 1;
                    material.Add(new(false, shellIds, region.IsVoid));
                }
            }
            foreach (var shell in solid.Shells)
                shells.Add(new(new(regionMap[shell.Region.Index]),
                    shell.Faces.ToArray().Select(use => use with { Face = new(use.Face.Index + faceOffset) }).ToArray()));

            BrepVertexId? VertexId(BrepVertexId? id) => id.HasValue ? new(id.Value.Index + vertexOffset) : null;
        }
        return new([.. vertices], [.. edges], [.. loops], [.. faces], [.. shells], [new(true, [.. exterior]), .. material]);
    }
}
