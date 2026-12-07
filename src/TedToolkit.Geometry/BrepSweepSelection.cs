namespace TedToolkit.Geometry;

/// <summary>A face, edge, and vertex selection bound to one immutable B-rep snapshot.</summary>
public sealed class BrepSweepSelection
{
    private readonly BrepFaceId[] _faces;
    private readonly BrepEdgeId[] _edges;
    private readonly BrepVertexId[] _vertices;

    /// <summary>Captures the selected topology in its owning snapshot.</summary>
    /// <param name="source">The snapshot that owns the IDs.</param>
    /// <param name="faces">The faces to sweep to regions.</param>
    /// <param name="edges">The edges to sweep to faces.</param>
    /// <param name="vertices">The vertices to sweep to edges.</param>
    /// <remarks>Duplicate IDs are combined. An empty selection produces the original snapshot when swept.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">An ID is outside the source snapshot.</exception>
    public BrepSweepSelection(Brep source, ReadOnlySpan<BrepFaceId> faces = default,
        ReadOnlySpan<BrepEdgeId> edges = default, ReadOnlySpan<BrepVertexId> vertices = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        foreach (var id in faces)
            if ((uint)id.Index >= (uint)source.Faces.Length)
                throw new ArgumentException("A face is outside the source snapshot.", nameof(faces));
        foreach (var id in edges)
            if ((uint)id.Index >= (uint)source.Edges.Length)
                throw new ArgumentException("An edge is outside the source snapshot.", nameof(edges));
        foreach (var id in vertices)
            if ((uint)id.Index >= (uint)source.Vertices.Length)
                throw new ArgumentException("A vertex is outside the source snapshot.", nameof(vertices));

        Source = source;
        _faces = faces.ToArray().Distinct().ToArray();
        _edges = edges.ToArray().Distinct().ToArray();
        _vertices = vertices.ToArray().Distinct().ToArray();
    }

    /// <summary>Gets the snapshot that owns the selected topology.</summary>
    public Brep Source { get; }

    /// <summary>Gets the selected face IDs.</summary>
    public ReadOnlySpan<BrepFaceId> Faces => _faces;

    /// <summary>Gets the selected edge IDs.</summary>
    public ReadOnlySpan<BrepEdgeId> Edges => _edges;

    /// <summary>Gets the selected vertex IDs.</summary>
    public ReadOnlySpan<BrepVertexId> Vertices => _vertices;
}
