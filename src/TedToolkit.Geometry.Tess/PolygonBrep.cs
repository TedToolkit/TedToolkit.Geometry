// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the incidence and copy topology in query/poly.rs and query/poly/copy.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>A polygon face with an outer loop, optional holes, and an owning shell.</summary>
/// <param name="Loops">The ordered vertex indices, with the outer loop first. Each loop closes back to its first vertex.</param>
/// <param name="Shell">The owning shell index in the polygonal B-rep.</param>
/// <param name="SourceFace">An optional index of an originating face in an external model.</param>
/// <param name="Tolerance">The finite nonnegative planarity and boundary tolerance for geometric queries.</param>
public readonly record struct PolygonBrepFace(ImmutableArray<ImmutableArray<int>> Loops, int Shell = 0,
    int? SourceFace = null, double Tolerance = 1e-5);

/// <summary>An undirected indexed polygon edge, ordered by its two vertex indices.</summary>
public readonly record struct PolygonBrepEdge(int FirstVertex, int SecondVertex);

/// <summary>A directed occurrence of a polygon edge in one face loop.</summary>
/// <param name="Edge">The corresponding undirected edge index.</param>
/// <param name="Face">The owning face index.</param>
/// <param name="Loop">The loop index within the face.</param>
/// <param name="StartVertex">The start vertex index of this occurrence.</param>
/// <param name="EndVertex">The end vertex index of this occurrence.</param>
/// <param name="NextInLoop">The zero-based index of the following occurrence in the global edge-use array.</param>
/// <param name="PreviousInLoop">The zero-based index of the preceding occurrence in the global edge-use array.</param>
/// <param name="NextRadial">The next occurrence in the radial cycle, or null for a boundary edge.</param>
/// <param name="PreviousRadial">The preceding occurrence in the radial cycle, or null for a boundary edge.</param>
public readonly record struct PolygonBrepEdgeUse(int Edge, int Face, int Loop, int StartVertex, int EndVertex,
    int NextInLoop, int PreviousInLoop, int? NextRadial, int? PreviousRadial);

/// <summary>An immutable polygonal boundary representation with indexed loops, shells, regions, and radial incidence.</summary>
public sealed partial class PolygonBrep
{
    private readonly ImmutableArray<ImmutableArray<int>> _edgeRings;
    private readonly ImmutableArray<ImmutableArray<int>> _outgoingUses;
    private readonly ImmutableArray<ImmutableArray<int>> _shellFaces;
    private readonly ImmutableArray<ImmutableArray<int>> _regionShells;
    private readonly ImmutableArray<ImmutableArray<(int Start, int Length)>> _loopRanges;

    /// <summary>Builds closed polygon loops and their incidence from shared vertex indices.</summary>
    /// <param name="vertices">The finite vertices in topology order. Equal coordinates keep their separate indices.</param>
    /// <param name="faces">The polygon faces in topology order. The outer loop supplies each face's winding.</param>
    /// <param name="regionCount">The number of region indices available to the shells.</param>
    /// <param name="shellRegions">One region index per shell. The default supplies one shell in region zero when a region exists.</param>
    /// <param name="radialOrders">Optional cyclic orders of the edge-use indices for individual shared edges.
    /// Omitted edges use face, loop, then vertex order.</param>
    /// <remarks>Edge-use indices enumerate the faces, their loops, and the vertices of each loop in order.
    /// A radial order must list every occurrence of the same undirected edge exactly once. Geometry is checked
    /// when a query needs a planar polygon, so topology inspection is available independently.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The region count is negative.</exception>
    /// <exception cref="ArgumentException">An array is uninitialized or contains invalid coordinates, indices, loops, or radial orders.</exception>
    public PolygonBrep(ImmutableArray<Point3d> vertices, ImmutableArray<PolygonBrepFace> faces, int regionCount = 1,
        ImmutableArray<int> shellRegions = default, ImmutableArray<ImmutableArray<int>> radialOrders = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(regionCount);
        if (vertices.IsDefault || vertices.Any(point => !point.IsFinite))
            throw new ArgumentException("The vertex array must contain only finite positions.", nameof(vertices));
        if (faces.IsDefault)
            throw new ArgumentException("The face array must be initialized.", nameof(faces));
        if (shellRegions.IsDefault)
            shellRegions = regionCount == 0 ? [] : [0];
        if (shellRegions.Any(region => (uint)region >= (uint)regionCount))
            throw new ArgumentException("A shell refers to a missing region.", nameof(shellRegions));
        Vertices = vertices;
        VertexTolerances = ImmutableArray.Create(new double[vertices.Length]);
        Faces = faces;
        ShellRegions = shellRegions;

        var edgeIndices = new Dictionary<PolygonBrepEdge, int>();
        var edges = new List<PolygonBrepEdge>();
        var uses = new List<PolygonBrepEdgeUse>();
        var rings = new List<List<int>>();
        var loopRanges = ImmutableArray.CreateBuilder<ImmutableArray<(int, int)>>(faces.Length);
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            if ((uint)face.Shell >= (uint)shellRegions.Length || face.SourceFace is < 0 ||
                !(face.Tolerance >= 0 && double.IsFinite(face.Tolerance)) || face.Loops.IsDefaultOrEmpty)
                throw new ArgumentException("A polygon face must have an outer loop, a shell, and valid metadata.", nameof(faces));
            var ranges = ImmutableArray.CreateBuilder<(int, int)>(face.Loops.Length);
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var loop = face.Loops[j];
                if (loop.IsDefaultOrEmpty || loop.Length < 3)
                    throw new ArgumentException("Each loop needs at least three indexed vertices.", nameof(faces));
                var start = uses.Count;
                ranges.Add((start, loop.Length));
                for (var k = 0; k < loop.Length; k++)
                {
                    var next = (k + 1) % loop.Length;
                    var previous = k == 0 ? loop.Length - 1 : k - 1;
                    var a = loop[k];
                    var b = loop[next];
                    if ((uint)a >= (uint)vertices.Length || (uint)b >= (uint)vertices.Length || a == b)
                        throw new ArgumentException("Every boundary edge must connect distinct vertex indices.", nameof(faces));
                    var key = new PolygonBrepEdge(Math.Min(a, b), Math.Max(a, b));
                    if (!edgeIndices.TryGetValue(key, out var edge))
                    {
                        edge = edges.Count;
                        edgeIndices.Add(key, edge);
                        edges.Add(key);
                        rings.Add([]);
                    }
                    rings[edge].Add(uses.Count);
                    uses.Add(new(edge, i, j, a, b, start + next, start + previous, null, null));
                }
            }
            loopRanges.Add(ranges.MoveToImmutable());
        }

        var cycles = rings.Select(static ring => ring.ToImmutableArray()).ToArray();
        if (!radialOrders.IsDefaultOrEmpty)
        {
            var supplied = new HashSet<int>();
            foreach (var order in radialOrders)
            {
                if (order.IsDefaultOrEmpty || order.Any(index => (uint)index >= (uint)uses.Count))
                    throw new ArgumentException("A radial order refers to a missing edge use.", nameof(radialOrders));
                var edge = uses[order[0]].Edge;
                if (!supplied.Add(edge) || order.Length != cycles[edge].Length ||
                    order.Distinct().Count() != order.Length || order.Any(index => uses[index].Edge != edge))
                    throw new ArgumentException("A radial order must contain every occurrence of one edge exactly once.", nameof(radialOrders));
                cycles[edge] = order;
            }
        }
        foreach (var cycle in cycles)
            for (var i = 0; cycle.Length > 1 && i < cycle.Length; i++)
            {
                var index = cycle[i];
                uses[index] = uses[index] with
                {
                    NextRadial = cycle[(i + 1) % cycle.Length],
                    PreviousRadial = cycle[i == 0 ? cycle.Length - 1 : i - 1],
                };
            }

        Edges = edges.ToImmutableArray();
        EdgeUses = uses.ToImmutableArray();
        EdgeUseTolerances = ImmutableArray.Create(new double[uses.Count]);
        _edgeRings = cycles.ToImmutableArray();
        _loopRanges = loopRanges.MoveToImmutable();
        _outgoingUses = Group(vertices.Length, EdgeUses.Select((use, index) => (use.StartVertex, index)));
        _shellFaces = Group(shellRegions.Length, Faces.Select((face, index) => (face.Shell, index)));
        _regionShells = Group(regionCount, ShellRegions.Select((region, index) => (region, index)));
    }

    private PolygonBrep(PolygonBrep source, ImmutableArray<Point3d> vertices, ImmutableArray<PolygonBrepFace> faces,
        ImmutableArray<double> vertexTolerances, CompositeFaces composites, ImmutableArray<double> edgeUseTolerances = default,
        CornerGeometry? cornerGeometry = null)
    {
        Vertices = vertices;
        VertexTolerances = vertexTolerances;
        Faces = faces;
        ShellRegions = source.ShellRegions;
        Edges = source.Edges;
        EdgeUses = source.EdgeUses;
        EdgeUseTolerances = edgeUseTolerances.IsDefault ? source.EdgeUseTolerances : edgeUseTolerances;
        _edgeRings = source._edgeRings;
        _outgoingUses = source._outgoingUses;
        _shellFaces = source._shellFaces;
        _regionShells = source._regionShells;
        _loopRanges = source._loopRanges;
        _composites = composites;
        _cornerGeometry = cornerGeometry ?? source._cornerGeometry;
    }

    /// <summary>Gets the polygon vertices in topology order.</summary>
    public ImmutableArray<Point3d> Vertices { get; }

    /// <summary>Gets each vertex's geometric tolerance in vertex order, initially zero.</summary>
    public ImmutableArray<double> VertexTolerances { get; }

    /// <summary>Creates a snapshot with the specified geometric vertex tolerances.</summary>
    /// <param name="tolerances">One finite nonnegative tolerance per vertex, in vertex order.</param>
    /// <exception cref="ArgumentException">The array is uninitialized or contains an invalid number or count of entries.</exception>
    public PolygonBrep WithVertexTolerances(ImmutableArray<double> tolerances)
    {
        if (tolerances.IsDefault || tolerances.Length != Vertices.Length ||
            tolerances.Any(static value => !(value >= 0 && double.IsFinite(value))))
            throw new ArgumentException("Supply one finite nonnegative tolerance per vertex.", nameof(tolerances));
        return new(this, Vertices, Faces, tolerances, _composites);
    }

    /// <summary>Gets the polygon faces in topology order.</summary>
    public ImmutableArray<PolygonBrepFace> Faces { get; }

    /// <summary>Gets the owning region index of each shell.</summary>
    public ImmutableArray<int> ShellRegions { get; }

    /// <summary>Gets the undirected edges in order of first occurrence.</summary>
    public ImmutableArray<PolygonBrepEdge> Edges { get; }

    /// <summary>Gets the directed occurrences in face and loop order.</summary>
    public ImmutableArray<PolygonBrepEdgeUse> EdgeUses { get; }

    /// <summary>Gets the geometric tolerance of each directed edge occurrence, initially zero.</summary>
    public ImmutableArray<double> EdgeUseTolerances { get; }

    /// <summary>Creates a snapshot with the specified geometric edge-use tolerances.</summary>
    /// <param name="tolerances">One finite nonnegative tolerance per directed edge occurrence, in edge-use order.</param>
    /// <exception cref="ArgumentException">The array is uninitialized or contains an invalid number or count of entries.</exception>
    public PolygonBrep WithEdgeUseTolerances(ImmutableArray<double> tolerances)
    {
        if (tolerances.IsDefault || tolerances.Length != EdgeUses.Length ||
            tolerances.Any(static value => !(value >= 0 && double.IsFinite(value))))
            throw new ArgumentException("Supply one finite nonnegative tolerance per edge use.", nameof(tolerances));
        return new(this, Vertices, Faces, VertexTolerances, _composites, tolerances);
    }

    /// <summary>Gets the number of regions, including any with no shells.</summary>
    public int RegionCount => _regionShells.Length;

    /// <summary>Gets whether all undirected edges have exactly two incident occurrences.</summary>
    /// <remarks>This is an edge-incidence check. An empty boundary satisfies it.</remarks>
    public bool IsManifoldSolid => _edgeRings.All(static ring => ring.Length == 2);

    /// <summary>Creates an equivalent independent snapshot using the immutable geometry and incidence of this one.</summary>
    public PolygonBrep Copy() => new(this, Vertices, Faces, VertexTolerances, _composites);

    /// <summary>Gets the global edge-use indices of the radial cycle over an undirected edge.</summary>
    public ReadOnlySpan<int> GetRadialEdgeUses(int edge) => ReadGroup(_edgeRings, edge, nameof(edge));

    /// <summary>Gets the global edge-use indices that start at a vertex, in face and loop order.</summary>
    public ReadOnlySpan<int> GetOutgoingEdgeUses(int vertex) => ReadGroup(_outgoingUses, vertex, nameof(vertex));

    /// <summary>Gets the face-loop occurrences that start or end at a vertex.</summary>
    /// <param name="vertex">The zero-based vertex index.</param>
    /// <returns>The global edge-use indices, or an empty array for an isolated vertex.</returns>
    /// <remarks>Visits outgoing occurrences in reverse face and loop order, beginning with the last
    /// outgoing use. Each outgoing occurrence is followed by its incoming predecessor in the same loop.
    /// Distinct occurrences of a shared undirected edge are retained.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex index is outside the body.</exception>
    public ImmutableArray<int> GetIncidentEdgeUses(int vertex)
    {
        var outgoing = GetOutgoingEdgeUses(vertex);
        if (outgoing.IsEmpty)
            return [];

        var incident = ImmutableArray.CreateBuilder<int>(2 * outgoing.Length);
        for (var i = outgoing.Length - 1; i >= 0; i--)
        {
            var index = outgoing[i];
            incident.Add(index);
            incident.Add(EdgeUses[index].PreviousInLoop);
        }
        return incident.MoveToImmutable();
    }

    /// <summary>Gets the face indices in a shell in face order.</summary>
    public ReadOnlySpan<int> GetShellFaces(int shell) => ReadGroup(_shellFaces, shell, nameof(shell));

    /// <summary>Gets the shell indices in a region in shell order.</summary>
    public ReadOnlySpan<int> GetRegionShells(int region) => ReadGroup(_regionShells, region, nameof(region));

    /// <summary>Gets the occurrences of a loop in its traversal order.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The face or loop index is invalid.</exception>
    public ReadOnlySpan<PolygonBrepEdgeUse> GetLoopEdgeUses(int face, int loop)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        RequireIndex(loop, _loopRanges[face].Length, nameof(loop));
        var (start, length) = _loopRanges[face][loop];
        return EdgeUses.AsSpan(start, length);
    }

    private static ImmutableArray<ImmutableArray<int>> Group(int count, IEnumerable<(int Owner, int Index)> indices)
    {
        var groups = indices.ToLookup(static item => item.Owner, static item => item.Index);
        var result = ImmutableArray.CreateBuilder<ImmutableArray<int>>(count);
        for (var i = 0; i < count; i++)
            result.Add(groups[i].ToImmutableArray());
        return result.MoveToImmutable();
    }

    private static ReadOnlySpan<int> ReadGroup(ImmutableArray<ImmutableArray<int>> groups, int index, string name)
    {
        RequireIndex(index, groups.Length, name);
        return groups[index].AsSpan();
    }

    private static void RequireIndex(int index, int count, string name)
    {
        if ((uint)index >= (uint)count)
            throw new ArgumentOutOfRangeException(name);
    }
}
