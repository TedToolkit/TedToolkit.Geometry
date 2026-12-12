namespace TedToolkit.Geometry;

/// <summary>An immutable boundary representation with shared geometry and oriented topology.</summary>
/// <remarks>Topology IDs designate entries in the snapshot that produced them. An edge can be shared by several oriented uses.</remarks>
public sealed partial class Brep
{
    /// <summary>The default model-space tolerance of a new body.</summary>
    public const double DefaultTolerance = 1e-5;

    private readonly BrepVertex[] _vertices;
    private readonly BrepEdge[] _edges;
    private readonly BrepLoop[] _loops;
    private readonly BrepFace[] _faces;
    private readonly BrepShell[] _shells;
    private readonly BrepRegion[] _regions;

    internal Brep(BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, BrepFace[] faces, BrepShell[] shells, BrepRegion[] regions)
        : this(vertices, edges, loops, faces, shells, regions, DefaultTolerance) { }

    internal Brep(BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, BrepFace[] faces, BrepShell[] shells, BrepRegion[] regions,
        double tolerance)
        : this(vertices, edges, loops, faces, shells, regions, null, tolerance: tolerance) { }

    internal Brep(BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, BrepFace[] faces, BrepShell[] shells, BrepRegion[] regions,
        BrepEdgeUseReference[]?[]? authoredRadialUses, bool reverseRadialUses = false, double tolerance = DefaultTolerance)
    {
        _vertices = vertices;
        _edges = edges;
        _loops = loops;
        _faces = faces;
        _shells = shells;
        _regions = regions;
        Tolerance = tolerance;
        _authoredRadialUses = reverseRadialUses && authoredRadialUses is not null
            ? ReflectRadialUses(authoredRadialUses)
            : authoredRadialUses;
    }

    /// <summary>Gets the vertices in vertex-ID order.</summary>
    public ReadOnlySpan<BrepVertex> Vertices => _vertices;

    /// <summary>Gets the edges in edge-ID order.</summary>
    public ReadOnlySpan<BrepEdge> Edges => _edges;

    /// <summary>Gets the loops in loop-ID order.</summary>
    public ReadOnlySpan<BrepLoop> Loops => _loops;

    /// <summary>Gets the faces in face-ID order.</summary>
    public ReadOnlySpan<BrepFace> Faces => _faces;

    /// <summary>Gets the shells in shell-ID order.</summary>
    public ReadOnlySpan<BrepShell> Shells => _shells;

    /// <summary>Gets the regions in region-ID order.</summary>
    public ReadOnlySpan<BrepRegion> Regions => _regions;

    /// <summary>Gets the body's tolerance in model units, independent of individual edge and vertex tolerances.</summary>
    public double Tolerance { get; }

    /// <summary>Creates a snapshot with the supplied body tolerance.</summary>
    /// <param name="tolerance">The finite nonnegative tolerance in model units.</param>
    /// <returns>The snapshot with the supplied body tolerance and the same topology IDs.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public Brep WithTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return tolerance == Tolerance ? this :
            new(_vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: tolerance)
            {
                SweepRecordFaceOrder = SweepRecordFaceOrder,
                SweepRecordScalePlaneCharts = SweepRecordScalePlaneCharts,
                NativeSweepRadialStarts = NativeSweepRadialStarts,
            };
    }

    /// <summary>Counts the material regions and enclosed voids in this snapshot.</summary>
    /// <returns>The number of solid regions and the number of bounded void regions.</returns>
    /// <remarks>Counts come from the topology's region flags and exclude the unbounded exterior.
    /// A solid nested inside a cavity contributes its own solid region.</remarks>
    public (int SolidCount, int VoidCount) GetMaterialCensus()
    {
        var solids = 0;
        var voids = 0;
        foreach (var region in _regions)
        {
            if (!region.IsVoid)
                solids++;
            else if (!region.IsExterior)
                voids++;
        }
        return (solids, voids);
    }

    /// <summary>Gets whether the topology bounds a solid with manifold edges.</summary>
    /// <remarks>A manifold solid has at least two regions, including a material region, no isolated vertices, and four loop edge uses per edge.
    /// A seam can have two uses on each side of the same face. This criterion concerns topology. Geometric singularities
    /// and self-intersections require separate geometric checks.</remarks>
    public bool IsManifoldSolid => _regions.Length >= 2 && GetMaterialCensus().SolidCount > 0 && IsClosedManifold;

    private bool[] ReadAttachedVertices()
    {
        var attached = new bool[_vertices.Length];
        foreach (var edge in _edges)
        {
            if (edge.StartVertex is { } start)
                attached[start.Index] = true;
            if (edge.EndVertex is { } end)
                attached[end.Index] = true;
        }
        foreach (var face in _faces)
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                if (loop.Vertex is { } point)
                    attached[point.Index] = true;
                for (var i = 0; i < loop.TrimCount; i++)
                    if (loop.GetTrim(i).SingularVertex is { } vertex)
                        attached[vertex.Index] = true;
            }
        return attached;
    }

    /// <summary>Resolves a vertex ID in this snapshot.</summary>
    public BrepVertex GetVertex(BrepVertexId id) => _vertices[id.Index];

    /// <summary>Measures the distance from a vertex to a point and certifies its rounding error.</summary>
    /// <param name="vertex">The vertex ID in this snapshot.</param>
    /// <param name="point">The spatial point to measure from the vertex.</param>
    /// <param name="distance">The rounded distance and absolute error bound on success.</param>
    /// <returns>True when the distance and its error bound are finite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID is invalid.</exception>
    public bool TryGetVertexDistance(BrepVertexId vertex, Point3d point, out DistanceWithError distance)
    {
        if ((uint)vertex.Index >= _vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        return GetVertex(vertex).Point.TryGetDistance(point, out distance);
    }

    /// <summary>Resolves an edge ID in this snapshot.</summary>
    public BrepEdge GetEdge(BrepEdgeId id) => _edges[id.Index];

    /// <summary>Resolves a loop ID in this snapshot.</summary>
    public BrepLoop GetLoop(BrepLoopId id) => _loops[id.Index];

    /// <summary>Resolves a face ID in this snapshot.</summary>
    public BrepFace GetFace(BrepFaceId id) => _faces[id.Index];

    /// <summary>Resolves a shell ID in this snapshot.</summary>
    public BrepShell GetShell(BrepShellId id) => _shells[id.Index];

    /// <summary>Resolves a region ID in this snapshot.</summary>
    public BrepRegion GetRegion(BrepRegionId id) => _regions[id.Index];

    /// <summary>Reads an edge use in the traversal order of the specified face side.</summary>
    /// <param name="faceUse">The face and its orientation.</param>
    /// <param name="loop">A loop of the face.</param>
    /// <param name="index">The zero-based position in that side's traversal.</param>
    /// <exception cref="ArgumentException">The loop is outside the supplied face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The traversal index is outside the loop.</exception>
    public BrepEdgeUse GetLoopEdgeUse(BrepFaceUse faceUse, BrepLoopId loop, int index)
    {
        var edges = GetFaceLoop(faceUse, loop).Edges;
        if ((uint)index >= edges.Length)
            throw new ArgumentOutOfRangeException(nameof(index));
        if (!faceUse.IsReversed)
            return edges[index];
        var edge = edges[edges.Length - 1 - index];
        return edge with { IsReversed = !edge.IsReversed };
    }

    /// <summary>Reads a UV trim in the traversal order of the specified face side, including a trim collapsed to a vertex.</summary>
    /// <param name="faceUse">The face and its orientation.</param>
    /// <param name="loop">A loop of the face.</param>
    /// <param name="index">The zero-based position among the UV trims of that side.</param>
    /// <returns>The directed UV trim and its associated spatial entity.</returns>
    /// <exception cref="ArgumentException">The loop is outside the supplied face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The traversal index is outside the loop.</exception>
    public BrepTrim GetLoopTrim(BrepFaceUse faceUse, BrepLoopId loop, int index)
    {
        var boundary = GetFaceLoop(faceUse, loop);
        if ((uint)index >= boundary.TrimCount)
            throw new ArgumentOutOfRangeException(nameof(index));
        return ReadDirectedLoopTrim(boundary, index, faceUse.IsReversed);
    }

    private static BrepTrim ReadDirectedLoopTrim(BrepLoop boundary, int index, bool reversed)
    {
        if (!reversed)
            return boundary.GetTrim(index);
        var trim = boundary.GetTrim(boundary.TrimCount - 1 - index);
        return trim with { IsReversed = !trim.IsReversed };
    }

    /// <summary>Evaluates a point along the directed spatial edge use.</summary>
    /// <param name="use">The oriented edge use in this snapshot.</param>
    /// <param name="fraction">A normalized position from the use's start at zero to its end at one.</param>
    /// <exception cref="ArgumentOutOfRangeException">The fraction is outside the unit interval.</exception>
    public Point3d EvaluateEdgeUse(BrepEdgeUse use, double fraction)
    {
        var parameter = DirectedFraction(use.IsReversed, fraction);
        var edge = GetEdge(use.Edge);
        return edge.Curve.Evaluate(edge.Interval.Evaluate(parameter), EdgeUseEvaluationSide(parameter));
    }

    /// <summary>Evaluates the directed edge use in the face's UV coordinates.</summary>
    /// <param name="use">The oriented edge use.</param>
    /// <param name="fraction">A normalized position from the use's start at zero to its end at one.</param>
    /// <exception cref="ArgumentException">The edge use has no parameter curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fraction is outside the unit interval.</exception>
    public Point2d EvaluateParameterCurve(BrepEdgeUse use, double fraction)
    {
        var parameter = DirectedFraction(use.IsReversed, fraction);
        var curve = use.ParameterCurve ?? throw new ArgumentException("The edge use has no parameter curve.", nameof(use));
        return EvaluateUv(curve, parameter);
    }

    /// <summary>Evaluates a directed UV trim, including a span that collapses to a vertex in model space.</summary>
    /// <param name="trim">The oriented trim from a face loop.</param>
    /// <param name="fraction">The normalized position along the trim, from zero at its start to one at its end.</param>
    /// <returns>The UV coordinates of the sampled boundary point.</returns>
    /// <exception cref="ArgumentException">The trim has no parameter curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fraction is outside the unit interval.</exception>
    public Point2d EvaluateParameterTrim(BrepTrim trim, double fraction)
    {
        var curve = trim.ParameterCurve ?? throw new ArgumentException("The trim has no parameter curve.", nameof(trim));
        return EvaluateUv(curve, DirectedFraction(trim.IsReversed, fraction));
    }

    private BrepLoop GetFaceLoop(BrepFaceUse faceUse, BrepLoopId loop)
    {
        if (!GetFace(faceUse.Face).Loops.Contains(loop))
            throw new ArgumentException("The loop belongs to a different face.", nameof(loop));
        return GetLoop(loop);
    }

    private static Point2d EvaluateUv(ICurve3d curve, double parameter)
    {
        var t = double.Lerp(curve.DomainStart, curve.DomainEnd, parameter);
        var side = EdgeUseEvaluationSide(parameter);
        if (curve is ICurve2d uv)
            return uv.Evaluate(t, side);
        var point = curve.Evaluate(t, side);
        return new(point.X, point.Y);
    }

    private static double DirectedFraction(bool reversed, double fraction)
    {
        if (!(fraction >= 0 && fraction <= 1))
            throw new ArgumentOutOfRangeException(nameof(fraction));
        return reversed ? 1 - fraction : fraction;
    }
}
