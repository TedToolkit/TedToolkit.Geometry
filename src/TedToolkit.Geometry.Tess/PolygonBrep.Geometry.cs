// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the planar polygon queries in query/poly.rs and reuses the constrained planar triangulator.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public sealed partial class PolygonBrep
{
    /// <summary>Gets the coordinate bounds of the polygon vertices, including any unreferenced vertices.</summary>
    public Bounds3d GetBounds()
    {
        var bounds = Bounds3d.Empty;
        foreach (var vertex in Vertices)
            bounds = bounds.Include(vertex);
        return bounds;
    }

    /// <summary>Gets the union of the tolerance-expanded bounds of all vertices.</summary>
    /// <remarks>Vertices with no incident faces still contribute to the enclosure.</remarks>
    public Bounds3d GetBoundsWithVertexTolerances()
    {
        var bounds = Bounds3d.Empty;
        for (var vertex = 0; vertex < Vertices.Length; vertex++)
            bounds = bounds.Union(GetVertexBounds(vertex));
        return bounds;
    }

    /// <summary>Gets the arithmetic mean of all stored vertices, each counted once.</summary>
    /// <returns>False for an empty set or an unrepresentable centroid.</returns>
    public bool TryGetVertexCentroid(out Point3d centroid)
    {
        centroid = default;
        return !Vertices.IsEmpty && PointSetFitting.TryGetCentroid(Vertices.AsSpan(), out centroid);
    }

    /// <summary>Fits axis-aligned and oriented enclosures to the stored vertex positions.</summary>
    /// <param name="bounds">The coordinate bounds, refined box, and vertex centroid on success.</param>
    /// <param name="thirdAxis">An optional finite nonzero direction fixing the third axis of the oriented box.</param>
    /// <remarks>Every stored vertex contributes. Vertex tolerances do not pad the point-set enclosures.</remarks>
    /// <returns>False when a supplied direction is invalid or the enclosure cannot be computed.</returns>
    public bool TryGetOrientedBounds(out PointSetBounds3d bounds, Vector3d? thirdAxis = null) =>
        PointSetFitting.TryGetOrientedBounds(Vertices.AsSpan(), 0, out bounds, thirdAxis);

    /// <summary>Gets the union of the endpoint bounds of an undirected edge, including vertex tolerances.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The edge index is invalid.</exception>
    public Bounds3d GetEdgeBounds(int edge)
    {
        RequireIndex(edge, Edges.Length, nameof(edge));
        var value = Edges[edge];
        return GetVertexBounds(value.FirstVertex).Union(GetVertexBounds(value.SecondVertex));
    }

    /// <summary>Gets whether the endpoints of the directed edge lie in world XY.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The edge-use index is invalid.</exception>
    public bool IsEdgeUseInXY(int edgeUse)
    {
        RequireIndex(edgeUse, EdgeUses.Length, nameof(edgeUse));
        var use = EdgeUses[edgeUse];
        return Vertices[use.StartVertex].Z == 0 && Vertices[use.EndVertex].Z == 0;
    }

    /// <summary>Tests whether the spatial chord of a directed edge is within the intersection tolerance.</summary>
    /// <param name="edgeUse">The directed edge-use index.</param>
    /// <param name="tolerance">An explicit finite nonnegative tolerance. By default the larger of twice the edge-use
    /// tolerance and the sum of endpoint tolerances is used.</param>
    /// <exception cref="ArgumentOutOfRangeException">The edge-use index or tolerance is invalid.</exception>
    public bool IsEdgeUseDegenerate(int edgeUse, double? tolerance = null)
    {
        var threshold = GetEdgeUseIntersectionTolerance(edgeUse, tolerance);
        var use = EdgeUses[edgeUse];
        return AreWithinTolerance(Vertices[use.StartVertex], Vertices[use.EndVertex], threshold);
    }

    /// <summary>Gets the coordinate bounds of a vertex expanded by its tolerance.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The vertex index is invalid.</exception>
    public Bounds3d GetVertexBounds(int vertex)
    {
        RequireIndex(vertex, Vertices.Length, nameof(vertex));
        var point = Vertices[vertex];
        return new Bounds3d(point, point).Expand(VertexTolerances[vertex]);
    }

    /// <summary>Gets the bounds of all boundary vertices of the specified face, including their tolerances.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    public Bounds3d GetFaceBounds(int face)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        var bounds = Bounds3d.Empty;
        foreach (var loop in Faces[face].Loops)
            foreach (var vertex in loop)
                bounds = bounds.Union(GetVertexBounds(vertex));
        return bounds;
    }

    /// <summary>Fits a bounding sphere centered at the mean of the face's loop vertex occurrences.</summary>
    /// <remarks>The radius is the greatest distance from the center to a loop vertex plus the largest loop vertex tolerance.</remarks>
    /// <returns>True when the bounding sphere has a finite center and radius.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    public bool TryGetFaceSphereBound(int face, out Sphere3d sphere)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        return TryGetSphereBound([face], out sphere);
    }

    private bool TryGetSphereBound(ReadOnlySpan<int> faces, out Sphere3d sphere)
    {
        sphere = default;
        if (faces.IsEmpty)
            return false;

        var origin = ScaledVector3d.From(Vertices[Faces[faces[0]].Loops[0][0]].OffsetFrom(default));
        var sum = default(ScaledVector3d);
        var count = 0L;
        var tolerance = 0d;
        foreach (var face in faces)
            foreach (var loop in Faces[face].Loops)
                foreach (var vertex in loop)
                {
                    sum = sum.Add(ScaledVector3d.From(Vertices[vertex].OffsetFrom(default)).Subtract(origin));
                    tolerance = Math.Max(tolerance, VertexTolerances[vertex]);
                    count++;
                }

        var center = origin.Add(sum.Scale(ScaledNumber.From(1d / count))).ToVector();
        if (!center.IsFinite)
            return false;
        var roundedCenter = ScaledVector3d.From(center);
        var radius = 0d;
        foreach (var face in faces)
            foreach (var loop in Faces[face].Loops)
                foreach (var vertex in loop)
                {
                    var offset = ScaledVector3d.From(Vertices[vertex].OffsetFrom(default)).Subtract(roundedCenter);
                    radius = Math.Max(radius, offset.Length.ToDouble());
                }

        radius += tolerance;
        if (!double.IsFinite(radius))
            return false;
        sphere = new(new Point3d(center.X, center.Y, center.Z), radius);
        return true;
    }

    /// <summary>Reads a planar face with its holes and oriented supporting plane.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    /// <exception cref="ArgumentException">A loop has zero area or differs from the plane by more than the face tolerance.</exception>
    public PolygonFace3d GetFaceGeometry(int face)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        var data = Faces[face];
        var outer = ReadLoop(data.Loops[0]);
        var holes = new ReadOnlyMemory<Point3d>[data.Loops.Length - 1];
        for (var i = 0; i < holes.Length; i++)
            holes[i] = ReadLoop(data.Loops[i + 1]);
        return new(outer, holes, data.Tolerance);
    }

    /// <summary>Creates one polygon face per input triangle and retains its source face index and corner normals when provided.</summary>
    /// <param name="mesh">The indexed mesh. Incidence is shared through its existing vertex indices.</param>
    /// <param name="faceTolerance">The finite nonnegative tolerance used for polygon geometry queries.</param>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The mesh arrays or their contents are invalid.</exception>
    public static PolygonBrep FromTriangleMesh(BrepMesh mesh, double faceTolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        if (!(faceTolerance >= 0 && double.IsFinite(faceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(faceTolerance));
        if (mesh.Vertices.IsDefault || mesh.Triangles.IsDefault)
            throw new ArgumentException("The mesh vertex and triangle arrays must be initialized.", nameof(mesh));
        var vertices = mesh.Vertices.Select(static point => new Point3d(point.X, point.Y, point.Z)).ToImmutableArray();
        var faces = mesh.Triangles.Select(triangle => new PolygonBrepFace([[triangle.A, triangle.B, triangle.C]],
            SourceFace: triangle.Face >= 0 ? triangle.Face : null, Tolerance: faceTolerance)).ToImmutableArray();
        var result = new PolygonBrep(vertices, faces);
        if (mesh.CornerNormals.IsDefaultOrEmpty)
            return result;
        if (mesh.CornerNormals.Length != faces.Length)
            throw new ArgumentException("The mesh must supply a normal triple for each triangle.", nameof(mesh));
        var records = ImmutableArray.CreateBuilder<PolygonBrepCornerData>();
        var cornerIndices = ImmutableArray.CreateBuilder<int?>(result.EdgeUses.Length);
        foreach (var corners in mesh.CornerNormals)
        {
            AddNormal(corners.A);
            AddNormal(corners.B);
            AddNormal(corners.C);
        }
        return result.WithCornerData(records.ToImmutable(), cornerIndices.MoveToImmutable());

        void AddNormal(Vector3d? normal)
        {
            cornerIndices.Add(normal.HasValue ? records.Count : null);
            if (normal is { } direction)
                records.Add(new(direction));
        }
    }

    /// <summary>Triangulates simple planar faces with their holes, preserving the polygon vertex and edge indices.</summary>
    /// <remarks>Triangles follow each outer loop's winding. Each triangle refers to its originating face index
    /// when provided, or its polygon face index. Authored corner normals follow their directed loops.
    /// Supply disjoint holes inside their outer loop.</remarks>
    /// <exception cref="ArgumentException">A loop has zero area or is outside the face's planarity tolerance.</exception>
    /// <exception cref="ArithmeticException">A planar face cannot be triangulated with its boundary constraints.</exception>
    public BrepMesh ToTriangleMesh()
    {
        var triangles = ImmutableArray.CreateBuilder<MeshTriangle>();
        var cornerNormals = EdgeUseCornerDataIndices.Any(index => index is { } entry && CornerData[entry].Normal != default)
            ? ImmutableArray.CreateBuilder<MeshTriangleNormals>() : null;
        for (var face = 0; face < Faces.Length; face++)
        {
            var geometry = GetFaceGeometry(face);
            var data = Faces[face];
            var source = data.SourceFace ?? face;
            var firstEdge = _loopRanges[face][0].Start;
            if (data.Loops is [[_, _, _]])
            {
                AddTriangle(firstEdge, firstEdge + 1, firstEdge + 2, source);
                continue;
            }

            var plane = geometry.Plane;
            if (!Frame3d.TryCreateAxes(plane.Normal, null, out _, out var axisX, out var axisY))
                throw new ArithmeticException("The polygon face has no finite parameter frame.");
            var points = new List<Point2d>();
            var loops = new int[data.Loops.Length][];
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = data.Loops[i];
                loops[i] = new int[loop.Length];
                for (var j = 0; j < loop.Length; j++)
                {
                    var vertex = loop[j];
                    var relative = Vertices[vertex].OffsetFrom(plane.Origin);
                    loops[i][j] = points.Count;
                    points.Add(new(relative.Dot(axisX), relative.Dot(axisY)));
                }
            }
            var tessellation = PlanarTriangulation.Triangulate(points, loops);
            if (tessellation is null || tessellation.Length == 0)
                throw new ArithmeticException("The polygon face could not be triangulated with its boundary loops.");
            foreach (var triangle in tessellation)
                AddTriangle(firstEdge + triangle.A, firstEdge + triangle.B, firstEdge + triangle.C, source);
        }
        return new(Vertices.Select(static point => new Coordinate3(point.X, point.Y, point.Z)).ToImmutableArray(),
            triangles.ToImmutable(), Edges.Select(static edge => ImmutableArray.Create(edge.FirstVertex, edge.SecondVertex)).ToImmutableArray())
        {
            TopologicalVertices = Enumerable.Range(0, Vertices.Length).Select(static index => (int?)index).ToImmutableArray(),
            CornerNormals = cornerNormals?.ToImmutable() ?? [],
        };

        void AddTriangle(int a, int b, int c, int source)
        {
            triangles.Add(new(EdgeUses[a].StartVertex, EdgeUses[b].StartVertex, EdgeUses[c].StartVertex, source));
            cornerNormals?.Add(new(CornerNormal(a), CornerNormal(b), CornerNormal(c)));
        }

        Vector3d? CornerNormal(int edgeUse) => EdgeUseCornerDataIndices[edgeUse] is { } index &&
            CornerData[index].Normal.TryNormalizeDirection(out var unit) ? unit : null;
    }

    private Point3d[] ReadLoop(ImmutableArray<int> loop)
    {
        var points = new Point3d[loop.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = Vertices[loop[i]];
        return points;
    }
}
