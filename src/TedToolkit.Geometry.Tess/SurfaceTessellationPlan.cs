// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FacePlan, TessPlan::evaluate and PoleRule in plan.rs, and TessPlan::welded in spec.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>Selects the normal carried by a fixed pole node of an authored face.</summary>
public enum TessellationPoleRule
{
    /// <summary>Uses the normal of the surface at the node.</summary>
    None,
    /// <summary>Uses a directional limit at a pole collapsed along U.</summary>
    LimitAlongU,
    /// <summary>Uses a directional limit at a pole collapsed along V.</summary>
    LimitAlongV,
    /// <summary>Uses the area-weighted normal of the incident facets at this position.</summary>
    Averaged,
}

/// <summary>Represents one vertex in a face's authored chart.</summary>
/// <param name="Parameters">The coordinates in the face's original surface chart.</param>
/// <param name="FixedPosition">An optional spatial witness retained exactly. Required on a face without a surface.</param>
/// <param name="Normal">The optional authored normal for a face without a surface. The default is positive Z.</param>
/// <param name="PoleRule">The normal rule for a fixed vertex on a collapsed surface boundary.</param>
public readonly record struct SurfaceTessellationNode(Point2d Parameters, Point3d? FixedPosition = null,
    Vector3d? Normal = null, TessellationPoleRule PoleRule = TessellationPoleRule.None);

/// <summary>Represents one authored face's surface, nodes, and triangle winding.</summary>
/// <param name="Face">The nonnegative source face index.</param>
/// <param name="Surface">The source surface, or null when the positions and normals are supplied.</param>
/// <param name="Nodes">The vertices indexed by the triangles.</param>
/// <param name="Triangles">The oriented index triples within <paramref name="Nodes"/>.</param>
/// <param name="ReverseNormals">Whether the surface or supplied normals point against the face winding.</param>
public sealed record SurfaceTessellationFace(int Face, ISurface3d? Surface, ImmutableArray<SurfaceTessellationNode> Nodes,
    ImmutableArray<(int A, int B, int C)> Triangles, bool ReverseNormals = false);

/// <summary>Represents a fixed spatial edge polyline and its incident source faces.</summary>
/// <param name="Points">The ordered samples along the edge.</param>
/// <param name="Faces">The nonnegative source face indices at the edge.</param>
public readonly record struct SurfaceTessellationEdge(ImmutableArray<Point3d> Points, ImmutableArray<int> Faces);

/// <summary>Represents an authored surface mesh plan that can be evaluated and placed repeatedly.</summary>
/// <remarks>Keep supplied surface evaluators stable for the plan's lifetime. Face-local vertices retain their indices
/// independently across faces. Edge polyline samples reuse exact matching coordinates when present.</remarks>
public sealed class SurfaceTessellationPlan
{
    private readonly ImmutableArray<SurfaceTessellationFace> _faces;
    private readonly ImmutableArray<SurfaceTessellationEdge> _edges;
    private readonly Transform3d _placement;

    /// <summary>Creates a CPU plan from authored face charts and optional edge polylines.</summary>
    /// <param name="faces">The face plans in evaluation order.</param>
    /// <param name="edges">The edge polylines in source edge order.</param>
    /// <exception cref="ArgumentException">A face, node or edge definition is invalid.</exception>
    public SurfaceTessellationPlan(ImmutableArray<SurfaceTessellationFace> faces, ImmutableArray<SurfaceTessellationEdge> edges = default)
        : this(faces, edges.IsDefault ? [] : edges, Transform3d.Identity)
    {
        if (faces.IsDefault)
            throw new ArgumentException("The face list must be initialized.", nameof(faces));
        foreach (var face in faces)
        {
            if (face is null || face.Face < 0 || face.Nodes.IsDefault || face.Triangles.IsDefault)
                throw new ArgumentException("Each face requires a source index, nodes, and triangles.", nameof(faces));
            foreach (var node in face.Nodes.AsSpan())
                if (!node.Parameters.IsFinite || node.FixedPosition is { IsFinite: false } || node.Normal is { IsFinite: false } ||
                    face.Surface is null && !node.FixedPosition.HasValue ||
                    node.PoleRule != TessellationPoleRule.None && (!node.FixedPosition.HasValue || face.Surface is null || !Enum.IsDefined(node.PoleRule)))
                    throw new ArgumentException("A node has invalid parameters, position, normal, or pole rule.", nameof(faces));
        }
        foreach (var edge in _edges.AsSpan())
            if (edge.Points.IsDefault || edge.Faces.IsDefault || edge.Points.Any(point => !point.IsFinite) || edge.Faces.Any(face => face < 0))
                throw new ArgumentException("Each edge requires initialized finite samples and incident face indices.", nameof(edges));
    }

    private SurfaceTessellationPlan(ImmutableArray<SurfaceTessellationFace> faces, ImmutableArray<SurfaceTessellationEdge> edges,
        Transform3d placement) => (_faces, _edges, _placement) = (faces, edges, placement);

    /// <summary>Gets the number of authored face nodes before evaluation.</summary>
    public int VertexCount => _faces.Sum(face => face.Nodes.Length);

    /// <summary>Finds source faces with valid triangles before evaluating their surfaces.</summary>
    /// <param name="faceCount">The number of source face indices to report.</param>
    /// <returns>One coverage flag for each index in the requested range.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face count is negative.</exception>
    public ImmutableArray<bool> GetFacesWithTriangles(int faceCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(faceCount);
        var covered = new bool[faceCount];
        foreach (var face in _faces.AsSpan())
            if (face.Face < faceCount && face.Triangles.Any(triangle => HasNodes(face, triangle)))
                covered[face.Face] = true;
        return ImmutableArray.Create(covered);
    }

    /// <summary>Evaluates the face positions and corner normals and retains the authored edge polylines.</summary>
    /// <param name="cancellationToken">Cancels evaluation.</param>
    /// <returns>The evaluated mesh. A surface or pole that cannot be evaluated produces an indexed face refusal.</returns>
    /// <remarks>Triangles with invalid or repeated indices are omitted.</remarks>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    /// <exception cref="ArithmeticException">A placed vertex or normal is outside the finite range.</exception>
    public BrepMesh Evaluate(CancellationToken cancellationToken = default) => EvaluateCore(1, weldFixedNodes: false, cancellationToken);

    /// <summary>Evaluates independent face charts concurrently and assembles their mesh in plan order.</summary>
    /// <param name="maximumDegreeOfParallelism">The positive maximum number of concurrent face evaluations.</param>
    /// <param name="cancellationToken">Cancels evaluation.</param>
    /// <returns>The mesh with the same indexing and face refusals as <see cref="Evaluate"/>.</returns>
    /// <remarks>Supplied surfaces must support concurrent evaluation. Use a degree of one to evaluate on the calling thread.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The maximum degree is less than one.</exception>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    /// <exception cref="ArithmeticException">A placed vertex or normal is outside the finite range.</exception>
    /// <exception cref="AggregateException">A worker throws an exception outside the face-refusal contract.</exception>
    public BrepMesh EvaluateParallel(int maximumDegreeOfParallelism, CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumDegreeOfParallelism, 1);
        return EvaluateCore(maximumDegreeOfParallelism, weldFixedNodes: false, cancellationToken);
    }

    /// <summary>Evaluates the authored mesh with one index for each shared fixed position.</summary>
    /// <param name="cancellationToken">Cancels evaluation.</param>
    /// <returns>The geometry mesh and indexed face refusals, in plan order.</returns>
    /// <remarks>Fixed face nodes and edge samples share exactly equal placed coordinates. Each evaluated
    /// surface node without a fixed position keeps its own vertex. In-range triangles keep their winding.
    /// This result has no corner normals. Pole normal rules do not affect coverage, while a regular
    /// node that cannot be evaluated still refuses its face.</remarks>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    /// <exception cref="ArithmeticException">A placed vertex is outside the finite range.</exception>
    public BrepMesh EvaluateWelded(CancellationToken cancellationToken = default) => EvaluateCore(1, weldFixedNodes: true, cancellationToken);

    /// <summary>Evaluates independent face charts concurrently and welds the result in plan order.</summary>
    /// <param name="maximumDegreeOfParallelism">The positive maximum number of concurrent face evaluations.</param>
    /// <param name="cancellationToken">Cancels evaluation.</param>
    /// <returns>The same welded geometry and face refusals as <see cref="EvaluateWelded"/>.</returns>
    /// <remarks>Supplied surfaces must support concurrent evaluation. Use a degree of one to evaluate on the calling thread.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The maximum degree is less than one.</exception>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    /// <exception cref="ArithmeticException">A placed vertex is outside the finite range.</exception>
    /// <exception cref="AggregateException">A worker throws an exception outside the face-refusal contract.</exception>
    public BrepMesh EvaluateWeldedParallel(int maximumDegreeOfParallelism, CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(maximumDegreeOfParallelism, 1);
        return EvaluateCore(maximumDegreeOfParallelism, weldFixedNodes: true, cancellationToken);
    }

    private BrepMesh EvaluateCore(int degree, bool weldFixedNodes, CancellationToken cancellationToken)
    {
        var vertices = ImmutableArray.CreateBuilder<Coordinate3>();
        var triangles = ImmutableArray.CreateBuilder<MeshTriangle>();
        var normals = ImmutableArray.CreateBuilder<MeshTriangleNormals>();
        var refusals = ImmutableArray.CreateBuilder<BrepUnmeshedFace>();
        var spatialIndices = new Dictionary<Point3d, int>();
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var face in EvaluateFaces(degree, weldFixedNodes, cancellationToken))
        {
            if (face.Refusal is { } reason)
            {
                refusals.Add(new(face.Index, null, reason));
                continue;
            }
            if (weldFixedNodes)
            {
                AppendWeldedFace(face);
                continue;
            }
            var offset = vertices.Count;
            foreach (var point in face.Points)
            {
                spatialIndices.TryAdd(point, vertices.Count);
                AppendPoint(point);
            }
            foreach (var (a, b, c) in face.Facets)
                triangles.Add(new(offset + a, offset + b, offset + c, face.Index));
            normals.AddRange(face.Corners);
        }

        var edgeVertices = ImmutableArray.CreateBuilder<ImmutableArray<int>>(_edges.Length);
        foreach (var edge in _edges.AsSpan())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var samples = ImmutableArray.CreateBuilder<int>(edge.Points.Length);
            foreach (var point in edge.Points.AsSpan())
            {
                samples.Add(SharedIndex(weldFixedNodes ? PlacedPoint(point) : point));
            }
            edgeVertices.Add(samples.MoveToImmutable());
        }
        var mesh = new BrepMesh(vertices.ToImmutable(), triangles.ToImmutable(), edgeVertices.MoveToImmutable())
        {
            CornerNormals = normals.ToImmutable(),
            EdgeFaces = [.. _edges.Select(edge => edge.Faces)],
            UnmeshedFaces = weldFixedNodes ? refusals.ToImmutable() : [.. refusals.OrderBy(face => face.Face)],
        };
        return weldFixedNodes ? mesh : mesh.TransformRigid(_placement);

        void AppendWeldedFace(FaceEvaluation face)
        {
            var indices = new int[face.Points.Length];
            for (var i = 0; i < indices.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var point = PlacedPoint(face.Points[i]);
                indices[i] = face.Nodes[i].FixedPosition.HasValue ? SharedIndex(point) : AppendPoint(point);
            }
            foreach (var (a, b, c) in face.Facets)
                triangles.Add(new(indices[a], indices[b], indices[c], face.Index));
        }

        int AppendPoint(Point3d point)
        {
            var index = vertices.Count;
            vertices.Add(new(point.X, point.Y, point.Z));
            return index;
        }

        int SharedIndex(Point3d point)
        {
            // Point equality coalesces signed zero while the vertex retains the first witness.
            if (spatialIndices.TryGetValue(point, out var existing))
                return existing;
            var index = AppendPoint(point);
            spatialIndices.Add(point, index);
            return index;
        }

        Point3d PlacedPoint(Point3d point)
        {
            if (_placement == Transform3d.Identity)
                return point;
            var placed = _placement.Transform(point);
            return placed.IsFinite ? placed : throw new ArithmeticException("A placed mesh vertex exceeds the finite range.");
        }
    }

    private IEnumerable<FaceEvaluation> EvaluateFaces(int degree, bool weldFixedNodes, CancellationToken cancellationToken)
    {
        if (degree == 1 || _faces.Length < 2)
            return _faces.Select(EvaluateOne);

        var ordered = new FaceEvaluation[_faces.Length];
        Parallel.For(0, _faces.Length, new ParallelOptions
        {
            MaxDegreeOfParallelism = degree,
            CancellationToken = cancellationToken,
        }, index => ordered[index] = EvaluateOne(_faces[index]));
        return ordered;

        FaceEvaluation EvaluateOne(SurfaceTessellationFace face)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                var (points, facets, corners) = EvaluateFace(face, weldFixedNodes, cancellationToken);
                return new(face.Face, face.Nodes, points, facets, corners);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException or NotSupportedException)
            {
                return new(face.Face, [], [], [], [], error.Message);
            }
        }
    }

    private readonly record struct FaceEvaluation(int Index, ImmutableArray<SurfaceTessellationNode> Nodes,
        Point3d[] Points, (int A, int B, int C)[] Facets, MeshTriangleNormals[] Corners, string? Refusal = null);

    /// <summary>Composes a proper rigid placement without changing the face charts or index lists.</summary>
    /// <param name="transform">The finite rotation and translation to apply after the current placement.</param>
    /// <returns>The placed plan.</returns>
    /// <exception cref="ArgumentException">The transform is nonfinite, non-affine, or changes scale or handedness.</exception>
    public SurfaceTessellationPlan TransformRigid(Transform3d transform)
    {
        BrepMesh.ValidateRigidPlacement(transform);
        var placement = _placement.Then(transform);
        BrepMesh.ValidateRigidPlacement(placement);
        return new(_faces, _edges, placement);
    }

    private static bool IndicesInRange(SurfaceTessellationFace face, (int A, int B, int C) triangle) =>
        (uint)triangle.A < (uint)face.Nodes.Length && (uint)triangle.B < (uint)face.Nodes.Length &&
        (uint)triangle.C < (uint)face.Nodes.Length;

    private static bool HasNodes(SurfaceTessellationFace face, (int A, int B, int C) triangle) =>
        IndicesInRange(face, triangle) && triangle.A != triangle.B && triangle.A != triangle.C && triangle.B != triangle.C;

    private static (Point3d[] Points, (int A, int B, int C)[] Facets, MeshTriangleNormals[] Corners)
        EvaluateFace(SurfaceTessellationFace face, bool weldFixedNodes, CancellationToken cancellationToken)
    {
        var surface = face.Surface;
        var points = new Point3d[face.Nodes.Length];
        var nodeNormals = weldFixedNodes ? [] : new Vector3d[face.Nodes.Length];
        var spline = surface as BSplineSurface;
        var periodic = spline is null ? default : PeriodicFaceChart.FromSurface(spline);
        var sign = face.ReverseNormals ? -1d : 1d;
        if (surface is PlacedRevolutionSurface3d revolved && Reverses(revolved.Placement))
            sign = -sign;
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var node = face.Nodes[i];
            if (surface is null)
            {
                points[i] = node.FixedPosition!.Value;
                if (!weldFixedNodes)
                    nodeNormals[i] = (node.Normal ?? new Vector3d(0, 0, 1)).Scale(sign);
                continue;
            }
            if (node.PoleRule != TessellationPoleRule.None)
            {
                points[i] = node.FixedPosition!.Value;
                continue;
            }
            var uv = spline is null ? node.Parameters : periodic.Wrap(node.Parameters, spline.ActiveSurfaceBounds);
            var (point, du, dv) = ReadPartials(surface, uv);
            if (!point.IsFinite)
                throw new ArithmeticException("A surface node has no finite position.");
            points[i] = node.FixedPosition ?? point;
            if (!SurfaceMeshSizing.TryNormal(du, dv, out var normal) &&
                (spline is null || !spline.ActiveSurfaceBounds.Contains(uv) || !spline.TryEvaluateNormal(uv.X, uv.Y, out normal)))
                throw new ArithmeticException("A surface node has no evaluable normal.");
            if (!weldFixedNodes)
                nodeNormals[i] = normal.Scale(sign);
        }

        if (weldFixedNodes)
            return (points, face.Triangles.Where(triangle => IndicesInRange(face, triangle)).ToArray(), []);
        var facets = face.Triangles.Where(triangle => HasNodes(face, triangle)).ToArray();
        if (face.Nodes.Any(node => node.PoleRule == TessellationPoleRule.Averaged))
        {
            var averaged = new Dictionary<Point3d, Vector3d>();
            foreach (var (a, b, c) in facets)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var first = points[a];
                var second = points[b];
                var third = points[c];
                var cross = second.OffsetFrom(first).Cross(third.OffsetFrom(first));
                AddAverage(first, cross);
                if (second != first)
                    AddAverage(second, cross);
                if (third != first && third != second)
                    AddAverage(third, cross);
            }
            // A pole's incident area is keyed by position, even when no triangle uses its own node index.
            for (var i = 0; i < points.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (face.Nodes[i].PoleRule != TessellationPoleRule.Averaged)
                    continue;
                if (!averaged.GetValueOrDefault(points[i]).TryNormalizeDirection(out var normal))
                    throw new ArithmeticException("The pole has no oriented facet area to average.");
                nodeNormals[i] = normal;
            }

            void AddAverage(Point3d point, Vector3d cross) => averaged[point] = averaged.GetValueOrDefault(point).Add(cross);
        }
        var corners = new MeshTriangleNormals[facets.Length];
        for (var i = 0; i < facets.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (a, b, c) = facets[i];
            corners[i] = new(Corner(a, b, c), Corner(b, c, a), Corner(c, a, b));
        }
        return (points, facets, corners);

        Vector3d Corner(int i, int j, int k)
        {
            var node = face.Nodes[i];
            if (node.PoleRule is TessellationPoleRule.None or TessellationPoleRule.Averaged)
                return nodeNormals[i];
            if (surface is ConeSurface3d cone)
                return ReadConePoleNormal(cone, node, face.Nodes[j], face.Nodes[k]).Scale(sign);
            if (surface is PlacedRevolutionSurface3d revolution)
                return ReadRevolutionPoleNormal(revolution, node, face.Nodes[j], face.Nodes[k])
                    .Scale(face.ReverseNormals ? -1 : 1);
            if (spline is null)
                throw new NotSupportedException("The directional pole rule requires a spline surface or a supported analytic pole.");
            var b = face.Nodes[j];
            var c = face.Nodes[k];
            if (b.PoleRule != TessellationPoleRule.None && c.PoleRule != TessellationPoleRule.None)
                throw new ArithmeticException("A pole triangle has no corner off the collapsed boundary.");
            var alongU = node.PoleRule == TessellationPoleRule.LimitAlongU;
            var target = b.PoleRule != TessellationPoleRule.None ? c.Parameters : c.PoleRule != TessellationPoleRule.None ? b.Parameters :
                new Point2d(double.Lerp(b.Parameters.X, alongU ? PeriodicFaceChart.NearestCopy(c.Parameters.X, b.Parameters.X, periodic.UPeriod) : c.Parameters.X, .5),
                    double.Lerp(b.Parameters.Y, alongU ? c.Parameters.Y : PeriodicFaceChart.NearestCopy(c.Parameters.Y, b.Parameters.Y, periodic.VPeriod), .5));
            var foot = alongU ? new Point2d(target.X, node.Parameters.Y) : new Point2d(node.Parameters.X, target.Y);
            var uv = periodic.Wrap(foot, spline.ActiveSurfaceBounds);
            var collapsed = alongU ? SurfaceSingularDirections.U : SurfaceSingularDirections.V;
            if (!SplineDirectionalNormal.TryLimit(spline, uv, target.OffsetFrom(foot), collapsed, out var limit, out _))
                throw new ArithmeticException("The pole has no certified directional normal for this triangle.");
            return limit.Scale(sign);
        }

        static bool Reverses(Transform3d placement) => placement.Transform(new Vector3d(1, 0, 0))
            .Cross(placement.Transform(new Vector3d(0, 1, 0))).Dot(placement.Transform(new Vector3d(0, 0, 1))) < 0;
    }

    private static Vector3d ReadRevolutionPoleNormal(PlacedRevolutionSurface3d revolution, SurfaceTessellationNode pole,
        SurfaceTessellationNode first, SurfaceTessellationNode second)
    {
        var swapped = revolution.ProfileParameterFirst;
        var along = swapped ? TessellationPoleRule.LimitAlongV : TessellationPoleRule.LimitAlongU;
        var station = ProfileParameter(pole);
        var atStart = station == revolution.ProfileDomain.Min;
        if (pole.PoleRule != along || !atStart && station != revolution.ProfileDomain.Max ||
            pole.FixedPosition != revolution.Placement.Transform(revolution.AxisOrigin))
            throw new ArithmeticException("A revolution pole rule requires a fixed axis endpoint and its angular direction.");

        var (start, next, far) = revolution.Profile switch
        {
            LineSegment3d line => atStart ? (line.Start, line.End, (Point3d?)null) : (line.End, line.Start, (Point3d?)null),
            BSplineCurve { Degree: 1, ControlPoints: [var a, var b], Weights.IsEmpty: true, IsClamped: true } =>
                atStart ? (a, b, (Point3d?)null) : (b, a, (Point3d?)null),
            BSplineCurve { Degree: 2, ControlPoints: [var a, var b, var c], Weights.IsEmpty: true, IsClamped: true } =>
                atStart ? (a, b, (Point3d?)c) : (c, b, (Point3d?)a),
            _ => throw new NotSupportedException("A directional revolution pole requires one clamped linear or quadratic polynomial profile span."),
        };
        var departure = new RoundedVector3d(next) - new RoundedVector3d(start);
        var leavesAxisAtFirstOrder = departure.Cross(new(revolution.AxisDirection)).ScaledLength().Low > 0;
        Vector3d profileDirection = default, radiusDirection = default;
        if (start != revolution.AxisOrigin || !leavesAxisAtFirstOrder &&
            (far is not { } last || !TryReadQuadraticAxisDeparture(revolution, start, next, last, out profileDirection, out radiusDirection)))
            throw new ArithmeticException(far is null
                ? "The straight profile does not leave the exact pole at the axis origin."
                : "The quadratic profile has no proved departure from the exact pole at the axis origin.");

        var firstOff = first.PoleRule == TessellationPoleRule.None;
        var secondOff = second.PoleRule == TessellationPoleRule.None;
        if (!firstOff && !secondOff || firstOff && !IsOnFlank(first) || secondOff && !IsOnFlank(second))
            throw new ArithmeticException("A pole triangle has no proved corner on its flank.");
        var angle = !firstOff ? Phase(Angle(second)) : !secondOff ? Phase(Angle(first)) :
            MidpointPhase(Angle(first), Angle(second));
        var placement = revolution.Placement;
        var orientation = new RoundedVector3d(placement.XAxis).Dot(
            new RoundedVector3d(placement.YAxis).Cross(new(placement.ZAxis)));
        if (!orientation.IsFinite || !(orientation.High < 0 || orientation.Low > 0))
            throw new ArithmeticException("The revolution placement has no proved orientation.");

        var inward = atStart ? 1 : -1;
        Vector3d angular, profile;
        if (leavesAxisAtFirstOrder)
        {
            var jet = revolution.EvaluateJet(swapped ? station : angle, swapped ? angle : station,
                atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
            // The first nonzero angular partial is the mixed partial times the signed inward offset.
            angular = jet.DerivativeUV.Scale(inward);
            profile = swapped ? jet.DerivativeU : jet.DerivativeV;
        }
        else
        {
            // The angular partial comes from the s² coefficient when the first two controls
            // are on the axis. The profile partial comes from the first nonzero term of the
            // profile itself, which is also quadratic when its first two controls coincide.
            var (sin, cos) = Math.SinCos(angle);
            var axis = revolution.UnitAxis;
            var around = axis.Cross(radiusDirection);
            angular = placement.Transform(around.Scale(cos).Subtract(radiusDirection.Scale(sin)));
            var axial = axis.Scale(axis.Dot(profileDirection));
            var radial = profileDirection.Subtract(axial);
            var turned = axial.Add(radial.Scale(cos)).Add(axis.Cross(radial).Scale(sin));
            profile = placement.Transform(turned.Scale(inward));
        }
        var u = swapped ? profile : angular;
        var v = swapped ? angular : profile;
        return SurfaceMeshSizing.TryNormal(u, v, out var normal) ? normal.Scale(orientation.High < 0 ? -1 : 1) :
            throw new ArithmeticException("The revolution pole has no finite directional normal for this triangle.");

        double ProfileParameter(SurfaceTessellationNode node) => swapped ? node.Parameters.X : node.Parameters.Y;
        double Angle(SurfaceTessellationNode node) => swapped ? node.Parameters.Y : node.Parameters.X;
        bool IsOnFlank(SurfaceTessellationNode node) =>
            ProfileParameter(node) != station && revolution.ProfileDomain.Contains(ProfileParameter(node));
    }

    private static bool TryReadQuadraticAxisDeparture(PlacedRevolutionSurface3d revolution, Point3d start, Point3d next,
        Point3d last, out Vector3d profileDirection, out Vector3d radiusDirection)
    {
        // Direct coordinate equality proves the missing first-order radial term.
        var (axis, advance) = revolution.AxisDirection switch
        {
            { Y: 0, Z: 0 } when next.Y == start.Y && next.Z == start.Z => (new Vector3d(1, 0, 0), next.X.CompareTo(start.X)),
            { X: 0, Z: 0 } when next.X == start.X && next.Z == start.Z => (new Vector3d(0, 1, 0), next.Y.CompareTo(start.Y)),
            { X: 0, Y: 0 } when next.X == start.X && next.Y == start.Y => (new Vector3d(0, 0, 1), next.Z.CompareTo(start.Z)),
            _ => (default(Vector3d), 0),
        };
        profileDirection = axis.Scale(advance);
        radiusDirection = default;
        if (axis == default)
            return false;
        var offset = last.OffsetFrom(start);
        Vector3d radial = new(axis.X == 0 ? offset.X : 0, axis.Y == 0 ? offset.Y : 0, axis.Z == 0 ? offset.Z : 0);
        return radial.TryNormalizeDirection(out radiusDirection) &&
            (advance != 0 || offset.TryNormalizeDirection(out profileDirection));
    }

    // The first nonzero cone normal at the apex uses the angular foot of this triangle into the flank.
    private static Vector3d ReadConePoleNormal(ConeSurface3d cone, SurfaceTessellationNode apex,
        SurfaceTessellationNode first, SurfaceTessellationNode second)
    {
        if (apex.PoleRule != TessellationPoleRule.LimitAlongU || !IsConeApex(cone, apex.Parameters.Y) ||
            cone.Evaluate(apex.Parameters.X, apex.Parameters.Y) != apex.FixedPosition!.Value)
            throw new ArithmeticException("A cone pole rule requires the fixed apex and its collapsed U direction.");
        if (first.PoleRule != TessellationPoleRule.None && second.PoleRule != TessellationPoleRule.None)
            throw new ArithmeticException("A pole triangle has no corner off the collapsed boundary.");

        var target = first.PoleRule != TessellationPoleRule.None ? new Point2d(Phase(second.Parameters.X), second.Parameters.Y) :
            second.PoleRule != TessellationPoleRule.None ? new Point2d(Phase(first.Parameters.X), first.Parameters.Y) :
            new(MidpointPhase(first.Parameters.X, second.Parameters.X), double.Lerp(first.Parameters.Y, second.Parameters.Y, .5));
        if (target.Y == apex.Parameters.Y || !target.IsFinite)
            throw new ArithmeticException("A cone pole triangle has no axial direction into its flank.");

        var (sin, cos) = Math.SinCos(target.X);
        var tangent = cone.Frame.YAxis.Scale(cos).Subtract(cone.Frame.XAxis.Scale(sin));
        // As the signed radius changes sign, so does the angular partial and its oriented normal.
        if ((target.Y > apex.Parameters.Y) != (cone.Slope > 0))
            tangent = tangent.Scale(-1);
        var (_, _, derivativeV) = cone.EvaluateWithDerivatives(target.X, apex.Parameters.Y);
        return SurfaceMeshSizing.TryNormal(tangent, derivativeV, out var normal) ? normal :
            throw new ArithmeticException("The cone pole has no finite directional normal for this triangle.");
    }

    private static double Phase(double angle)
    {
        // Reduce to the evaluator's angular phase before taking the nearest periodic copy.
        var (sin, cos) = Math.SinCos(angle);
        return Math.Atan2(sin, cos);
    }

    private static double MidpointPhase(double start, double end)
    {
        var a = Phase(start);
        var b = Phase(end);
        var authoredTurn = PeriodicFaceChart.NearestCopy(end, start, Math.Tau) - start;
        // Retain the authored branch at an exact half-turn tie, where either phase copy is equally near.
        var turn = Math.Abs(authoredTurn) == Math.PI ? authoredTurn : PeriodicFaceChart.NearestCopy(b, a, Math.Tau) - a;
        return a + .5 * turn;
    }

    private static bool IsConeApex(ConeSurface3d cone, double height)
    {
        if (cone.RadiusAtOrigin == 0)
            return height == 0;

        // Scale the original radius to [1, 2) so a nonzero product residual cannot underflow to zero.
        var exponent = Math.ILogB(cone.RadiusAtOrigin);
        var scaledHeight = Math.ScaleB(height, -exponent);
        return double.IsFinite(scaledHeight) && Math.ScaleB(scaledHeight, exponent) == height &&
            Math.FusedMultiplyAdd(cone.Slope, scaledHeight, Math.ScaleB(cone.RadiusAtOrigin, -exponent)) == 0;
    }

    private static (Point3d Point, Vector3d U, Vector3d V) ReadPartials(ISurface3d surface, Point2d point)
    {
        if (surface is PlacedRevolutionSurface3d revolved)
            return revolved.EvaluateContinuedProfile(point.X, point.Y);
        if (surface is not BSplineSurface spline || spline.ActiveSurfaceBounds.Contains(point))
            return surface.EvaluateWithDerivatives(point.X, point.Y);
        Span<Vector3d> partials = stackalloc Vector3d[2];
        var evaluated = spline.EvaluateContinuedEndSpans(point.X, point.Y, 1, partials,
            SplineKnotSide.Right, SplineKnotSide.Right);
        return (evaluated, partials[1], partials[0]);
    }
}
