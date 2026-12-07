// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/tess.rs boundary implantation and face containment.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>Represents a spline patch hierarchy classified against a sampled face boundary in UV.</summary>
public sealed class SurfaceTessellationCache
{
    private readonly Dictionary<SpatialTreeNode<SurfaceSubdivisionData>, ImmutableArray<int>> _boundaryEdges;

    private SurfaceTessellationCache(SpatialTree<SurfaceSubdivisionData> tree,
        Dictionary<SpatialTreeNode<SurfaceSubdivisionData>, ImmutableArray<int>> boundaryEdges)
    {
        Tree = tree;
        _boundaryEdges = boundaryEdges;
    }

    /// <summary>Gets the owned subdivision with trim classifications on its nodes.</summary>
    public SpatialTree<SurfaceSubdivisionData> Tree { get; }

    /// <summary>Gets the indices of polygon edge occurrences implanted on a leaf, in boundary order.</summary>
    /// <param name="node">A node in <see cref="Tree"/>.</param>
    /// <returns>The indices in the original polygon's edge-use array, or an empty array for a branch or clear leaf.</returns>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    /// <exception cref="ArgumentException">The node belongs to another hierarchy.</exception>
    public ImmutableArray<int> GetBoundaryEdgeUses(SpatialTreeNode<SurfaceSubdivisionData> node)
    {
        ArgumentNullException.ThrowIfNull(node);
        if (!ReferenceEquals(node.Tree, Tree))
            throw new ArgumentException("The node belongs to another subdivision.", nameof(node));
        return _boundaryEdges.TryGetValue(node, out var edges) ? edges : [];
    }

    /// <summary>Subdivides the support, implants UV polygon edges, and labels the leaves and branches.</summary>
    /// <param name="surface">The spline whose parameter chart carries the face.</param>
    /// <param name="boundary">The polygonal trim with U and V in X and Y and Z equal to zero.
    /// Edge-use tolerances are model-space distances.</param>
    /// <param name="face">The polygon face index. Its first loop gives the outline and later loops give holes.</param>
    /// <param name="options">The patch subdivision controls.</param>
    /// <param name="domain">An active parameter rectangle, or null for the entire spline.</param>
    /// <param name="cancellationToken">Cancels subdivision and classification.</param>
    /// <returns>The classified tree with edge occurrence indices on the boundary leaves.</returns>
    /// <remarks>Boundary endpoints are clamped to the cache domain. Each edge tolerance is mapped using
    /// the chart tangents, capped to one percent of each parameter range, and expanded tenfold for implantation.
    /// With only a side length criterion, eligible affine patches and mildly twisted full bilinear patches use
    /// a uniform parameter grid sized separately along their two axes when the grid fits the block limit.</remarks>
    /// <exception cref="ArgumentNullException">The surface or boundary is null.</exception>
    /// <exception cref="ArgumentException">The selected face has no outline or has a vertex outside the XY plane.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index, subdivision controls, or domain is invalid.</exception>
    /// <exception cref="ArithmeticException">The subdivision or a mapped tolerance cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The token was canceled.</exception>
    public static SurfaceTessellationCache Create(BSplineSurface surface, PolygonBrep boundary, int face = 0,
        SurfaceSubdivisionOptions options = default, Bounds2d? domain = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(boundary);
        if ((uint)face >= (uint)boundary.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var polygonFace = boundary.Faces[face];
        if (polygonFace.Loops.IsEmpty || polygonFace.Loops.SelectMany(loop => loop).Any(vertex => boundary.Vertices[vertex].Z != 0))
            throw new ArgumentException("The selected face requires polygon loops in the XY plane.", nameof(boundary));

        var tree = CreateTree(surface, domain, options, cancellationToken);
        var root = tree.Root!;
        var rectangle = root.Data!.ParameterBounds;
        var pending = new Stack<SpatialTreeNode<SurfaceSubdivisionData>>();
        var touched = new Dictionary<SpatialTreeNode<SurfaceSubdivisionData>, List<int>>();
        for (var edge = 0; edge < boundary.EdgeUses.Length; edge++)
        {
            var use = boundary.EdgeUses[edge];
            if (use.Face != face)
                continue;
            var a = boundary.Vertices[use.StartVertex];
            var b = boundary.Vertices[use.EndVertex];
            var start = Clamp(new(a.X, a.Y));
            var end = Clamp(new(b.X, b.Y));
            var direction = end.OffsetFrom(start);
            var mid = new Point2d(double.Lerp(start.X, end.X, .5), double.Lerp(start.Y, end.Y, .5));
            var (_, du, dv) = surface.EvaluateWithDerivatives(mid.X, mid.Y);
            var tolerance = boundary.EdgeUseTolerances[edge];
            var tolU = MapTolerance(tolerance, du.Length, rectangle.Width);
            var tolV = MapTolerance(tolerance, dv.Length, rectangle.Height);
            var isPoint = Math.Abs(direction.X) <= tolU && Math.Abs(direction.Y) <= tolV;
            pending.Push(root);
            while (pending.TryPop(out var node))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var data = node.Data!;
                var uv = data.ParameterBounds;
                var expanded = new Bounds2d(uv.Min.X - 10 * tolU, uv.Min.Y - 10 * tolV, uv.Max.X + 10 * tolU, uv.Max.Y + 10 * tolV);
                if (!expanded.Contains(start) && !expanded.Contains(end) && (isPoint || !MeetsSegment(expanded, start, direction)))
                    continue;
                if (node.FirstChild is { } first)
                {
                    pending.Push(node.SecondChild!);
                    pending.Push(first);
                    continue;
                }
                if (!touched.TryGetValue(node, out var edges))
                    touched.Add(node, edges = []);
                edges.Add(edge);
                data.Classification = SurfaceNodeClassification.Boundary;
            }
        }

        object? sourceFace = polygonFace.SourceFace is { } source ? source : null;
        foreach (var leaf in tree.EnumerateLeaves())
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (leaf.Data!.Classification != SurfaceNodeClassification.Unknown)
                continue;
            var centre = leaf.Data.ParameterBounds.Midpoint;
            var inside = boundary.ContainsFacePoint(face, new(centre.X, centre.Y, 0), PolygonLoopProjection.WorldXY);
            var classification = inside ? SurfaceNodeClassification.Inside : SurfaceNodeClassification.Outside;
            leaf.Data.Classification = classification;
            pending.Push(leaf);
            while (pending.TryPop(out var node))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var uv = node.Data!.ParameterBounds;
                foreach (var adjacent in node.EnumerateNeighbors())
                {
                    var data = adjacent.Data!;
                    if (data.Classification != SurfaceNodeClassification.Unknown || !uv.TryIntersect(data.ParameterBounds, out _))
                        continue;
                    data.Classification = classification;
                    pending.Push(adjacent);
                }
            }
        }

        for (var i = tree.Nodes.Count - 1; i >= 0; i--)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var node = tree.Nodes[i];
            var data = node.Data!;
            if (node.FirstChild is { Data: { } first })
            {
                var second = node.SecondChild!.Data!;
                data.Classification = first.Classification == second.Classification
                    ? first.Classification : SurfaceNodeClassification.Boundary;
            }
            data.IsMarked = true;
            if (data.Classification == SurfaceNodeClassification.Inside)
                data.Face = sourceFace;
        }

        return new(tree, touched.ToDictionary(item => item.Key, item => item.Value.ToImmutableArray()));

        Point2d Clamp(Point2d point) => new(rectangle.U.Clamp(point.X), rectangle.V.Clamp(point.Y));
    }

    private static SpatialTree<SurfaceSubdivisionData> CreateTree(BSplineSurface surface, Bounds2d? domain,
        SurfaceSubdivisionOptions options, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (options is { ChordHeightTolerance: 0, TurningAngleTolerance: 0, MaximumAspectRatio: 0, MinimumSideLength: 0 } &&
            options.MaximumSideLength > 0 && double.IsFinite(options.MaximumSideLength) &&
            surface is { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } && surface.Weights.IsEmpty)
        {
            var controls = surface.ControlPoints;
            var fullU = controls[2].OffsetFrom(controls[0]);
            var fullV = controls[1].OffsetFrom(controls[0]);
            var affine = controls[3].OffsetFrom(controls[1]) == fullU;
            var active = surface.ActiveSurfaceBounds;
            var bounds = surface.ValidateActiveDomain(domain, nameof(domain));
            var side = options.MaximumSideLength;
            var (nu, nv) = affine
                ? (Math.Ceiling(fullU.Length * (bounds.Width / active.Width) / side),
                    Math.Ceiling(fullV.Length * (bounds.Height / active.Height) / side))
                : options.MinimumParameterRatio == 0 && bounds == active && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)
                    ? BilinearBlockCounts(controls, side)
                    : default;
            // Use the recursive tree's effective minimum parameter ratio for a new curved block.
            const double minimumRatio = .001;
            if (nu >= 1 && nv >= 1 && (nu > 1 || nv > 1) && (nu + 1) * (nv + 1) <= 100_000 &&
                (affine || 1 / nu >= minimumRatio && 1 / nv >= minimumRatio))
            {
                var uKnots = Interior(bounds.U, (int)nu);
                var vKnots = Interior(bounds.V, (int)nv);
                if (affine || uKnots.Length == nu - 1 && vKnots.Length == nv - 1 &&
                    KeepsMinimumWidth(bounds.U, uKnots, minimumRatio) && KeepsMinimumWidth(bounds.V, vKnots, minimumRatio))
                {
                    var refined = surface.InsertKnotsU(uKnots).InsertKnotsV(vKnots);
                    var grid = refined.CreateSubdivisionTree(options with { MaximumSideLength = 0 }, bounds, cancellationToken);
                    grid.Owner = surface;
                    return grid;
                }
            }
        }
        return surface.CreateSubdivisionTree(options, domain, cancellationToken);

        static double[] Interior(ParameterInterval range, int subdivisions)
        {
            var knots = new List<double>(subdivisions - 1);
            var previous = range.Min;
            for (var index = 1; index < subdivisions; index++)
            {
                var parameter = range.Evaluate(index / (double)subdivisions);
                if (previous < parameter && parameter < range.Max)
                    knots.Add(previous = parameter);
            }
            return knots.ToArray();
        }

        static bool KeepsMinimumWidth(ParameterInterval range, double[] knots, double ratio)
        {
            var minimum = range.Length * ratio;
            var start = range.Min;
            foreach (var knot in knots)
            {
                if (knot - start < minimum)
                    return false;
                start = knot;
            }
            return range.Max - start >= minimum;
        }
    }

    private static (double U, double V) BilinearBlockCounts(ReadOnlySpan<Point3d> points, double side)
    {
        var p00 = new RoundedVector3d(points[0]);
        var p01 = new RoundedVector3d(points[1]);
        var p10 = new RoundedVector3d(points[2]);
        var p11 = new RoundedVector3d(points[3]);
        var u0 = p10 - p00;
        var u1 = p11 - p01;
        var v0 = p01 - p00;
        var v1 = p11 - p10;
        var normal = u0.Cross(v0);

        // The bilinear normal is affine in the parameters, so corner signs certify the interior.
        if (!Positive(normal.Dot(normal)) || !Positive(normal.Dot(u0.Cross(v1))) ||
            !Positive(normal.Dot(u1.Cross(v0))) || !Positive(normal.Dot(u1.Cross(v1))))
            return default;

        // The longest straight isocurve in each family is an end ruling by convexity of the norm.
        // Leave integer-boundary cases to recursive subdivision when the 30-point length estimate can round either way.
        var scale = Math.Max(Math.Max(points[0].MaximumMagnitude, points[1].MaximumMagnitude),
            Math.Max(points[2].MaximumMagnitude, points[3].MaximumMagnitude));
        var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(1024)).High;
        return (Count(u0, u1, roundoff, side), Count(v0, v1, roundoff, side));

        static double Count(RoundedVector3d first, RoundedVector3d last, double roundoff, double side)
        {
            var a = first.ScaledLength();
            var b = last.ScaledLength();
            var cosine = Math.Sqrt(3) * .5;
            var minimum = ((RoundedInterval)Math.Min(a.Low, b.Low)).TightMultiply(Math.BitDecrement(cosine));
            var requiredDot = a.TightMultiply(b).TightMultiply(Math.BitIncrement(cosine));
            if (!(minimum.Low > 1e-12 && Positive(first.Dot(last) - requiredDot)))
                return 0;

            var longest = new RoundedInterval(Math.Max(a.Low, b.Low), Math.Max(a.High, b.High));
            var quotient = longest.TightAdd(new(-roundoff, roundoff)).TightDivide(side).TightAdd(1);
            var count = Math.Floor(quotient.Low);
            return quotient.IsFinite && count == Math.Floor(quotient.High) ? count : 0;
        }

        static bool Positive(RoundedInterval value) => value.IsFinite && value.Low > 0;
    }

    private static double MapTolerance(double tolerance, double speed, double length)
    {
        if (!double.IsFinite(speed))
            throw new ArithmeticException("A trim tangent length could not be represented.");
        var cap = length / 100;
        return speed < 1e-12 ? cap : Math.Min(cap, tolerance / speed);
    }

    private static bool MeetsSegment(Bounds2d bounds, Point2d start, Vector2d delta)
    {
        var enter = 0d;
        var leave = 1d;
        return Clip(bounds.U, start.X, delta.X, ref enter, ref leave) &&
            Clip(bounds.V, start.Y, delta.Y, ref enter, ref leave);

        static bool Clip(ParameterInterval range, double start, double delta, ref double enter, ref double leave)
        {
            if (delta == 0)
                return range.Contains(start);
            var a = (range.Min - start) / delta;
            var b = (range.Max - start) / delta;
            enter = Math.Max(enter, Math.Min(a, b));
            leave = Math.Min(leave, Math.Max(a, b));
            return enter <= leave;
        }
    }
}
