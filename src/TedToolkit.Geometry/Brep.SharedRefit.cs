// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/surface_cvs/edit.rs::edit_faces and surface_cvs.rs::splice_judged.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Refits whole rectangular spline faces together and replaces their supports in one snapshot.</summary>
    /// <param name="requests">One target space per selected face. A face can occur only once.</param>
    /// <param name="maximumDeviation">Finite positive upper limit on each face's parameter-matched deviation.</param>
    /// <param name="cancellationToken">Cancels selection, fitting, certification and assembly.</param>
    /// <returns>The edited body and certified deviation bounds in request order. A bound over the limit
    /// returns a null body and all proposed bounds.</returns>
    /// <remarks>Only authored clamped polynomial charts with one regular edge per side are supported.
    /// Open sides are free. A side against an unselected face retains its exact row when possible.
    /// Otherwise an affine planar neighbor can follow the new edge on its unchanged support
    /// when the projected trim fits its rectangle and the full lift is certified at body tolerance. Selected
    /// neighbors share a row led by the smaller face ID. Opposite sides can form a seam. The result
    /// preserves topology IDs and verifies the shared positions without imposing tangent continuity.
    /// The sample and certificate budgets of <see cref="BSplineSurface.RefitSharedPatches"/> apply.</remarks>
    /// <exception cref="ArgumentException">A request, face ID, tolerance, degree, span count or budget is invalid.</exception>
    /// <exception cref="NotSupportedException">The chart, topology, fit space or held row is unsupported.</exception>
    /// <exception cref="ArithmeticException">A fit, boundary or required geometry check failed.</exception>
    /// <exception cref="InvalidOperationException">The body lost its topology or outward solid certificate.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public (Brep? Body, double[] DeviationBounds) RefitSplineFaces(ReadOnlySpan<BrepFaceRefitPlan> requests,
        double maximumDeviation, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (requests.IsEmpty || requests.Length > _faces.Length)
            throw new ArgumentException("Select at least one distinct face in the body.", nameof(requests));

        // Chart indices follow the topology order, even when the caller lists the follower first.
        var order = Enumerable.Range(0, requests.Length).ToArray();
        var sorted = requests.ToArray();
        Array.Sort(sorted, order, Comparer<BrepFaceRefitPlan>.Create((a, b) => a.Face.Index.CompareTo(b.Face.Index)));
        var selected = new Dictionary<BrepFaceId, int>();
        var sides = new SplineSheetSide[sorted.Length][];
        var patches = new SplinePatchRefitPlan[sorted.Length];
        var boundaries = new SortedSet<int>();
        for (var i = 0; i < sorted.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (id, du, dv, su, sv) = sorted[i];
            var face = RequireFaceForQuery(id);
            if (!selected.TryAdd(id, i))
                throw new ArgumentException($"Face {id.Index} occurs twice.", nameof(requests));
            sides[i] = ReadSplineFaceSides(face);
            var surface = face.NurbsForm;
            if (face.DraftedSurface is not null || face.ScrewSweepDefinition is not null || !surface.Weights.IsEmpty ||
                surface.ControlPoints.Length > 1_048_576)
                throw new NotSupportedException($"Face {id.Index} requires an authored nonperiodic polynomial spline within the net budget.");
            patches[i] = new(surface, du, dv, su, sv);
            foreach (var side in sides[i])
            {
                if (side.Trim.Edge is not { } edge || GetEdge(edge).StartVertex is null || GetEdge(edge).EndVertex is null)
                    throw new NotSupportedException($"Face {id.Index} requires four regular sides with endpoint vertices.");
                boundaries.Add(edge.Index);
            }
        }

        var joins = new List<SplinePatchRefitJoin>();
        var held = new HashSet<BrepEdgeId>();
        var followers = new Dictionary<BrepEdgeId, BrepEdgeUseReference>();
        foreach (var index in boundaries)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(index);
            var uses = GetRadialEdgeUses(edge);
            if (uses.Length == 1)
                continue;
            if (uses is not [var first, var second])
                throw new NotSupportedException($"Edge {index} must have one or two uses.");
            var a = selected.TryGetValue(first.Face, out var f);
            var b = selected.TryGetValue(second.Face, out var g);
            if (a && b)
            {
                var x = sides[f][first.TrimIndex];
                var y = sides[g][second.TrimIndex];
                // UV curves use the intrinsic edge clock, independent of loop traversal.
                if (f > g || f == g && (int)x.Side > (int)y.Side)
                    (f, x, g, y) = (g, y, f, x);
                joins.Add(new(f, x.Side, g, y.Side, f != g && Rises(x) != Rises(y)));
            }
            else
            {
                if (!a && !b)
                    throw new NotSupportedException($"The radial uses of edge {index} exclude the selected face.");
                var patch = a ? f : g;
                var side = sides[patch][a ? first.TrimIndex : second.TrimIndex].Side;
                if (CanHoldRefitSide(patches[patch], side))
                {
                    patches[patch] = patches[patch] with { Held = patches[patch].Held | side };
                    held.Add(edge);
                }
                else
                {
                    var use = a ? second : first;
                    if (ReadBooleanTrimPlane(GetFace(use.Face)) is null)
                        throw new NotSupportedException($"The space cannot hold edge {index} and face {use.Face.Index} cannot follow it.");
                    followers.Add(edge, use);
                }
            }
        }

        // edit_faces screens the moving sides before issuing a tolerance miss.
        // Get the installed rows once, then apply the caller's limit after the screen.
        var screen = followers.Count > 0 && maximumDeviation > 0 && double.IsFinite(maximumDeviation);
        var (surfaces, bounds) = BSplineSurface.RefitSharedPatches(patches, joins.ToArray(),
            screen ? double.MaxValue : maximumDeviation, cancellationToken);
        var deviations = new double[bounds.Length];
        for (var i = 0; i < bounds.Length; i++)
            deviations[order[i]] = bounds[i];
        if (surfaces is null)
            return (null, deviations);

        var updated = SpliceRefitFaces(sorted, sides, surfaces, held, followers, cancellationToken);
        if (screen && bounds.Any(value => value > maximumDeviation))
            return (null, deviations);
        if (updated.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The refit produced invalid boundary topology.");
        if (IsManifoldSolid && CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward &&
            !updated.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new InvalidOperationException("The refit lost the outward solid certificate.");
        return (updated, deviations);

        static bool Rises(SplineSheetSide side) => side.FixedU ? side.End.Y > side.Start.Y : side.End.X > side.Start.X;
    }

    private Brep SpliceRefitFaces(BrepFaceRefitPlan[] sorted, SplineSheetSide[][] sides, BSplineSurface[] surfaces,
        HashSet<BrepEdgeId> held, Dictionary<BrepEdgeId, BrepEdgeUseReference> followers, CancellationToken token)
    {
        var faces = (BrepFace[])_faces.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var vertices = (BrepVertex[])_vertices.Clone();
        var changed = new HashSet<BrepEdgeId>();
        var assigned = new HashSet<BrepVertexId>();
        // An edge to a held neighbor keeps its spatial record, vertices and authored clock.
        foreach (var id in held)
        {
            assigned.Add(_edges[id.Index].StartVertex!.Value);
            assigned.Add(_edges[id.Index].EndVertex!.Value);
        }

        for (var i = 0; i < sorted.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = sorted[i].Face;
            var face = _faces[id.Index];
            var surface = surfaces[i];
            var isolated = UntrimFace(id, cancellationToken: token).WithSplineSheetControlSurface(surface);
            var boundary = isolated._loops[0];
            var loop = face.Loops[0];
            var trims = new BrepTrim[4];
            for (var j = 0; j < trims.Length; j++)
            {
                var original = sides[i][j].Trim;
                var edge = original.Edge!.Value;
                var replacement = boundary.GetTrim(j);
                if (replacement.Edge is not { } local)
                    throw new NotSupportedException($"Refitting face {id.Index} collapsed edge {edge.Index}.");

                var candidate = isolated.GetEdge(local);
                if (candidate.Curve is not BSplineCurve section || section.ControlPoints.IndexOfAnyExcept(section.ControlPoints[0]) < 0)
                    throw new NotSupportedException($"Refitting face {id.Index} collapsed edge {edge.Index}.");
                var uv = (BSplineCurve)replacement.ParameterCurve;
                if (original.IsReversed != replacement.IsReversed)
                {
                    candidate = candidate with { Curve = section.Reverse() };
                    uv = uv.Reverse();
                }
                var previous = _edges[edge.Index];
                if (held.Contains(edge))
                {
                    // Holding preserves the original parameterization, including any non-affine edge clock.
                    trims[j] = original;
                    continue;
                }

                if (changed.Add(edge))
                {
                    edges[edge.Index] = candidate with { StartVertex = previous.StartVertex, EndVertex = previous.EndVertex,
                        Tolerance = Math.Max(candidate.Tolerance, previous.Tolerance), MassAttribute = previous.MassAttribute };
                    Assign(previous.StartVertex!.Value, candidate.Curve.Evaluate(candidate.Interval.Min));
                    Assign(previous.EndVertex!.Value, candidate.Curve.Evaluate(candidate.Interval.Max));
                }
                else
                {
                    var shared = edges[edge.Index];
                    uv = uv.Reparameterize(shared.Interval);
                    if (!shared.Curve.TryBoundLiftGap(uv, surface, out var gap, shared.Interval, resolution: Tolerance,
                            sufficientBound: Tolerance, cancellationToken: token) || gap > Tolerance)
                        throw new ArithmeticException($"The refitted charts do not agree on edge {edge.Index}.");
                    edges[edge.Index] = shared with { Tolerance = Math.Max(shared.Tolerance, gap) };
                }
                trims[j] = original with { ParameterCurve = uv };
            }
            faces[id.Index] = new BrepFace(surface, [loop], face.FirstSideIsReversed, face.MassAttribute, face.ModeledDomain)
                .WithTolerance(face.Tolerance);
            loops[loop.Index] = new(trims);
        }

        foreach (var (edge, use) in followers)
        {
            token.ThrowIfCancellationRequested();
            InstallRefitFollower(edge, use, edges[edge.Index], loops, token);
        }

        // A vertex can also meet a wire or an unedited face not incident to any shared side.
        for (var i = 0; i < edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = edges[i];
            CheckEndpoint(edge.StartVertex, edge.Interval.Min, edge, i);
            CheckEndpoint(edge.EndVertex, edge.Interval.Max, edge, i);
        }
        var result = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        foreach (var (edge, use) in followers)
        {
            token.ThrowIfCancellationRequested();
            if (!result.TryBoundEdgeTrimGap(edge, Tolerance, out _, token, usePiecewiseSplineProof: true))
                throw CannotFollowRefitSide(edge, use.Face);
        }
        return result;

        void Assign(BrepVertexId id, Point3d point)
        {
            if (assigned.Add(id))
                vertices[id.Index] = vertices[id.Index] with { Point = point };
            else if (vertices[id.Index].Point.OffsetFrom(point).Length > Tolerance)
                throw new ArithmeticException($"The fitted edges separate at vertex {id.Index}.");
        }

        void CheckEndpoint(BrepVertexId? id, double parameter, BrepEdge edge, int index)
        {
            if (id is { } vertex && assigned.Contains(vertex) &&
                edge.Curve.Evaluate(parameter).OffsetFrom(vertices[vertex.Index].Point).Length >
                Math.Max(vertices[vertex.Index].Tolerance, Math.Max(edge.Tolerance, Tolerance)))
                throw new NotSupportedException($"Edge {index} cannot follow vertex {vertex.Index}.");
        }
    }
}
