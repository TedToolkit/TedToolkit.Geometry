// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts squeeze_targets and collapse_short_edges in heal/tolerance_defects.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies the condition that prevented contraction of an edge.</summary>
public enum BrepShortEdgeRefusalKind
{
    /// <summary>The edge has no two distinct endpoint vertices.</summary>
    Closed,
    /// <summary>The edge curve cannot be enclosed over its modeled interval.</summary>
    NotEnclosed,
    /// <summary>The enclosure extends beyond the edge tolerance from the target.</summary>
    TooLong,
    /// <summary>Another edge joins both of the endpoints.</summary>
    Parallel,
    /// <summary>A closed edge meets an endpoint.</summary>
    NeighborClosed,
    /// <summary>A neighbor's curve cannot be re-ended.</summary>
    NeighborCurve,
    /// <summary>A re-ended curve falls beyond its endpoint vertex tolerance.</summary>
    NeighborEndpoint,
    /// <summary>A neighbor's trim cannot be certified within half the neighbor's edge tolerance.</summary>
    NeighborFace,
    /// <summary>The new vertex cannot be certified within half its tolerance of an incident face.</summary>
    VertexFace,
    /// <summary>The edit cannot preserve the body's topology.</summary>
    Topology,
}

/// <summary>Describes a contraction that did not pass certification.</summary>
/// <param name="Edge">The candidate edge in the input snapshot.</param>
/// <param name="Kind">The failed condition.</param>
/// <param name="Bound">The failed upper bound in model units, when available.</param>
/// <param name="Neighbor">The affected edge in the input snapshot, when applicable.</param>
/// <param name="Face">The affected face, when applicable.</param>
public readonly record struct BrepShortEdgeRefusal(BrepEdgeId Edge, BrepShortEdgeRefusalKind Kind,
    double? Bound = null, BrepEdgeId? Neighbor = null, BrepFaceId? Face = null);

/// <summary>Represents the trim certificate of a re-ended edge.</summary>
/// <param name="Edge">The re-ended edge in the input snapshot.</param>
/// <param name="FaceGapBound">The greatest certified gap to its face trims in model units, or zero for a wire.</param>
public readonly record struct BrepReendedEdge(BrepEdgeId Edge, double FaceGapBound);

/// <summary>Reports one certified contraction. Its IDs refer to the input snapshot.</summary>
/// <param name="Edge">The removed edge.</param>
/// <param name="Survivor">The vertex kept at the new position.</param>
/// <param name="Removed">The vertex that was merged into the survivor.</param>
/// <param name="Target">The new vertex position.</param>
/// <param name="EdgeDistanceBound">The bound on the removed curve's distance from the target in model units.</param>
/// <param name="VertexMovementBound">The bound on the movement of the kept vertex in model units.</param>
/// <param name="ReendedEdges">The re-ended neighbors and their certified face gaps.</param>
public sealed record BrepShortEdgeCollapse(BrepEdgeId Edge, BrepVertexId Survivor, BrepVertexId Removed, Point3d Target,
    double EdgeDistanceBound, double VertexMovementBound, IReadOnlyList<BrepReendedEdge> ReendedEdges);

/// <summary>Represents a candidate body and the evidence for a contraction pass.</summary>
/// <param name="Body">The output snapshot, or the input snapshot if no edge was removed.</param>
/// <param name="Collapses">The contractions in the order applied.</param>
/// <param name="Refusals">The last refusal for each surviving candidate that was refused.</param>
public sealed record BrepShortEdgeResult(Brep Body, IReadOnlyList<BrepShortEdgeCollapse> Collapses,
    IReadOnlyList<BrepShortEdgeRefusal> Refusals);

public sealed partial class Brep
{
    /// <summary>Gets fixed contraction targets for clusters of vertices joined by tolerance-short edges.</summary>
    /// <param name="cancellationToken">Cancels the search for clusters.</param>
    /// <returns>The center of the cluster's bounding box for each participating input vertex.</returns>
    public IReadOnlyDictionary<BrepVertexId, Point3d> FindShortEdgeTargets(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var parents = Enumerable.Range(0, _vertices.Length).ToArray();
        var active = new bool[parents.Length];
        foreach (var edge in _edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsShortEdgeCandidate(edge, out var a, out var b))
                continue;
            active[a.Index] = active[b.Index] = true;
            var first = FindRoot(a.Index);
            var second = FindRoot(b.Index);
            parents[Math.Max(first, second)] = Math.Min(first, second);
        }
        var boxes = new Dictionary<int, Bounds3d>();
        for (var i = 0; i < parents.Length; i++)
        {
            if (!active[i])
                continue;
            var root = FindRoot(i);
            var point = _vertices[i].Point;
            boxes[root] = boxes.TryGetValue(root, out var box) ? box.Include(point) : new(point);
        }
        var targets = new Dictionary<BrepVertexId, Point3d>();
        for (var i = 0; i < parents.Length; i++)
        {
            if (!active[i])
                continue;
            var box = boxes[FindRoot(i)];
            targets.Add(new(i), CollapseMidpoint(box.Min, box.Max));
        }
        return new System.Collections.ObjectModel.ReadOnlyDictionary<BrepVertexId, Point3d>(targets);

        int FindRoot(int index)
        {
            while (parents[index] != index)
            {
                parents[index] = parents[parents[index]];
                index = parents[index];
            }
            return index;
        }
    }

    /// <summary>Contracts one edge when its curve, re-ended neighbors, and incident trims pass certification.</summary>
    /// <param name="edge">The edge in this snapshot.</param>
    /// <param name="target">The new vertex position. The endpoint midpoint is used when omitted.</param>
    /// <param name="cancellationToken">Cancels contraction and certification.</param>
    /// <returns>A contracted candidate or a refusal with the input snapshot.</returns>
    /// <remarks>The endpoint with greater tolerance is kept. Ties keep the intrinsic start.
    /// Success preserves face supports and stored tolerances. A face can be left with a two-edge loop.
    /// The first edge of a wire shell can be replaced only by an edge incident to the removed vertex.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside this snapshot or the target is nonfinite.</exception>
    public BrepShortEdgeResult CollapseShortEdge(BrepEdgeId edge, Point3d? target = null,
        CancellationToken cancellationToken = default)
    {
        if (target is { IsFinite: false })
            throw new ArgumentOutOfRangeException(nameof(target));
        return TryCollapseShortEdge(edge, target, out var result, out var collapse, out var refusal, cancellationToken)
            ? new(result, Array.AsReadOnly(new[] { collapse! }), [])
            : new(this, [], Array.AsReadOnly(new[] { refusal }));
    }

    /// <summary>Contracts certified tolerance-short edges, retrying candidates after their neighbors change.</summary>
    /// <param name="cancellationToken">Cancels the pass and its certifications.</param>
    /// <returns>The contracted snapshot and reports referring to its input IDs.</returns>
    /// <remarks>Cluster targets are computed once from the input. Edge IDs are visited in input order.
    /// A successful contraction can leave a face with a two-edge loop.</remarks>
    public BrepShortEdgeResult CollapseShortEdges(CancellationToken cancellationToken = default)
    {
        var targets = FindShortEdgeTargets(cancellationToken);
        var collapses = new List<BrepShortEdgeCollapse>();
        var refusals = new SortedDictionary<int, BrepShortEdgeRefusal>();
        var body = CollapseShortEdges(new(this), targets, collapses, refusals, cancellationToken);
        return new(body, collapses.AsReadOnly(), Array.AsReadOnly(refusals.Values.ToArray()));
    }

    private Brep CollapseShortEdges(ToleranceRepairOrder order, IReadOnlyDictionary<BrepVertexId, Point3d> targets,
        List<BrepShortEdgeCollapse> collapses, SortedDictionary<int, BrepShortEdgeRefusal> refusals,
        CancellationToken cancellationToken)
    {
        var edges = order.Edges;
        var vertices = order.Vertices;
        if (edges.Count == 0)
            return this;
        var traversal = edges.Order().ToArray();
        var indices = new int[traversal[^1] + 1];
        for (var index = 0; index < edges.Count; index++)
            indices[edges[index]] = index;
        var body = this;
        HashSet<int>? dirty = null;
        while (true)
        {
            var touched = new HashSet<int>();
            foreach (var source in traversal)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var index = indices[source];
                if (index < 0)
                    continue;
                var edge = new BrepEdgeId(index);
                if (!body.IsShortEdgeCandidate(body.GetEdge(edge), out var a, out var b) ||
                    (dirty is not null && !dirty.Contains(vertices[a.Index]) && !dirty.Contains(vertices[b.Index])))
                    continue;
                var first = new BrepVertexId(Math.Min(vertices[a.Index], vertices[b.Index]));
                var second = new BrepVertexId(Math.Max(vertices[a.Index], vertices[b.Index]));
                Point3d? target = targets.TryGetValue(first, out var point) || targets.TryGetValue(second, out point)
                    ? point : null;
                if (!body.TryCollapseShortEdge(edge, target, out var next, out var repair, out var refusal, cancellationToken))
                {
                    refusals[source] = refusal with
                    {
                        Edge = new(source),
                        Neighbor = refusal.Neighbor is { } neighbor ? new(edges[neighbor.Index]) : null,
                        Face = refusal.Face is { } face ? order.Faces[face.Index] : null,
                    };
                    continue;
                }

                var collapse = repair!;
                var survivor = vertices[collapse.Survivor.Index];
                touched.Add(survivor);
                foreach (var item in collapse.ReendedEdges)
                {
                    var neighbor = body.GetEdge(item.Edge);
                    touched.Add(vertices[neighbor.StartVertex!.Value.Index]);
                    touched.Add(vertices[neighbor.EndVertex!.Value.Index]);
                }
                collapses.Add(collapse with
                {
                    Edge = new(source),
                    Survivor = new(survivor),
                    Removed = new(vertices[collapse.Removed.Index]),
                    ReendedEdges = Array.AsReadOnly(collapse.ReendedEdges.Select(item =>
                        item with { Edge = new(edges[item.Edge.Index]) }).ToArray()),
                });
                refusals.Remove(source);
                edges.RemoveAt(index);
                indices[source] = -1;
                for (var shifted = index; shifted < edges.Count; shifted++)
                    indices[edges[shifted]] = shifted;
                vertices.RemoveAt(collapse.Removed.Index);
                body = next;
            }
            if (touched.Count == 0)
                return body;
            dirty = touched;
        }
    }

    private bool TryCollapseShortEdge(BrepEdgeId id, Point3d? target, out Brep body, out BrepShortEdgeCollapse? collapse,
        out BrepShortEdgeRefusal refusal, CancellationToken cancellationToken, double? certifiedCurveBound = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        body = this;
        collapse = null;
        var edge = GetEdge(id);
        if (!TryGetOpenCollapseEnds(edge, out var survivor, out var removed))
        {
            refusal = new(id, BrepShortEdgeRefusalKind.Closed);
            return false;
        }
        if (GetVertex(survivor).Tolerance < GetVertex(removed).Tolerance)
            (survivor, removed) = (removed, survivor);
        var kept = GetVertex(survivor);
        var point = target ?? CollapseMidpoint(kept.Point, GetVertex(removed).Point);
        // The healing pass already enclosed each span against the same midpoint.
        double bound;
        if (certifiedCurveBound is { } certified)
            bound = certified;
        else
        {
            if (!ClearanceSearch.TryGetCurveBounds(edge.Curve, edge.Interval, out var enclosure))
            {
                refusal = new(id, BrepShortEdgeRefusalKind.NotEnclosed);
                return false;
            }
            bound = ClearanceSearch.UpperDistance(enclosure, new(point));
        }
        if (!double.IsFinite(bound) || bound > edge.Tolerance)
        {
            refusal = new(id, BrepShortEdgeRefusalKind.TooLong, bound);
            return false;
        }
        var updated = (BrepEdge[])_edges.Clone();
        var trims = new Dictionary<(BrepLoopId Loop, int Trim), CertifiedReplacementTrim>();
        var neighbors = new List<BrepReendedEdge>();
        for (var index = 0; index < _edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (index == id.Index)
                continue;
            var neighbor = _edges[index];
            var atStart = neighbor.StartVertex == survivor || neighbor.StartVertex == removed;
            var atEnd = neighbor.EndVertex == survivor || neighbor.EndVertex == removed;
            if (!atStart && !atEnd)
                continue;
            var key = new BrepEdgeId(index);
            if (!TryGetOpenCollapseEnds(neighbor, out _, out _))
            {
                refusal = new(id, BrepShortEdgeRefusalKind.NeighborClosed, Neighbor: key);
                return false;
            }
            if (atStart && atEnd)
            {
                refusal = new(id, BrepShortEdgeRefusalKind.Parallel, Neighbor: key);
                return false;
            }
            if (!TryReendCollapseCurve(neighbor, point, atStart, out var newCurve, out var spline))
            {
                refusal = new(id, BrepShortEdgeRefusalKind.NeighborCurve, Neighbor: key);
                return false;
            }

            var nearGap = CollapseDistance(point, spline!.ControlPoints[atStart ? 0 : ^1]);
            var far = GetVertex((atStart ? neighbor.EndVertex : neighbor.StartVertex)!.Value);
            var farGap = CollapseDistance(far.Point, spline.ControlPoints[atStart ? ^1 : 0]);
            var vertexLimit = kept.Tolerance / 2;
            if (!(nearGap <= vertexLimit && farGap <= far.Tolerance))
            {
                refusal = new(id, BrepShortEdgeRefusalKind.NeighborEndpoint, nearGap > vertexLimit ? nearGap : farGap, key);
                return false;
            }
            if (!TryCertifyReplacementTrims(key, spline, neighbor.Tolerance / 2, out var repaired, out var failed, cancellationToken))
            {
                refusal = new(id, BrepShortEdgeRefusalKind.NeighborFace, failed.Bound, key, failed.Face);
                return false;
            }
            var gap = 0d;
            foreach (var (location, trim) in repaired)
            {
                var vertexGap = Math.BitIncrement(trim.Gap + nearGap);
                if (!(vertexGap <= vertexLimit))
                {
                    refusal = new(id, BrepShortEdgeRefusalKind.VertexFace, vertexGap, key, trim.Face);
                    return false;
                }
                trims.Add(location, trim);
                gap = Math.Max(gap, trim.Gap);
            }
            updated[index] = neighbor with
            {
                Curve = newCurve!,
                Interval = new(spline.DomainStart, spline.DomainEnd),
                StartVertex = atStart ? survivor : neighbor.StartVertex,
                EndVertex = atEnd ? survivor : neighbor.EndVertex,
                CurveLabel = null,
            };
            neighbors.Add(new(key, gap));
        }

        var candidate = BuildLocalHealingTopology(id, survivor, removed, kept with { Point = point }, updated, trims, cancellationToken);
        if (candidate is null || candidate.CheckTopology(cancellationToken).Length != 0 ||
            (IsManifoldSolid && !candidate.IsManifoldSolid))
        {
            refusal = new(id, BrepShortEdgeRefusalKind.Topology);
            return false;
        }
        body = candidate;
        collapse = new(id, survivor, removed, point, bound, CollapseDistance(kept.Point, point), neighbors.AsReadOnly());
        refusal = default;
        return true;
    }

    private Brep? BuildLocalHealingTopology(BrepEdgeId? collapsed, BrepVertexId survivor, BrepVertexId? removed, BrepVertex survivorValue,
        BrepEdge[] updated, Dictionary<(BrepLoopId Loop, int Trim), CertifiedReplacementTrim>? replacements,
        CancellationToken cancellationToken, BrepShellId? removedPointShell = null)
    {
        var vertices = new BrepVertex[_vertices.Length - (removed.HasValue ? 1 : 0)];
        for (var i = 0; i < _vertices.Length; i++)
        {
            var id = new BrepVertexId(i);
            if (id != removed)
                vertices[MapVertex(id)!.Value.Index] = id == survivor ? survivorValue : _vertices[i];
        }
        var edges = new BrepEdge[updated.Length - (collapsed.HasValue ? 1 : 0)];
        for (var i = 0; i < updated.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id != collapsed)
                edges[MapEdge(id).Index] = updated[i] with
                {
                    StartVertex = MapVertex(updated[i].StartVertex),
                    EndVertex = MapVertex(updated[i].EndVertex),
                };
        }
        var positions = new int[_loops.Length][];
        var loops = new BrepLoop[_loops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = _loops[i];
            var kept = new List<BrepTrim>(loop.TrimCount);
            positions[i] = new int[loop.TrimCount];
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                if (collapsed.HasValue && trim.Edge == collapsed)
                    continue;
                if (replacements is not null && replacements.TryGetValue((new(i), j), out var replacement))
                    trim = trim with { ParameterCurve = replacement.Curve };
                positions[i][j] = kept.Count;
                kept.Add(trim.Edge is { } edge ? trim with { Edge = MapEdge(edge) } :
                    trim with { SingularVertex = MapVertex(trim.SingularVertex) });
            }
            var point = loop.TrimCount > 0 && kept.Count == 0 ? survivor : loop.Vertex;
            loops[i] = new(kept.ToArray(), MapVertex(point));
        }
        var shells = new BrepShell[_shells.Length - (removedPointShell.HasValue ? 1 : 0)];
        for (var i = 0; i < _shells.Length; i++)
        {
            if (i == removedPointShell?.Index)
                continue;
            var shell = _shells[i];
            var wires = shell.WireEdges.ToArray().Where(edge => edge != collapsed).ToArray();
            if (shell.Faces.IsEmpty && !shell.WireEdges.IsEmpty && shell.WireEdges[0] == collapsed &&
                (removed.HasValue || wires.Length != 0))
            {
                // A wire shell's first edge must move to a surviving use at the deleted vertex.
                var anchor = removed ?? survivor;
                var replacement = Array.FindIndex(wires, id =>
                    _edges[id.Index].StartVertex == anchor || _edges[id.Index].EndVertex == anchor);
                if (replacement < 0)
                    return null;
                var head = wires[replacement];
                Array.Copy(wires, 0, wires, 1, replacement);
                wires[0] = head;
            }
            var point = !removed.HasValue && shell.Faces.IsEmpty && wires.Length == 0 &&
                collapsed is { } deletedEdge && shell.WireEdges.Contains(deletedEdge) ? survivor : shell.Vertex;
            var vertex = MapVertex(point);
            if (shell.Faces.IsEmpty && wires.Length == 0 && vertex is null)
                return null;
            shells[MapShell(new(i)).Index] = new(shell.Region, shell.Faces.ToArray(), Array.ConvertAll(wires, MapEdge), vertex);
        }
        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var i = 0; i < _authoredRadialUses.Length; i++)
                if (i != collapsed?.Index && _authoredRadialUses[i] is { } cycle)
                    radial[MapEdge(new(i)).Index] = cycle.Select(use =>
                    {
                        var loop = GetFace(use.Face).Loops[use.LoopIndex];
                        return use with { TrimIndex = positions[loop.Index][use.TrimIndex] };
                    }).ToArray();
        }
        var regions = removedPointShell is null ? _regions : _regions.Select(region => new BrepRegion(region.IsExterior,
            region.Shells.ToArray().Where(shell => shell != removedPointShell).Select(MapShell).ToArray(), region.IsVoid)).ToArray();
        return new Brep(vertices, edges, loops, _faces, shells, regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);

        BrepEdgeId MapEdge(BrepEdgeId id) => new(id.Index - (collapsed is { } drop && id.Index > drop.Index ? 1 : 0));
        BrepShellId MapShell(BrepShellId id) => new(id.Index - (removedPointShell is { } drop && id.Index > drop.Index ? 1 : 0));

        BrepVertexId? MapVertex(BrepVertexId? id)
        {
            if (removed.HasValue && id == removed)
                id = survivor;
            return id is { } vertex ? new(vertex.Index - (removed is { } drop && vertex.Index > drop.Index ? 1 : 0)) : null;
        }
    }

    private bool IsShortEdgeCandidate(BrepEdge edge, out BrepVertexId first, out BrepVertexId last) =>
        TryGetOpenCollapseEnds(edge, out first, out last) &&
        CollapseDistance(GetVertex(first).Point, GetVertex(last).Point) <= edge.Tolerance;

    private static bool TryGetOpenCollapseEnds(BrepEdge edge, out BrepVertexId first, out BrepVertexId last)
    {
        first = edge.StartVertex.GetValueOrDefault();
        last = edge.EndVertex.GetValueOrDefault();
        return edge.StartVertex.HasValue && edge.EndVertex.HasValue && first != last;
    }

    private static bool TryReendCollapseCurve(BrepEdge edge, Point3d point, bool atStart, out ICurve3d? curve,
        out BSplineCurve? spline)
    {
        curve = null;
        spline = null;
        try
        {
            if (edge.Curve is Line3d or LineSegment3d)
            {
                var far = edge.Curve.Evaluate(atStart ? edge.Interval.Max : edge.Interval.Min);
                if (point == far)
                    return false;
                var line = atStart ? new LineSegment3d(point, far) : new LineSegment3d(far, point);
                spline = line.ToBSplineCurve();
                curve = line;
                return true;
            }
            var source = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval);
            if (source is null && edge.Curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d)
                source = BrepCurveGeometry.ToBoundedSpline(edge, 0);
            if (source is null || !source.IsClamped || source.Degree == 0)
                return false;
            var controls = source.ControlPoints.ToArray();
            controls[atStart ? 0 : ^1] = point;
            curve = spline = BSplineCurve.FromControlNet(source.Degree, controls, source.Knots, source.Weights);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static Point3d CollapseMidpoint(Point3d a, Point3d b) =>
        new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5), double.Lerp(a.Z, b.Z, .5));

    private static double CollapseDistance(Point3d a, Point3d b) => a == b ? 0 :
        (new RoundedVector3d(a) - new RoundedVector3d(b)).Length().High;
}
