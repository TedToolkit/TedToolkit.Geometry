// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the edge and trim subdivision in topology/brep/p9.rs and p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Each cut references a vertex in the proposed snapshot. The default keeps the lower child at the original ID.
    internal (Brep Body, Dictionary<BrepEdgeId, BrepEdgeId[]> EdgePieces) ApplyBoundarySplits(BrepVertex[] vertices,
        Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>> cuts, CancellationToken cancellationToken,
        bool preserveMatchedTrimParameters = false, double? trimContactTolerance = null, bool cleanPoleTrimEnds = false,
        IReadOnlyList<BrepEdgeId>? orderedSweepSites = null)
    {
        var pieces = new Dictionary<BrepEdgeId, BrepEdgeId[]>();
        if (cuts.Count == 0)
            return (this, pieces);
        var edges = new List<BrepEdge>(_edges);
        IEnumerable<BrepEdgeId> sequence = orderedSweepSites is not null
            ? orderedSweepSites : cuts.Keys.OrderBy(edge => edge.Index);
        foreach (var edgeId in sequence)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var original = GetEdge(edgeId);
            if (original.EndVertex is not { } final)
                throw new ArgumentException("A split edge must have a final vertex.", nameof(cuts));
            var sites = cuts[edgeId];
            var children = new BrepEdgeId[sites.Count + 1];
            var retained = orderedSweepSites is null || IsNativeSweepBoundaryPrimaryIncreasing(edgeId) ? 0 : sites.Count;
            children[retained] = edgeId;
            var parameter = original.Interval.Min;
            var from = original.StartVertex;
            for (var i = 0; i <= sites.Count; i++)
            {
                var end = i < sites.Count ? sites[i] : (Parameter: original.Interval.Max, Vertex: final);
                if (from is null || !(parameter < end.Parameter && end.Parameter <= original.Interval.Max) ||
                    (uint)end.Vertex.Index >= (uint)vertices.Length)
                    throw new ArgumentException("Each boundary split must identify a vertex and an increasing interior parameter.", nameof(cuts));
                var child = original with { Interval = new(parameter, end.Parameter), StartVertex = from, EndVertex = end.Vertex };
                // make_vertex_split_edge_with_curve_identity_state keeps the child
                // first along the primary use at the preceding position in edge order.
                if (original.HeldEdgeOrder is { } order && i != (order.PrimaryIncreasing ? 0 : sites.Count))
                    child = child with { HeldEdgeOrder = order with { OriginalOrder = -1 } };
                if (i == retained)
                    edges[edgeId.Index] = child;
                else
                {
                    children[i] = new(edges.Count);
                    edges.Add(child);
                }
                parameter = end.Parameter;
                from = end.Vertex;
            }
            pieces.Add(edgeId, children);
        }

        var loops = (BrepLoop[])_loops.Clone();
        var starts = new int[]?[_loops.Length];
        var supports = trimContactTolerance.HasValue ? new BSplineSurface?[loops.Length] : null;
        var owners = cleanPoleTrimEnds && preserveMatchedTrimParameters ? new Dictionary<int, BrepFace?>() : null;
        if (supports is not null || owners is not null)
            foreach (var face in _faces)
                foreach (var id in face.Loops)
                {
                    if (supports is not null)
                        supports[id.Index] = face.Surface;
                    if (owners is not null && !owners.TryAdd(id.Index, face))
                        owners[id.Index] = null;
                }
        for (var loopId = 0; loopId < loops.Length; loopId++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = loops[loopId];
            var affected = false;
            foreach (var edge in loop.Edges)
                if (pieces.ContainsKey(edge.Edge))
                {
                    affected = true;
                    break;
                }
            if (!affected)
                continue;
            var indices = new int[loop.TrimCount];
            var trims = new List<BrepTrim>();
            for (var i = 0; i < indices.Length; i++)
            {
                var trim = loop.GetTrim(i);
                indices[i] = trims.Count;
                if (trim.Edge is { } edge && pieces.TryGetValue(edge, out var children))
                {
                    var interval = GetEdge(edge).Interval;
                    if (supports?[loopId] is { } surface && trimContactTolerance is { } tolerance)
                        AppendSpatialSplitTrims(trims, trim, children, edges, vertices, interval, surface, tolerance);
                    else
                        AppendSplitTrims(trims, trim, children, edges, interval, preserveMatchedTrimParameters,
                            owners?.GetValueOrDefault(loopId), Tolerance, cancellationToken);
                }
                else
                    trims.Add(trim);
            }
            starts[loopId] = indices;
            loops[loopId] = new(trims.ToArray(), loop.Vertex);
        }

        var shells = (BrepShell[])_shells.Clone();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            if (shell.WireEdges.IsEmpty)
                continue;
            var wires = new List<BrepEdgeId>();
            foreach (var edge in shell.WireEdges)
                if (pieces.TryGetValue(edge, out var children))
                    wires.AddRange(children);
                else
                    wires.Add(edge);
            if (wires.Count != shell.WireEdges.Length)
                shells[i] = new(shell.Region, shell.Faces.ToArray(), wires.ToArray(), shell.Vertex);
        }

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[edges.Count];
            for (var i = 0; i < _authoredRadialUses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_authoredRadialUses[i] is not { } cycle)
                    continue;
                var original = new BrepEdgeId(i);
                var children = pieces.GetValueOrDefault(original) ?? [original];
                for (var child = 0; child < children.Length; child++)
                {
                    var rewritten = new BrepEdgeUseReference[cycle.Length];
                    for (var useIndex = 0; useIndex < cycle.Length; useIndex++)
                    {
                        var use = cycle[useIndex];
                        var loopId = GetFace(use.Face).Loops[use.LoopIndex];
                        var loop = _loops[loopId.Index];
                        var first = starts[loopId.Index]?[use.TrimIndex] ?? use.TrimIndex;
                        var offset = loop.GetTrim(use.TrimIndex).IsReversed ? children.Length - 1 - child : child;
                        rewritten[useIndex] = use with { TrimIndex = first + offset };
                    }
                    radial[children[child].Index] = rewritten;
                }
            }
        }

        return (new(vertices, edges.ToArray(), loops, _faces, shells, _regions, radial, tolerance: Tolerance), pieces);
    }

    private static void AppendSpatialSplitTrims(List<BrepTrim> trims, BrepTrim trim, IReadOnlyList<BrepEdgeId> pieces,
        IReadOnlyList<BrepEdge> edges, BrepVertex[] vertices, ParameterInterval spatialRange, BSplineSurface surface, double tolerance)
    {
        var curve = trim.ParameterCurve;
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var chart = surface.ActiveSurfaceBounds;
        var periodicU = surface.IsPeriodic(SurfaceParameterAxis.U);
        var periodicV = surface.IsPeriodic(SurfaceParameterAxis.V);
        var matched = spatialRange.HasSameBounds(range.Min, range.Max);
        var sites = new double[pieces.Count + 1];
        sites[0] = range.Min;
        sites[^1] = range.Max;
        for (var i = 1; i < pieces.Count; i++)
        {
            var child = edges[pieces[i].Index];
            var vertex = vertices[child.StartVertex!.Value.Index];
            var parameter = matched ? child.Interval.Min : range.Evaluate((child.Interval.Min - spatialRange.Min) / spatialRange.Length);
            var uv = curve.Evaluate(parameter);
            var seed = new Point2d(uv.X, uv.Y);
            // Spatial and UV curves can reach the same point at different fractions of their domains.
            var scale = Math.Max(1, vertex.Point.OffsetFrom(default).MaximumMagnitude);
            var canonical = Wrap(seed);
            if (surface.EvaluateForTrim(canonical).Point.OffsetFrom(vertex.Point).Length > 64 * (double.BitIncrement(1d) - 1) * scale)
            {
                var limit = Math.Max(vertex.Tolerance, tolerance);
                if (!surface.TryDropPointFromSeed(vertex.Point, chart, chart.Clamp(canonical), out var drop) || drop.Distance > limit)
                    throw new ArithmeticException("The boundary split vertex could not be located on an incident support.");
                var u = periodicU ? Lift(drop.Parameters.X, seed.X, chart.Width) : drop.Parameters.X;
                var v = periodicV ? Lift(drop.Parameters.Y, seed.Y, chart.Height) : drop.Parameters.Y;
                var target = new Point3d(u, v, 0);
                var hit = curve.DropPoint(target, new(InitialParameter: parameter),
                    new(sites[i - 1], range.Max)).Solution;
                if (hit is not { } contact ||
                    surface.EvaluateForTrim(Wrap(new(contact.Point.X, contact.Point.Y))).Point.OffsetFrom(vertex.Point).Length > limit)
                    throw new ArithmeticException("The boundary split vertex could not be located on an incident trim.");
                parameter = contact.Parameters.Min;
            }
            if (!(sites[i - 1] < parameter && parameter < range.Max))
                throw new ArithmeticException("The mapped trim split parameters are not strictly increasing.");
            sites[i] = parameter;
        }

        var source = curve is BoundedUvCurve bounded ? bounded.Source : curve;
        for (var i = 0; i < pieces.Count; i++)
        {
            var index = trim.IsReversed ? pieces.Count - 1 - i : i;
            trims.Add(trim with { Edge = pieces[index], ParameterCurve = new BoundedUvCurve(source, new(sites[index], sites[index + 1])) });
        }

        Point2d Wrap(Point2d uv) => new(
            periodicU && !chart.U.Contains(uv.X) ? PeriodicParameterMath.WrapInto(uv.X, chart.U) : uv.X,
            periodicV && !chart.V.Contains(uv.Y) ? PeriodicParameterMath.WrapInto(uv.Y, chart.V) : uv.Y);

        static double Lift(double parameter, double reference, double period) =>
            Math.FusedMultiplyAdd(Math.Round((reference - parameter) / period), period, parameter);
    }

    internal static void AppendSplitTrims(List<BrepTrim> trims, BrepTrim trim, IReadOnlyList<BrepEdgeId> pieces,
        IReadOnlyList<BrepEdge> edges, ParameterInterval original, bool preserveMatchedTrimParameters = false,
        BrepFace? owner = null, double bodyTolerance = 0, CancellationToken cancellationToken = default)
    {
        var curve = trim.ParameterCurve;
        var matched = preserveMatchedTrimParameters && curve.DomainStart == original.Min && curve.DomainEnd == original.Max;
        var source = curve is BoundedUvCurve bounded ? bounded.Source : curve;
        for (var i = 0; i < pieces.Count; i++)
        {
            var id = pieces[trim.IsReversed ? pieces.Count - 1 - i : i];
            var child = edges[id.Index];
            var interval = child.Interval;
            var regularized = matched && owner is not null
                ? TryRegularizeBoundarySplitTrim(owner, source, child, bodyTolerance, cancellationToken)
                : null;
            trims.Add(trim with
            {
                Edge = id,
                ParameterCurve = matched
                    ? new BoundedUvCurve(regularized ?? source, interval)
                    : new NormalizedCurveSpan(curve, (interval.Min - original.Min) / original.Length,
                        (interval.Max - original.Min) / original.Length),
            });
        }
    }
}
