// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the redundant-boundary cleanup after Boolean assembly in SolidCore's boolean/merge/p4.rs and topology/brep/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool HasAuthoredBooleanOuterRetrace(CancellationToken cancellationToken)
    {
        try
        {
            foreach (var face in _faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (face.Loops.IsEmpty)
                    continue;
                var outer = GetLoop(face.Loops[0]);
                var firstUses = new Dictionary<BrepEdgeId, (BrepTrim Trim, int Position)>();
                for (var i = 0; i < outer.TrimCount; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = outer.GetTrim(i);
                    if (trim.Edge is not { } edge || firstUses.TryAdd(edge, (trim, i)))
                        continue;
                    var first = firstUses[edge];
                    var span = i - first.Position;
                    if (span == 1 || span == outer.TrimCount - 1 || first.Trim.IsReversed == trim.IsReversed ||
                        !IsOppositeBooleanPeriodicSeam(face.Surface, first.Trim, trim, cancellationToken))
                        return true;
                }
            }
            return false;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return true;
        }
    }

    private static bool IsOppositeBooleanPeriodicSeam(BSplineSurface surface, BrepTrim first, BrepTrim second,
        CancellationToken cancellationToken)
    {
        var domain = surface.ActiveSurfaceBounds;
        var resolution = FaceUvRegion.ReadResolution(domain);
        if (!(resolution > 0 && double.IsFinite(resolution)) ||
            !TryReadExact(first, out var a) || !TryReadExact(second, out var b))
            return false;
        return Matches(SurfaceParameterAxis.U, domain.U) || Matches(SurfaceParameterAxis.V, domain.V);

        bool Matches(SurfaceParameterAxis axis, ParameterInterval range)
        {
            if (!(range.Length > 2 * resolution) ||
                !(OnSide(a!, axis, range.Min) && OnSide(b!, axis, range.Max) ||
                  OnSide(a!, axis, range.Max) && OnSide(b!, axis, range.Min)) ||
                !surface.IsPeriodic(axis))
                return false;
            var start = axis == SurfaceParameterAxis.U ? surface.CreateIsoCurveAtU(range.Min) : surface.CreateIsoCurveAtV(range.Min);
            var end = axis == SurfaceParameterAxis.U ? surface.CreateIsoCurveAtU(range.Max) : surface.CreateIsoCurveAtV(range.Max);
            if (!start.ControlPoints.SequenceEqual(end.ControlPoints) || !start.Weights.SequenceEqual(end.Weights))
                return false;
            // Both traces must run at the same stations in the transverse coordinate.
            return MatchBooleanSpurTrims(Flatten(a!, axis), Flatten(b!, axis), resolution, cancellationToken);
        }

        bool OnSide(BSplineCurve curve, SurfaceParameterAxis axis, double side)
        {
            foreach (var point in curve.ControlPoints)
                if (Math.Abs((axis == SurfaceParameterAxis.U ? point.X : point.Y) - side) > resolution)
                    return false;
            return true;
        }

        static BSplineCurve Flatten(BSplineCurve curve, SurfaceParameterAxis axis)
        {
            var controls = curve.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
            {
                var point = controls[i];
                controls[i] = axis == SurfaceParameterAxis.U ? new(0, point.Y, point.Z) : new(point.X, 0, point.Z);
            }
            return BSplineCurve.CreateUnclamped(curve.Degree, controls, curve.Knots, curve.Weights);
        }

        static bool TryReadExact(BrepTrim trim, out BSplineCurve? curve)
        {
            var source = trim.ParameterCurve;
            curve = BrepCurveGeometry.ReadExactAffineSpline(source, new(source.DomainStart, source.DomainEnd));
            return curve is not null;
        }
    }

    private static HashSet<BrepEdgeId> ReadBooleanPlanarSpurCandidates(
        HashSet<(BrepEdgeId First, BrepEdgeId Second)> paired, BrepBooleanBoundaryOrigins origins,
        IReadOnlyList<BrepCleanupProvenanceStage> stages, CancellationToken cancellationToken)
    {
        var originals = new HashSet<(bool Other, int Edge)>();
        foreach (var (first, second) in paired)
        {
            cancellationToken.ThrowIfCancellationRequested();
            originals.Add((false, first.Index));
            originals.Add((true, second.Index));
        }
        var eligible = Array.ConvertAll(origins.Edges, originals.Contains);
        foreach (var stage in stages)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var previous = eligible;
            var mergedTarget = stage.EdgeMerge?.Target;
            // A joined edge carries more than one origin, so it is outside the isolated-section case.
            eligible = Array.ConvertAll(stage.EdgeSources, source => source != mergedTarget && previous[source]);
        }
        return Enumerable.Range(0, eligible.Length).Where(i => eligible[i]).Select(i => new BrepEdgeId(i)).ToHashSet();
    }

    private Brep RemoveBooleanPlanarPerimeterSpurs(HashSet<BrepEdgeId> sectionEdges, List<BrepCleanupProvenanceStage>? provenance,
        CancellationToken cancellationToken)
    {
        if (sectionEdges.Count == 0)
            return this;

        BrepLoop[]? loops = null;
        var trimIndices = new Dictionary<BrepFaceId, int[]>();
        var removedEdges = new HashSet<BrepEdgeId>();
        var removedTips = new HashSet<BrepVertexId>();
        (int[] Degree, HashSet<BrepVertexId> Points, HashSet<BrepEdgeId> Wires)? attachments = null;
        List<BrepEdgeUseReference>?[]? occurrences = null;

        try
        {
            for (var faceIndex = 0; faceIndex < _faces.Length; faceIndex++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var faceId = new BrepFaceId(faceIndex);
                var face = _faces[faceIndex];
                if (face.Loops.IsEmpty)
                    continue;
                var loopId = face.Loops[0];
                var loop = GetLoop(loopId);
                if (loop.TrimCount <= 2 || loop.Vertex.HasValue || ReadBooleanTrimPlane(face) is null)
                    continue;

                List<(int First, int Second, BrepEdgeId Edge, BrepVertexId Tip)>? spurs = null;
                var chartResolution = FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds);
                if (!(chartResolution > 0 && double.IsFinite(chartResolution)))
                    continue;
                for (var first = 0; first < loop.TrimCount; first++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var second = (first + 1) % loop.TrimCount;
                    var outgoing = loop.GetTrim(first);
                    var incoming = loop.GetTrim(second);
                    if (outgoing.Edge is not { } edge || !sectionEdges.Contains(edge) || incoming.Edge != edge ||
                        outgoing.IsReversed == incoming.IsReversed)
                        continue;

                    var spatial = GetEdge(edge);
                    if (spatial.MassAttribute.HasValue || spatial.StartVertex is not { } start ||
                        spatial.EndVertex is not { } end || start == end)
                        continue;
                    var tip = outgoing.IsReversed ? start : end;
                    var anchor = outgoing.IsReversed ? end : start;
                    attachments ??= ReadBooleanSpurAttachments(cancellationToken);
                    var (degree, points, wires) = attachments.Value;
                    if (degree[tip.Index] != 1 || degree[anchor.Index] <= 1 || points.Contains(tip) ||
                        wires.Contains(edge) || GetVertex(tip).MassAttribute.HasValue)
                        continue;

                    occurrences ??= WalkEdgeUses();
                    if (occurrences[edge.Index] is not { Count: 2 } uses ||
                        uses.Any(use => use.Face != faceId || use.LoopIndex != 0 ||
                            use.TrimIndex != first && use.TrimIndex != second) ||
                        !MatchBooleanSpurTrims(outgoing.ParameterCurve, incoming.ParameterCurve, chartResolution, cancellationToken))
                        continue;
                    (spurs ??= []).Add((first, second, edge, tip));
                }
                if (spurs is null)
                    continue;

                var map = new int[loop.TrimCount];
                foreach (var spur in spurs)
                    map[spur.First] = map[spur.Second] = -1;
                var trims = new List<BrepTrim>(loop.TrimCount - 2 * spurs.Count);
                for (var i = 0; i < map.Length; i++)
                {
                    if (map[i] < 0)
                        continue;
                    map[i] = trims.Count;
                    trims.Add(loop.GetTrim(i));
                }
                if (trims.Count == 0)
                    continue;
                var perimeter = new BrepLoop(trims.ToArray());
                if (ReadLoopOrientation(perimeter, chartResolution, cancellationToken, requireConnected: true, out _) !=
                    BrepLoopOrientation.Counterclockwise)
                    continue;

                loops ??= (BrepLoop[])_loops.Clone();
                loops[loopId.Index] = perimeter;
                trimIndices.Add(faceId, map);
                foreach (var spur in spurs)
                {
                    removedEdges.Add(spur.Edge);
                    removedTips.Add(spur.Tip);
                }
            }
            if (loops is null)
                return this;

            BrepEdgeUseReference[]?[]? radial = null;
            if (_authoredRadialUses is not null)
            {
                radial = (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
                for (var i = 0; i < radial.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (removedEdges.Contains(new(i)))
                        radial[i] = null;
                    else if (radial[i] is { } cycle)
                        radial[i] = cycle.Select(use => use.LoopIndex == 0 && trimIndices.TryGetValue(use.Face, out var map)
                            ? use with { TrimIndex = map[use.TrimIndex] } : use).ToArray();
                }
            }

            // Face, shell and region identities stay in place. Preserve surviving authored radial cycles.
            var edited = new Brep(_vertices, _edges, loops, _faces, _shells, _regions, radial, tolerance: Tolerance);
            var keepFaces = new bool[_faces.Length];
            Array.Fill(keepFaces, true);
            var result = BrepStitcher.KeepFaces(edited, keepFaces, out var edgeMap, out var vertexMap, keepRadialOrder: true)
                .ReanchorAuthoredRadialUses(cancellationToken);
            if (edgeMap.Count != _edges.Length - removedEdges.Count || removedEdges.Any(edgeMap.ContainsKey) ||
                vertexMap.Count != _vertices.Length - removedTips.Count || removedTips.Any(vertexMap.ContainsKey) ||
                result._shells.Length != _shells.Length || !result.IsManifoldSolid ||
                result.CheckTopology(cancellationToken).Length != 0)
                return this;

            if (provenance is not null)
            {
                var edgeSources = new int[result._edges.Length];
                foreach (var (source, target) in edgeMap)
                    edgeSources[target.Index] = source.Index;
                var vertexSources = new int[result._vertices.Length];
                foreach (var (source, target) in vertexMap)
                    vertexSources[target.Index] = source.Index;
                provenance.Add(new(Enumerable.Range(0, _faces.Length).ToArray(), edgeSources, vertexSources, null, null, null));
            }
            return result;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return this;
        }
    }

    private (int[] Degree, HashSet<BrepVertexId> Points, HashSet<BrepEdgeId> Wires)
        ReadBooleanSpurAttachments(CancellationToken cancellationToken)
    {
        var degree = new int[_vertices.Length];
        foreach (var edge in _edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edge.StartVertex is { } start)
                degree[start.Index]++;
            if (edge.EndVertex is { } end)
                degree[end.Index]++;
        }

        var points = new HashSet<BrepVertexId>();
        var wires = new HashSet<BrepEdgeId>();
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (shell.Vertex is { } point)
                points.Add(point);
            foreach (var edge in shell.WireEdges)
                wires.Add(edge);
        }
        foreach (var loop in _loops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (loop.Vertex is { } point)
                points.Add(point);
            for (var i = 0; i < loop.TrimCount; i++)
                if (loop.GetTrim(i).SingularVertex is { } singular)
                    points.Add(singular);
        }
        return (degree, points, wires);
    }

    private static bool MatchBooleanSpurTrims(ICurve3d first, ICurve3d second, double resolution,
        CancellationToken cancellationToken)
    {
        if (!(first.DomainEnd > first.DomainStart && second.DomainEnd > second.DomainStart))
            return false;
        var a = new ParameterInterval(first.DomainStart, first.DomainEnd);
        var b = new ParameterInterval(second.DomainStart, second.DomainEnd);
        if (!double.IsFinite(a.Length) || !double.IsFinite(b.Length))
            return false;
        if (ReferenceEquals(first, second))
            return true;
        // Coedges store intrinsic increasing parameters. Their opposite traversal is checked at the loop.
        if (first.TryBoundCorrespondenceGap(a, second, b, out var gap, cancellationToken: cancellationToken) && gap <= resolution)
            return true;
        if (BrepCurveGeometry.ReadExactAffineSpline(first, a) is not { } left ||
            BrepCurveGeometry.ReadExactAffineSpline(second, b) is not { } right)
            return false;
        var unit = new ParameterInterval(0, 1);
        return left.Reparameterize(unit).TryBoundCorrespondenceGap(unit, right.Reparameterize(unit), unit, out gap,
            cancellationToken: cancellationToken) && gap <= resolution;
    }
}
