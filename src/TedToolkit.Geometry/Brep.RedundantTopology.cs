// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts remove_topological_edges_and_vertices in SolidCore's topology/brep/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Removes redundant face boundaries and two-edge vertices while preserving modeled geometry.</summary>
    /// <param name="keepEdges">Edge IDs in this snapshot to retain, including their endpoints.</param>
    /// <param name="keepVertices">Vertex IDs in this snapshot to retain.</param>
    /// <param name="cancellationToken">Cancels face and edge reconstruction.</param>
    /// <returns>A compacted snapshot, or the original when no eligible topology can be removed.</returns>
    /// <remarks>The supported face merges use a common affine plane, certified spline coverage including
    /// fractional-linear charts, or compatible periodic bands.
    /// A face-side interface between distinct regions remains separate from a coincident boundary with different region ownership.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A retained entity ID is outside the original snapshot.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public Brep RemoveRedundantTopology(ReadOnlySpan<BrepEdgeId> keepEdges = default,
        ReadOnlySpan<BrepVertexId> keepVertices = default, CancellationToken cancellationToken = default) =>
        RemoveRedundantTopologyCore(keepEdges, keepVertices, joinPlanarSplineEdges: false, cancellationToken);

    internal Brep RemoveRedundantTopologyWithProvenance(ReadOnlySpan<BrepEdgeId> keepEdges,
        ReadOnlySpan<BrepVertexId> keepVertices, List<BrepCleanupProvenanceStage> stages, CancellationToken cancellationToken) =>
        RemoveRedundantTopologyCore(keepEdges, keepVertices, joinPlanarSplineEdges: false, cancellationToken, provenance: stages);

    private Brep RemoveRedundantTopologyCore(ReadOnlySpan<BrepEdgeId> keepEdges, ReadOnlySpan<BrepVertexId> keepVertices,
        bool joinPlanarSplineEdges, CancellationToken cancellationToken, CompactionLineage? lineage = null,
        List<BrepCleanupProvenanceStage>? provenance = null, bool requireExactLineage = false,
        BooleanCapCleanupPair? booleanCapPair = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var retainedEdges = new HashSet<BrepEdgeId>();
        var retainedVertices = new HashSet<BrepVertexId>();
        foreach (var id in keepEdges)
        {
            if ((uint)id.Index >= _edges.Length)
                throw new ArgumentOutOfRangeException(nameof(keepEdges));
            retainedEdges.Add(id);
        }
        foreach (var id in keepVertices)
        {
            if ((uint)id.Index >= _vertices.Length)
                throw new ArgumentOutOfRangeException(nameof(keepVertices));
            retainedVertices.Add(id);
        }

        var liveEdges = Enumerable.Range(0, _edges.Length).Select(i => (BrepEdgeId?)new BrepEdgeId(i)).ToArray();
        var liveVertices = Enumerable.Range(0, _vertices.Length).Select(i => (BrepVertexId?)new BrepVertexId(i)).ToArray();
        var capCharts = booleanCapPair is { } pair
            ? new Dictionary<BSplineSurface, PlanarSurface3d>(ReferenceEqualityComparer.Instance)
            {
                [pair.FirstForm] = pair.FirstPlane,
                [pair.SecondForm] = pair.SecondPlane,
            }
            : null;
        var body = this;
        for (var i = 0; i < liveEdges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (liveEdges[i] is { } edge && !retainedEdges.Contains(edge) &&
                body.TryRemoveFaceBoundary(edge, retainedEdges, retainedVertices, cancellationToken, capCharts) is { } edit)
                Apply(edit);
        }
        for (var i = 0; i < liveVertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (liveVertices[i] is { } vertex && !retainedVertices.Contains(vertex) &&
                (body.TryRemoveVertexLoop(vertex) ?? body.TryJoinAtVertex(vertex, retainedEdges, joinPlanarSplineEdges, cancellationToken)) is { } edit)
                Apply(edit);
        }
        return body;

        void Apply(RedundantTopologyEdit edit)
        {
            if (requireExactLineage && !edit.HasExactLineage)
                return;
            if (retainedEdges.Any(id => !edit.Edges.ContainsKey(id)) || retainedVertices.Any(id => !edit.Vertices.ContainsKey(id)))
                return;
            lineage?.Apply(edit);
            if (provenance is not null)
            {
                if (!edit.HasExactLineage)
                    throw new NotSupportedException("This topology edit cannot report exact entity origins.");
                var edgeSources = new int[edit.Body.Edges.Length];
                foreach (var (before, after) in edit.Edges)
                    edgeSources[after.Index] = before.Index;
                var vertexSources = new int[edit.Body.Vertices.Length];
                foreach (var (before, after) in edit.Vertices)
                    vertexSources[after.Index] = before.Index;
                var faceSources = Enumerable.Range(0, body.Faces.Length)
                    .Where(i => i != edit.MergeFaces?.Source.Index).ToArray();
                provenance.Add(new(faceSources, edgeSources, vertexSources,
                    edit.MergeFaces is { } faces ? new(BrepProvenanceEditKind.Merge, faces.Source.Index, faces.Target.Index) : null,
                    edit.MergeEdges is { } edges ? new(BrepProvenanceEditKind.Merge, edges.Source.Index, edges.Target.Index) : null,
                    edit.MergeVertices is { } vertices ? new(BrepProvenanceEditKind.Merge, vertices.Source.Index, vertices.Target.Index) : null));
            }
            if (capCharts is not null && edit.RetainedCapPlane is { } plane && edit.MergeFaces is { } merge)
            {
                var retained = new BrepFaceId(merge.Target.Index - (merge.Source.Index < merge.Target.Index ? 1 : 0));
                capCharts[edit.Body.GetFace(retained).Surface] = plane;
            }
            body = edit.Body;
            for (var i = 0; i < liveEdges.Length; i++)
                if (liveEdges[i] is { } id)
                    liveEdges[i] = edit.Edges.TryGetValue(id, out var mapped) ? mapped : null;
            for (var i = 0; i < liveVertices.Length; i++)
                if (liveVertices[i] is { } id)
                    liveVertices[i] = edit.Vertices.TryGetValue(id, out var mapped) ? mapped : null;
            retainedEdges = retainedEdges.Where(edit.Edges.ContainsKey).Select(id => edit.Edges[id]).ToHashSet();
            retainedVertices = retainedVertices.Where(edit.Vertices.ContainsKey).Select(id => edit.Vertices[id]).ToHashSet();
        }
    }

    private sealed record RedundantTopologyEdit(Brep Body, Dictionary<BrepEdgeId, BrepEdgeId> Edges,
        Dictionary<BrepVertexId, BrepVertexId> Vertices)
    {
        internal (BrepFaceId Source, BrepFaceId Target)? MergeFaces { get; init; }
        internal (BrepEdgeId Source, BrepEdgeId Target)? MergeEdges { get; init; }
        internal (BrepVertexId Source, BrepVertexId Target)? MergeVertices { get; init; }
        internal PlanarSurface3d? RetainedCapPlane { get; init; }
        internal bool HasExactLineage { get; init; } = true;
    }

    private RedundantTopologyEdit? TryRemoveFaceBoundary(BrepEdgeId edge, HashSet<BrepEdgeId> retainedEdges,
        HashSet<BrepVertexId> retainedVertices, CancellationToken cancellationToken,
        IReadOnlyDictionary<BSplineSurface, PlanarSurface3d>? capCharts = null)
    {
        var radial = GetRadialEdgeUses(edge);
        if (radial.Length != 2 || _edges[edge.Index].MassAttribute.HasValue)
            return null;
        var (left, right) = radial[0].Face.Index <= radial[1].Face.Index ? (radial[0], radial[1]) : (radial[1], radial[0]);
        var result = TryMergeFaceBoundary(edge, left, right, retainedEdges, retainedVertices, cancellationToken,
            capCharts: capCharts);
        if (result?.Body.Faces.Length < Faces.Length || left.Face == right.Face || GetFace(left.Face).SurfaceLabel is not CylinderFaceLabel ||
            GetFace(right.Face).SurfaceLabel is not CylinderFaceLabel)
            return result;

        // Favor a covering chart that keeps the boundary continuous without another seam.
        var other = TryMergeFaceBoundary(edge, right, left, retainedEdges, retainedVertices, cancellationToken,
            allowSeamRepair: result is null) ?? result;
        if (other is not null)
            return other;
        var recharted = TryRechartCylinderPair(edge, left.Face, right.Face, cancellationToken)
            ?.TryRemoveFaceBoundary(edge, retainedEdges, retainedVertices, cancellationToken);
        return recharted is null ? null : recharted with { HasExactLineage = false };
    }

    private RedundantTopologyEdit? TryMergeFaceBoundary(BrepEdgeId edge, BrepEdgeUseReference left, BrepEdgeUseReference right,
        HashSet<BrepEdgeId> retainedEdges, HashSet<BrepVertexId> retainedVertices, CancellationToken cancellationToken,
        bool allowSeamRepair = true, IReadOnlyDictionary<BSplineSurface, PlanarSurface3d>? capCharts = null)
    {
        var (a, b) = (GetFace(left.Face), GetFace(right.Face));
        var flip = left.IsUpper == right.IsUpper;
        if (a.MassAttribute != b.MassAttribute ||
            a.ProceduralBlend is not null || b.ProceduralBlend is not null || a.ProceduralSweep is not null || b.ProceduralSweep is not null)
            return null;
        var owners = ReadFaceSideShells();
        var (first, second) = (2 * left.Face.Index, 2 * right.Face.Index);
        var reversed = flip ? 1 : 0;
        if (owners[first] < 0 || owners[first + 1] < 0 || owners[first] != owners[second + reversed] ||
            owners[first + 1] != owners[second + 1 - reversed])
            return null;

        try
        {
            if (left.Face == right.Face && (left.LoopIndex != right.LoopIndex || flip))
                return null;
            var sameLabel = Equals(a.SurfaceLabel, b.SurfaceLabel);
            if (sameLabel && left.Face != right.Face && !flip && _edges[edge.Index] is { StartVertex: { } start, EndVertex: { } end } && start == end)
            {
                var periodic = MergeContinuousBooleanBands([edge], null, retainedEdges, retainedVertices, cancellationToken,
                    out var edgeMap, out var vertexMap);
                if (edgeMap is not null && vertexMap is not null)
                    return new(periodic, edgeMap, vertexMap) { HasExactLineage = false };
            }

            var firstLoop = GetLoop(a.Loops[left.LoopIndex]);
            var secondLoop = GetLoop(b.Loops[right.LoopIndex]);
            var firstTrim = firstLoop.GetTrim(left.TrimIndex);
            var secondTrim = secondLoop.GetTrim(right.TrimIndex);
            var capChart = sameLabel && left.Face != right.Face && capCharts is not null &&
                capCharts.TryGetValue(a.Surface, out var capA) && capCharts.TryGetValue(b.Surface, out var capB) &&
                (capA.AxisU.Cross(capA.AxisV).Dot(capB.AxisU.Cross(capB.AxisV)) < 0) == flip
                ? capA : null;
            var chart = capChart ?? (sameLabel ? ReadCommonPlane(a, b, flip) : null);
            if (chart is null && (IsNaturalFaceSeam(a.NurbsForm, firstTrim) || IsNaturalFaceSeam(b.NurbsForm, secondTrim)))
                return null;
            FaceChartMap? secondMap = null;
            BSplineSurface? support = null;
            var joinedAngularSectors = false;
            var certifyMappedLifts = false;
            var coveredPeriods = SurfaceSeamDirections.None;
            if (chart is null && !(sameLabel && !flip && SameSplineChart(a.NurbsForm, b.NurbsForm)))
            {
                if (sameLabel && left.Face != right.Face && TryAlignFaceCharts(a.NurbsForm, b.NurbsForm, flip) is { } aligned)
                    secondMap = aligned;
                else if (left.Face != right.Face && TryJoinAngularFaces(a, b, firstTrim, secondTrim, flip) is { } angular)
                {
                    (support, secondMap) = angular;
                    joinedAngularSectors = true;
                }
                else if (left.Face != right.Face && TryCoverCylinderChart(a, b, firstTrim, secondTrim, flip) is { } covered)
                {
                    (support, secondMap) = covered;
                    coveredPeriods = support.DegreeU == 1 ? SurfaceSeamDirections.V : SurfaceSeamDirections.U;
                }
                else if (left.Face != right.Face && sameLabel &&
                    a.NurbsForm.CoverCoincidentCore(b.NurbsForm, b.ModeledDomain ?? b.NurbsForm.ActiveSurfaceBounds,
                        Tolerance, flip, cancellationToken) is
                    { Status: CoincidentSurfaceCoverStatus.Covered, Surface: { } form, OtherMap: { } coverMap } coincident)
                {
                    support = form;
                    coveredPeriods = support.GetCoverPeriodicity();
                    certifyMappedLifts = !coverMap.IsAffine || coincident.HasRoundedPeriodEndpoints;
                    FaceChartMap mapped = new(coverMap.SwapAxes ? coverMap.SourceDomain.Transpose() : coverMap.SourceDomain,
                        coverMap.TargetDomain, coverMap.SwapAxes, coverMap.ReverseU, coverMap.ReverseV)
                    {
                        ProjectiveRateU = coverMap.ProjectiveRateU,
                        ProjectiveRateV = coverMap.ProjectiveRateV,
                    };
                    secondMap = AlignCoverAtSharedTrim(mapped, firstTrim, secondTrim, support.ActiveSurfaceBounds, coveredPeriods);
                }
                else
                    return null;
            }
            if (secondMap is { } map)
                secondLoop = MapLoopToFaceChart(secondLoop, map, cancellationToken);
            if ((chart is null || left.Face == right.Face) && !MatchTrimParameters(firstTrim, secondLoop.GetTrim(right.TrimIndex)))
                return null;

            var boundaries = new List<BrepLoop>();
            if (left.Face == right.Face)
            {
                var from = Math.Min(left.TrimIndex, right.TrimIndex);
                var to = Math.Max(left.TrimIndex, right.TrimIndex);
                if (to - from <= 1 || firstLoop.TrimCount - (to - from) <= 1)
                    return null;
                boundaries.Add(new(ReadWalk(firstLoop, from, to - from - 1, false).ToArray()));
                boundaries.Add(new(ReadWalk(firstLoop, to, firstLoop.TrimCount - (to - from) - 1, false).ToArray()));
            }
            else
            {
                BrepTrim[] joined = [.. ReadWalk(firstLoop, left.TrimIndex, firstLoop.TrimCount - 1, false),
                    .. ReadWalk(secondLoop, right.TrimIndex, secondLoop.TrimCount - 1, flip)];
                if (joined.Length == 0)
                    return null;
                boundaries.Add(new(joined));
                AppendOtherLoops(b, right.LoopIndex, flip);
            }
            AppendOtherLoops(a, left.LoopIndex, false);
            var merged = TryWriteMergedFace(left.Face, right.Face, boundaries, chart, support,
                coveredPeriods, retainedEdges, allowSeamRepair, cancellationToken, certifyLifts: certifyMappedLifts,
                preserveSplinePlane: capChart is not null);
            if (merged is not null && joinedAngularSectors && support is not null &&
                support.IsPeriodic(support.DegreeU == 1 ? SurfaceParameterAxis.V : SurfaceParameterAxis.U) &&
                merged.Body.TryRestoreAngularSeam(a, support, retainedEdges.Where(merged.Edges.ContainsKey)
                    .Select(id => merged.Edges[id]).ToHashSet(), cancellationToken) is { } reseamed)
                return merged with { Body = reseamed };
            return merged;

            void AppendOtherLoops(BrepFace face, int used, bool reverse)
            {
                for (var i = 0; i < face.Loops.Length; i++)
                {
                    if (i == used)
                        continue;
                    var loop = GetLoop(face.Loops[i]);
                    if (ReferenceEquals(face, b) && secondMap is { } mapping)
                        loop = MapLoopToFaceChart(loop, mapping, cancellationToken);
                    boundaries.Add(reverse && !loop.Vertex.HasValue ?
                        new(ReadWalk(loop, 0, loop.TrimCount, true).ToArray()) : loop);
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private RedundantTopologyEdit? TryWriteMergedFace(BrepFaceId keep, BrepFaceId remove,
        IEnumerable<BrepLoop> sourceLoops, PlanarSurface3d? plane, BSplineSurface? support, SurfaceSeamDirections coveredPeriods,
        HashSet<BrepEdgeId> retainedEdges, bool allowSeamRepair, CancellationToken cancellationToken,
        bool certifyLifts = false, bool preserveSplinePlane = false)
    {
        var face = GetFace(keep);
        var domain = (support ?? face.Surface).ActiveSurfaceBounds;
        var loops = _loops.ToList();
        var holes = new List<BrepLoopId>();
        BrepLoopId? outer = null;
        var crossed = SurfaceSeamDirections.None;
        foreach (var original in sourceLoops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = original;
            if (plane is not null && !loop.Vertex.HasValue)
            {
                var trims = new BrepTrim[loop.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is not { } edge)
                        return null;
                    trims[i] = trim with { ParameterCurve = ProjectControlBoundary(GetEdge(edge), plane, domain, edge) };
                }
                loop = new(trims);
            }
            var orientation = ReadLoopOrientation(loop, FaceUvRegion.ReadResolution(domain),
                cancellationToken, requireConnected: true, out var bounds);
            var id = new BrepLoopId(loops.Count);
            if (orientation == BrepLoopOrientation.Counterclockwise && outer is null)
                outer = id;
            else if (orientation == BrepLoopOrientation.Clockwise)
                holes.Add(id);
            else
                return null;
            if (bounds.IsValid)
            {
                if (coveredPeriods != SurfaceSeamDirections.None)
                {
                    var padding = FaceUvRegion.ReadResolution(domain) * 8;
                    if (!domain.U.Contains(bounds.Min.X, padding) || !domain.U.Contains(bounds.Max.X, padding))
                        crossed |= SurfaceSeamDirections.U;
                    if (!domain.V.Contains(bounds.Min.Y, padding) || !domain.V.Contains(bounds.Max.Y, padding))
                        crossed |= SurfaceSeamDirections.V;
                }
                else
                    domain = domain.Include(bounds.Min).Include(bounds.Max);
            }
            loops.Add(loop);
        }
        if (outer is not { } first || (crossed & ~coveredPeriods) != SurfaceSeamDirections.None ||
            crossed != SurfaceSeamDirections.None && !allowSeamRepair)
            return null;

        if (preserveSplinePlane && plane is not null)
        {
            support = domain == face.Surface.ActiveSurfaceBounds ? face.Surface : plane.CreatePatch(domain);
            var maximumError = Math.Min(Tolerance / 64, Math.Max(domain.Width, domain.Height) * CertifiedGeometry.Gamma(256));
            var controls = support.ControlPoints;
            for (var i = 0; i < controls.Length; i++)
            {
                var u = i < 2 ? domain.Min.X : domain.Max.X;
                var v = (i & 1) == 0 ? domain.Min.Y : domain.Max.Y;
                var error = (new RoundedVector3d(plane.Origin) - new RoundedVector3d(controls[i])) +
                    new RoundedVector3d(plane.AxisU) * u + new RoundedVector3d(plane.AxisV) * v;
                if (!(error.ScaledLength().High <= maximumError))
                    return null;
            }
        }
        var updated = plane is not null && !preserveSplinePlane
            ? new BrepFace(plane, domain, [first, .. holes], face.FirstSideIsReversed, face.MassAttribute)
            : new BrepFace(support ?? face.NurbsForm, [first, .. holes],
                face.FirstSideIsReversed, face.MassAttribute, domain, face.SurfaceLabel);
        if (plane is not null && face.SurfaceLabel is { } label)
            updated = updated.WithSurfaceLabel(label);
        if (preserveSplinePlane)
            updated = updated.WithTolerance(face.Tolerance);
        var faces = (BrepFace[])_faces.Clone();
        faces[keep.Index] = updated;
        var edit = CompactRedundantEdit(_edges, loops, faces, keep == remove ? null : remove, [keep, remove], []) with
        {
            MergeFaces = keep == remove ? null : (remove, keep),
            RetainedCapPlane = preserveSplinePlane ? plane : null,
        };
        var index = keep.Index - (remove.Index < keep.Index ? 1 : 0);
        var idInEdit = new BrepFaceId(index);
        if (crossed == SurfaceSeamDirections.None)
            return !(certifyLifts || preserveSplinePlane) || TrimLiftsFit(edit.Body, idInEdit) ? edit : null;
        Brep repaired;
        BrepFaceId[] added;
        var cut = crossed == SurfaceSeamDirections.Both
            ? edit.Body.TryPartitionFaceAtPeriodicSeams(idInEdit, out repaired, out added, cancellationToken)
            : edit.Body.TryPartitionFaceAtPeriodicSeam(idInEdit,
                crossed == SurfaceSeamDirections.U ? SurfaceParameterAxis.U : SurfaceParameterAxis.V,
                out repaired, out added, cancellationToken);
        if (!cut)
            return null;
        foreach (var retained in retainedEdges)
            if (edit.Edges.TryGetValue(retained, out var mapped) && edit.Body.GetEdge(mapped).Interval != repaired.GetEdge(mapped).Interval)
                return null;
        if (certifyLifts && (!TrimLiftsFit(repaired, idInEdit) || added.Any(id => !TrimLiftsFit(repaired, id))))
            return null;
        return edit with { Body = repaired, HasExactLineage = false };

        bool TrimLiftsFit(Brep body, BrepFaceId id) =>
            body.CertifyFaceTrimLifts(body.GetFace(id), Tolerance, cancellationToken, requireExact: true);
    }

    private static FaceChartMap AlignCoverAtSharedTrim(FaceChartMap map, BrepTrim first, BrepTrim second,
        Bounds2d domain, SurfaceSeamDirections periods)
    {
        if (periods == SurfaceSeamDirections.None)
            return map;
        var a = Midpoint(first.ParameterCurve);
        var b = map.Map(Midpoint(second.ParameterCurve));
        var u = (periods & SurfaceSeamDirections.U) != 0 ? Math.Round((a.X - b.X) / domain.Width) * domain.Width : 0;
        var v = (periods & SurfaceSeamDirections.V) != 0 ? Math.Round((a.Y - b.Y) / domain.Height) * domain.Height : 0;
        return map with { Target = new(map.Target.Min.X + u, map.Target.Min.Y + v, map.Target.Max.X + u, map.Target.Max.Y + v) };

        static Point3d Midpoint(ICurve3d curve) => curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
    }

    private PlanarSurface3d? ReadCommonPlane(BrepFace first, BrepFace second, bool flip)
    {
        if (ReadPlane(first) is not { } a || ReadPlane(second) is not { } b ||
            !a.AxisU.Cross(a.AxisV).TryNormalizeDirection(out var n) ||
            !b.AxisU.Cross(b.AxisV).TryNormalizeDirection(out var m) ||
            n.Cross(m).Length > 1e-12 || (n.Dot(m) < 0) != flip ||
            Math.Abs(b.Origin.OffsetFrom(a.Origin).Dot(n)) > Tolerance)
            return null;
        return a;
    }

    private static PlanarSurface3d? ReadPlane(BrepFace face) =>
        face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);

    private static bool SameSplineChart(BSplineSurface a, BSplineSurface b) => ReferenceEquals(a, b) ||
        a.DegreeU == b.DegreeU && a.DegreeV == b.DegreeV && a.KnotsU.SequenceEqual(b.KnotsU) && a.KnotsV.SequenceEqual(b.KnotsV) &&
        a.ControlPoints.SequenceEqual(b.ControlPoints) && a.Weights.SequenceEqual(b.Weights);

    private static bool MatchTrimParameters(BrepTrim a, BrepTrim b)
    {
        var first = a.ParameterCurve;
        var second = b.ParameterCurve;
        ReadOnlySpan<double> stations = [0, .25, .5, .75, 1];
        foreach (var fraction in stations)
        {
            var p = first.Evaluate(double.Lerp(first.DomainStart, first.DomainEnd, fraction));
            var q = second.Evaluate(double.Lerp(second.DomainStart, second.DomainEnd, fraction));
            if (!(p.OffsetFrom(q).Length <= 1e-11 * Math.Max(1, Math.Max(p.MaximumMagnitude, q.MaximumMagnitude))))
                return false;
        }
        return true;
    }

    private static IEnumerable<BrepTrim> ReadWalk(BrepLoop loop, int excluded, int count, bool reverse)
    {
        var cursor = excluded;
        for (var i = 0; i < count; i++)
        {
            cursor = (cursor + (reverse ? loop.TrimCount - 1 : 1)) % loop.TrimCount;
            var trim = loop.GetTrim(cursor);
            yield return reverse ? trim with { IsReversed = !trim.IsReversed } : trim;
        }
    }

    private RedundantTopologyEdit CompactRedundantEdit(BrepEdge[] edges, IEnumerable<BrepLoop> loops, BrepFace[] faces,
        BrepFaceId? remove, HashSet<BrepFaceId> updatedFaces, HashSet<BrepEdgeId> changedEdges)
    {
        var keep = Enumerable.Repeat(true, faces.Length).ToArray();
        if (remove is { } drop)
            keep[drop.Index] = false;
        BrepEdgeUseReference[]?[]? radial = null;
        for (var i = 0; i < _edges.Length; i++)
            if (!changedEdges.Contains(new(i)) && GetAuthoredRadialUses(i) is { } cycle &&
                !cycle.Any(use => updatedFaces.Contains(use.Face)))
            {
                radial ??= new BrepEdgeUseReference[]?[edges.Length];
                radial[i] = cycle;
            }
        var copy = new Brep(_vertices, edges, loops.ToArray(), faces, _shells, _regions, radial, tolerance: Tolerance);
        var result = BrepStitcher.KeepFaces(copy, keep, out var edgeMap, out var vertexMap, keepRadialOrder: true);
        return new(result.ReanchorAuthoredRadialUses(default), edgeMap, vertexMap);
    }
}
