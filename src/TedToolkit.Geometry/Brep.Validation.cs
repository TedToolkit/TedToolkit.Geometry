// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid.rs and its body traversal.

namespace TedToolkit.Geometry;

/// <summary>Selects the depth of boundary representation validation.</summary>
public enum BrepValidationLevel
{
    /// <summary>Checks topology, incident tolerances and the basic entity conditions.</summary>
    Basic,
    /// <summary>Requests geometry-level validation, including the basic checks.</summary>
    Geometry,
    /// <summary>Also compares face boundaries, seams and the support gaps of edges and vertices.</summary>
    Full,
}

/// <summary>Identifies the check that reported a finding.</summary>
public enum BrepValidationKind
{
    /// <summary>A nonmanifold body has as many face shells as faces.</summary>
    SeparateFaceShells,
    /// <summary>An inner shell does not lie directly inside its region's outer shell.</summary>
    ShellContainment,
    /// <summary>A face support has an invalid domain or degenerate geometry.</summary>
    FaceSurface,
    /// <summary>A pole on the trimmed face requires a topological vertex.</summary>
    FacePole,
    /// <summary>A face vertex lacks an occurrence or fails to classify on its face.</summary>
    FaceVertex,
    /// <summary>Face loops are incorrectly nested, share a vertex, or intersect.</summary>
    FaceLoops,
    /// <summary>Two distinct vertices of a face have coincident positions.</summary>
    CoincidentFaceVertices,
    /// <summary>Two distinct edges overlap along the boundary of a face.</summary>
    OverlappingFaceEdges,
    /// <summary>A face crosses, omits, or nearly misses a natural seam.</summary>
    FaceSeam,
    /// <summary>Consecutive spatial edges fail to meet within the junction allowance.</summary>
    LoopClosure,
    /// <summary>The loop's interior side points outside the natural support domain.</summary>
    LoopSupportSide,
    /// <summary>Consecutive UV trims have a separated lift or an invalid parameter jump.</summary>
    LoopTrimClosure,
    /// <summary>An edge has an unsuitable curve, interval, length, or endpoint gap.</summary>
    EdgeGeometry,
    /// <summary>An authored UV trim has an unsuitable curve, interval, or periodic jump.</summary>
    EdgeTrim,
    /// <summary>The stored order of incident face occurrences disagrees with their geometric order.</summary>
    EdgeRadialOrder,
    /// <summary>The two sides of a radial sector have inconsistent ownership or geometry.</summary>
    EdgeRadialSector,
    /// <summary>A vertex has an inconsistent corner, invalid gap, or missing periodic seam.</summary>
    VertexGeometry,
    /// <summary>A measured endpoint or support gap exceeds its allowed tolerance.</summary>
    ToleranceGap,
    /// <summary>An edge tolerance reaches or exceeds the body-relative limit.</summary>
    EdgeTolerance,
    /// <summary>Distinct face edges with matching endpoint pairs have coincident curves.</summary>
    CoincidentFaceEdges,
    /// <summary>A B-spline support has a collapsed knot span, degenerate control line, or reversing net.</summary>
    SplineControlNet,
    /// <summary>A B-spline support failed a geometric validity test over its natural parameter domain.</summary>
    SplineSurfaceGeometry,
    /// <summary>The retained analytic definition of a face has invalid radii, angle, or phase.</summary>
    AnalyticSurfaceDefinition,
    /// <summary>The plane's scale, rectangle, or spline corners fail the affine geometry checks.</summary>
    PlanarSurfaceGeometry,
    /// <summary>The geometric search failed to confirm the region marked exterior.</summary>
    ExteriorRegion,
    /// <summary>The stored spatial spline polygon turns back at one or both ends.</summary>
    EdgeCurveTurnsBack,
    /// <summary>A stored UV curve has an owner identity other than its holding edge use.</summary>
    EdgeTrimOwner,
}

/// <summary>Describes the effect of a finding on the validity decision.</summary>
public enum BrepValidationSeverity
{
    /// <summary>The check established a failed condition.</summary>
    Failure,
    /// <summary>A required measurement could not establish validity.</summary>
    Unmeasured,
    /// <summary>The finding is diagnostic and leaves validity unaffected.</summary>
    Warning,
}

/// <summary>A validation finding located at an entity in the checked snapshot.</summary>
/// <param name="Kind">The check that made the finding.</param>
/// <param name="Severity">The effect on the validity decision.</param>
/// <param name="Entity">The affected type of entity.</param>
/// <param name="Index">The entity's zero-based ID, or zero for the body.</param>
/// <param name="Occurrence">The boundary occurrence, when the finding is on a specific edge use.</param>
/// <param name="TrimIndex">The directed trim on the natural face side, when a loop check supplies one.</param>
public readonly record struct BrepValidationFinding(BrepValidationKind Kind, BrepValidationSeverity Severity,
    BrepTopologyEntity Entity, int Index, BrepEdgeUseReference? Occurrence = null, int? TrimIndex = null);

/// <summary>The structural and geometric findings from validating a boundary representation.</summary>
public sealed class BrepValidationReport
{
    internal BrepValidationReport(BrepTopologyIssue[] topologyIssues, BrepVertexToleranceIssue[] vertexToleranceIssues,
        List<BrepValidationFinding> findings, bool geometryChecked, BrepToleranceGapReport? toleranceGaps = null)
    {
        TopologyIssues = Array.AsReadOnly(topologyIssues);
        VertexToleranceIssues = Array.AsReadOnly(vertexToleranceIssues);
        Findings = findings.AsReadOnly();
        GeometryChecked = geometryChecked;
        ToleranceGaps = toleranceGaps;
        IsValid = geometryChecked &&
            findings.All(finding => finding.Severity == BrepValidationSeverity.Warning);
    }

    /// <summary>Gets structural findings. The geometry phase requires these to be empty.</summary>
    public IReadOnlyList<BrepTopologyIssue> TopologyIssues { get; }

    /// <summary>Gets any vertex tolerance and clearance failures found before the entity walk.</summary>
    public IReadOnlyList<BrepVertexToleranceIssue> VertexToleranceIssues { get; }

    /// <summary>Gets the edge-tolerance and geometry findings, including warnings.</summary>
    public IReadOnlyList<BrepValidationFinding> Findings { get; }

    /// <summary>Gets the tolerance measurements when the geometry phase could produce them.</summary>
    public BrepToleranceGapReport? ToleranceGaps { get; }

    /// <summary>Gets whether the requested entity checks ran.</summary>
    public bool GeometryChecked { get; }

    /// <summary>Gets whether the requested checks passed, allowing warnings.</summary>
    public bool IsValid { get; }
}

public sealed partial class Brep
{
    /// <summary>Validates the topology and geometry and collects findings from the whole body.</summary>
    /// <param name="level">Selects the depth of the geometric checks.</param>
    /// <param name="scope">Selects body or stitched tolerance rules.</param>
    /// <param name="cancellationToken">Cancels the structural and geometric scans.</param>
    /// <returns>The structural preflight and, when safe, the geometric findings and tolerance measurements.</returns>
    /// <remarks>The check preserves the input snapshot. The preflight checks edge tolerance size and wide vertex
    /// clearance. Zero extra edge or vertex tolerance uses the body tolerance in the gap pass. Exact edges use the
    /// body tolerance for radial separation. Basic and Geometry currently run the same managed checks. Full
    /// also checks the exterior region, boundary pairs and overlaps, loop intersections, seams, and incident support gaps.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The level or scope is unsupported.</exception>
    /// <exception cref="OperationCanceledException">Validation was canceled.</exception>
    public BrepValidationReport CheckBrep(BrepValidationLevel level = BrepValidationLevel.Basic,
        BrepToleranceScope scope = BrepToleranceScope.Body, CancellationToken cancellationToken = default) =>
        CheckBrepCore(level, scope, cancellationToken, null);

    internal BrepValidationReport CheckBrepCore(BrepValidationLevel level, BrepToleranceScope scope,
        CancellationToken cancellationToken, BrepValidationMemo.Pass? memo)
    {
        if (level is not (BrepValidationLevel.Basic or BrepValidationLevel.Geometry or BrepValidationLevel.Full))
            throw new ArgumentOutOfRangeException(nameof(level));
        if (scope is not (BrepToleranceScope.Body or BrepToleranceScope.Stitched))
            throw new ArgumentOutOfRangeException(nameof(scope));
        var topology = memo?.CheckTopology(this, cancellationToken) ?? CheckTopology(cancellationToken);
        var findings = new List<BrepValidationFinding>();
        if (topology.Length != 0)
            return new(topology, [], findings, geometryChecked: false);

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (IsEdgeToleranceTooWide(_edges[i].Tolerance))
                findings.Add(new(BrepValidationKind.EdgeTolerance, BrepValidationSeverity.Failure, BrepTopologyEntity.Edge, i));
        }
        var vertexTolerances = GetVertexToleranceIssues(cancellationToken);
        if (findings.Count != 0 || vertexTolerances.Length != 0)
            return new(topology, vertexTolerances, findings, geometryChecked: false);

        var full = level == BrepValidationLevel.Full;
        var gaps = CollectToleranceGapFindings(scope, findings, cancellationToken);

        if (_faces.Length > 1 && _shells.Count(shell => !shell.Faces.IsEmpty) == _faces.Length && !IsManifoldSolid)
            findings.Add(new(BrepValidationKind.SeparateFaceShells, BrepValidationSeverity.Warning, BrepTopologyEntity.Body, 0));
        if (full && _regions.Length > 1)
        {
            var inferred = InferExteriorRegion(cancellationToken);
            if (inferred is not { } exterior)
                findings.Add(new(BrepValidationKind.ExteriorRegion, BrepValidationSeverity.Unmeasured, BrepTopologyEntity.Body, 0));
            else if (!GetRegion(exterior).IsExterior)
                findings.Add(new(BrepValidationKind.ExteriorRegion, BrepValidationSeverity.Failure, BrepTopologyEntity.Region, exterior.Index));
        }
        ShellContainmentSearch? containment = null;
        foreach (var region in _regions)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (region.IsExterior)
                continue;
            for (var i = 1; i < region.Shells.Length; i++)
            {
                var inner = region.Shells[i];
                containment ??= new(this, cancellationToken);
                var placement = containment.Classify(inner, region.Shells[0]);
                if (placement != BrepShellContainment.DirectlyInside)
                    findings.Add(new(BrepValidationKind.ShellContainment,
                        placement == BrepShellContainment.Undetermined ? BrepValidationSeverity.Unmeasured : BrepValidationSeverity.Failure,
                        BrepTopologyEntity.Shell, inner.Index));
            }
        }

        var incidentFaces = new List<int>?[_vertices.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var vertex in GetFaceBoundary(_faces[i]).Vertices)
                (incidentFaces[vertex.Index] ??= []).Add(i);
            CollectFaceFindings(new(i), full, findings, cancellationToken, memo);
        }
        var sideShells = ReadFaceSideShells();
        Func<BrepFaceUse, int> getShellOwner = side => sideShells[2 * side.Face.Index + (side.IsReversed ? 1 : 0)];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            CollectEdgeFindings(new(i), full, getShellOwner, findings, cancellationToken);
        }
        for (var i = 0; i < incidentFaces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (incidentFaces[i] is not { } faces)
                continue;
            CollectVertexFindings(new(i), faces, full, inPointShell: false, findings, cancellationToken);
        }
        return new(topology, vertexTolerances, findings, geometryChecked: true, gaps);
    }

    /// <summary>Checks selected faces and their loops, and selected edges and their endpoint vertices.</summary>
    /// <param name="faces">The faces in this snapshot. Each face is checked once in selection order.</param>
    /// <param name="edges">The edges in this snapshot. Each edge is checked once in selection order.</param>
    /// <param name="level">The depth of the geometric checks.</param>
    /// <param name="cancellationToken">Cancels the selected checks.</param>
    /// <returns>The local geometric findings and the tolerance measurements for the selected edges.</returns>
    /// <remarks>The gap pass measures selected edges and their uses. The result applies only to the requested entities.
    /// The input snapshot is immutable and an empty selection passes.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A selected ID is outside the snapshot or the level is unsupported.</exception>
    /// <exception cref="OperationCanceledException">Validation was canceled.</exception>
    public BrepValidationReport CheckBrepLocal(ReadOnlySpan<BrepFaceId> faces, ReadOnlySpan<BrepEdgeId> edges,
        BrepValidationLevel level = BrepValidationLevel.Basic, CancellationToken cancellationToken = default)
    {
        if (level is not (BrepValidationLevel.Basic or BrepValidationLevel.Geometry or BrepValidationLevel.Full))
            throw new ArgumentOutOfRangeException(nameof(level));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)face.Index >= _faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
        }
        var measured = new HashSet<BrepEdgeId>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)edge.Index >= _edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
            measured.Add(edge);
        }

        var full = level == BrepValidationLevel.Full;
        var findings = new List<BrepValidationFinding>();
        var gaps = CollectToleranceGapFindings(BrepToleranceScope.Body, findings, cancellationToken, measured);
        var checkedFaces = new HashSet<BrepFaceId>();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (checkedFaces.Add(face))
                CollectFaceFindings(face, full, findings, cancellationToken);
        }
        if (measured.Count == 0)
            return new([], [], findings, geometryChecked: true, gaps);

        var sideShells = ReadFaceSideShells();
        var incidentFaces = new Dictionary<BrepVertexId, List<int>>();
        var vertexOrder = new List<BrepVertexId>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!measured.Remove(edge))
                continue;
            CollectEdgeFindings(edge, full, GetShellOwner, findings, cancellationToken);
            AddEndpoint(_edges[edge.Index].StartVertex);
            AddEndpoint(_edges[edge.Index].EndVertex);
        }
        if (vertexOrder.Count != 0)
        {
            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var vertex in GetFaceBoundary(_faces[i]).Vertices)
                    if (incidentFaces.TryGetValue(vertex, out var owners))
                        owners.Add(i);
            }
            var points = _shells.Where(shell => shell.Vertex.HasValue).Select(shell => shell.Vertex!.Value).ToHashSet();
            foreach (var vertex in vertexOrder)
            {
                cancellationToken.ThrowIfCancellationRequested();
                CollectVertexFindings(vertex, incidentFaces[vertex], full, points.Contains(vertex), findings, cancellationToken);
            }
        }
        return new([], [], findings, geometryChecked: true, gaps);

        int GetShellOwner(BrepFaceUse side) => sideShells[2 * side.Face.Index + (side.IsReversed ? 1 : 0)];

        void AddEndpoint(BrepVertexId? vertex)
        {
            if (vertex is { } id && incidentFaces.TryAdd(id, []))
                vertexOrder.Add(id);
        }
    }

    private BrepToleranceGapReport? CollectToleranceGapFindings(BrepToleranceScope scope, List<BrepValidationFinding> findings,
        CancellationToken cancellationToken, IReadOnlySet<BrepEdgeId>? selected = null)
    {
        if (selected is { Count: 0 })
            return new([], false, 0, 0, 0, 0);
        try
        {
            var gaps = RunToleranceGapPass(update: false, scope, cancellationToken, exactEntityZone: Tolerance, edgesToMeasure: selected).Report;
            foreach (var gap in gaps.Issues)
                findings.Add(new(BrepValidationKind.ToleranceGap, BrepValidationSeverity.Failure,
                    gap.Vertex.HasValue ? BrepTopologyEntity.Vertex : BrepTopologyEntity.Face,
                    gap.Vertex?.Index ?? gap.Occurrence.Face.Index, gap.Occurrence));
            if (gaps.UnmeasuredGapCount > 0)
                findings.Add(new(BrepValidationKind.ToleranceGap, BrepValidationSeverity.Unmeasured, BrepTopologyEntity.Body, 0));
            return gaps;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            findings.Add(new(BrepValidationKind.ToleranceGap, BrepValidationSeverity.Unmeasured, BrepTopologyEntity.Body, 0));
            return null;
        }
    }

    private void CollectVertexFindings(BrepVertexId id, IEnumerable<int> faces, bool full, bool inPointShell,
        List<BrepValidationFinding> findings, CancellationToken cancellationToken)
    {
        // A vertex checked by this walk already belongs to a boundary occurrence or a selected edge.
        var vertex = CheckVertexOccurrences(id, faces, inPointShell, invalidOwnership: inPointShell, measureFaceGaps: full, cancellationToken);
        const BrepVertexIssues unmeasured = BrepVertexIssues.UnmeasuredFaceGap | BrepVertexIssues.UnmeasuredSector;
        if (vertex.Issues != BrepVertexIssues.None)
            findings.Add(new(BrepValidationKind.VertexGeometry, GetSeverity((vertex.Issues & ~unmeasured) != 0),
                BrepTopologyEntity.Vertex, id.Index));
    }

    private void CollectFaceFindings(BrepFaceId face, bool full, List<BrepValidationFinding> findings, CancellationToken cancellationToken, BrepValidationMemo.Pass? memo = null)
    {
        var entity = _faces[face.Index];
        if (AnalyticSurfaceValidation.CheckDefinition(entity.SurfaceLabel) != AnalyticSurfaceGeometryIssues.None)
            Add(BrepValidationKind.AnalyticSurfaceDefinition);
        if (entity.Plane is { } plane)
        {
            try
            {
                var domain = entity.ModeledDomain ?? entity.NurbsForm.ActiveSurfaceBounds;
                if (memo?.HasCleanPlane(plane, domain, entity.NurbsForm) != true &&
                    plane.CheckGeometry(domain, entity.NurbsForm) != PlanarSurfaceGeometryIssues.None)
                    Add(BrepValidationKind.PlanarSurfaceGeometry);
            }
            catch (ArithmeticException)
            {
                Add(BrepValidationKind.PlanarSurfaceGeometry, BrepValidationSeverity.Unmeasured);
            }
        }
        var support = CheckFaceSurface(face, cancellationToken: cancellationToken);
        if (support != BrepFaceSurfaceIssues.None)
        {
            Add(BrepValidationKind.FaceSurface, GetSeverity((support & ~BrepFaceSurfaceIssues.Unmeasured) != 0));
            return;
        }
        try
        {
            if (CheckFacePoles(face, cancellationToken).Any(pole => pole.RequiresVertex))
                Add(BrepValidationKind.FacePole);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            Add(BrepValidationKind.FacePole, BrepValidationSeverity.Unmeasured);
        }
        if (entity.Plane is null && entity.SurfaceLabel is null && entity.ProceduralSweep is null && entity.ProceduralBlend is null)
        {
            try
            {
                if (entity.NurbsForm.CheckSurfaceGeometry(Tolerance, cancellationToken) != SplineSurfaceGeometryIssues.None)
                    Add(BrepValidationKind.SplineSurfaceGeometry);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                Add(BrepValidationKind.SplineSurfaceGeometry, BrepValidationSeverity.Unmeasured);
            }
            try
            {
                if (entity.NurbsForm.CheckControlNet(cancellationToken) != SplineSurfaceControlNetIssues.None)
                    Add(BrepValidationKind.SplineControlNet);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                Add(BrepValidationKind.SplineControlNet, BrepValidationSeverity.Unmeasured);
            }
        }
        foreach (var issue in CheckFaceVertices(face, cancellationToken))
            findings.Add(new(BrepValidationKind.FaceVertex, BrepValidationSeverity.Failure,
                BrepTopologyEntity.Vertex, issue.Vertex.Index));
        foreach (var issue in CheckFaceLoops(face, checkIntersections: full, cancellationToken))
            findings.Add(new(BrepValidationKind.FaceLoops, BrepValidationSeverity.Failure,
                BrepTopologyEntity.Loop, issue.Loop.Index));

        var naturalSide = new BrepFaceUse(face, IsReversed: false);
        foreach (var loop in entity.Loops)
        {
            var closure = CheckLoopClosure(naturalSide, loop, cancellationToken);
            if (closure.Status != BrepLoopClosureStatus.Closed)
                findings.Add(new(BrepValidationKind.LoopClosure, GetSeverity(closure.Status != BrepLoopClosureStatus.Unmeasured),
                    BrepTopologyEntity.Loop, loop.Index, TrimIndex: closure.TrimIndex));
            var side = CheckLoopSupportSide(naturalSide, loop, cancellationToken);
            if (!side.InSurface)
                findings.Add(new(BrepValidationKind.LoopSupportSide, BrepValidationSeverity.Failure,
                    BrepTopologyEntity.Loop, loop.Index, TrimIndex: side.OutsideTrimIndex));
            foreach (var joint in CheckLoopTrimClosure(naturalSide, loop, cancellationToken))
            {
                var issues = joint.Issues & ~BrepLoopTrimGapIssues.AtSingularity;
                if (issues != BrepLoopTrimGapIssues.None)
                    findings.Add(new(BrepValidationKind.LoopTrimClosure, GetSeverity((issues & ~BrepLoopTrimGapIssues.Unmeasured) != 0),
                        BrepTopologyEntity.Loop, loop.Index, TrimIndex: joint.TrimIndex));
            }
        }

        if (!full)
            return;
        var edgeIds = GetFaceEdgeIds(face);
        var pairs = CheckFaceBoundaryPairing(entity, edgeIds, stopAtFirstEdge: true, cancellationToken);
        if (pairs.VertexPairs.Length != 0)
            Add(BrepValidationKind.CoincidentFaceVertices);
        if (pairs.EdgePairs.Length != 0 || pairs.HasUnmeasuredEdges)
            Add(BrepValidationKind.CoincidentFaceEdges, GetSeverity(pairs.EdgePairs.Length != 0));
        var (overlap, unmeasured) = FindOverlappingFaceEdges(edgeIds, cancellationToken, distinguishTerminalTouches: true);
        if (overlap.HasValue || unmeasured)
            Add(BrepValidationKind.OverlappingFaceEdges, GetSeverity(overlap.HasValue));
        var seams = CheckFaceSeams(face, cancellationToken: cancellationToken);
        var seamFailure = (seams.Crossed | seams.Missing | seams.NearMiss) != SurfaceSeamDirections.None;
        if (seamFailure || seams.Unmeasured != SurfaceSeamDirections.None)
            Add(BrepValidationKind.FaceSeam, GetSeverity(seamFailure));

        void Add(BrepValidationKind kind, BrepValidationSeverity severity = BrepValidationSeverity.Failure) =>
            findings.Add(new(kind, severity, BrepTopologyEntity.Face, face.Index));
    }

    private void CollectEdgeFindings(BrepEdgeId edge, bool full, Func<BrepFaceUse, int> getShellOwner,
        List<BrepValidationFinding> findings, CancellationToken cancellationToken)
    {
        var geometry = CheckEdgeGeometry(edge, checkFaceGaps: full, cancellationToken);
        const BrepEdgeGeometryIssues geometryUnmeasured = BrepEdgeGeometryIssues.UnmeasuredCurve | BrepEdgeGeometryIssues.UnmeasuredFaceGap;
        if (geometry.Issues != BrepEdgeGeometryIssues.None)
            Add(BrepValidationKind.EdgeGeometry, (geometry.Issues & ~geometryUnmeasured) != 0);
        const BrepEdgeGeometryIssues endpointGaps = BrepEdgeGeometryIssues.StartVertexGap | BrepEdgeGeometryIssues.EndVertexGap;
        if ((geometry.StartTurnsBack || geometry.EndTurnsBack) && geometry.StartGap.HasValue && geometry.EndGap.HasValue &&
            (geometry.Issues & endpointGaps) == 0)
            findings.Add(new(BrepValidationKind.EdgeCurveTurnsBack, BrepValidationSeverity.Warning, BrepTopologyEntity.Edge, edge.Index));
        var order = CheckEdgeRadialOrder(edge, cancellationToken);
        if (order.Status is BrepEdgeRadialOrderStatus.OutOfOrder or BrepEdgeRadialOrderStatus.Unmeasured)
            Add(BrepValidationKind.EdgeRadialOrder, order.Status == BrepEdgeRadialOrderStatus.OutOfOrder);

        var uses = GetRadialEdgeUses(edge);
        foreach (var use in uses)
        {
            var issues = CheckEdgeTrim(use, cancellationToken).Issues & ~BrepEdgeTrimIssues.MissingTrim;
            if ((issues & BrepEdgeTrimIssues.OwnerMismatch) != 0)
                Add(BrepValidationKind.EdgeTrimOwner, true, use);
            issues &= ~BrepEdgeTrimIssues.OwnerMismatch;
            if (issues != BrepEdgeTrimIssues.None)
                Add(BrepValidationKind.EdgeTrim, (issues & ~BrepEdgeTrimIssues.Unmeasured) != 0, use);
        }
        var entity = _edges[edge.Index];
        foreach (var sector in CheckEdgeRadialSectors(entity, uses, getShellOwner, cancellationToken))
        {
            var issues = sector.Issues;
            if (entity.Tolerance == 0 && sector.SampleGap <= Tolerance)
                issues &= ~BrepEdgeSectorIssues.SeparatedSamples;
            if (issues != BrepEdgeSectorIssues.None)
                Add(BrepValidationKind.EdgeRadialSector, (issues & ~BrepEdgeSectorIssues.Unmeasured) != 0, sector.Occurrence);
        }

        void Add(BrepValidationKind kind, bool failed, BrepEdgeUseReference? occurrence = null) =>
            findings.Add(new(kind, GetSeverity(failed), BrepTopologyEntity.Edge, edge.Index, occurrence));
    }

    private static BrepValidationSeverity GetSeverity(bool failed) =>
        failed ? BrepValidationSeverity.Failure : BrepValidationSeverity.Unmeasured;
}
