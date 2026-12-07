// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge growth, isolated vertex recentering and vertex-zone growth in solidcore/src/heal/bad_gaps.rs.

namespace TedToolkit.Geometry;

/// <summary>Decisions from certified affine gap repair.</summary>
public enum BrepBadGapRepairStatus
{
    /// <summary>All measured edge and endpoint gaps are covered by their existing zones.</summary>
    Unchanged,
    /// <summary>An isolated vertex was recentered or the required local tolerance zones were enlarged.</summary>
    Repaired,
    /// <summary>The body or its defects fall outside the supported single-edge or single-vertex repair.</summary>
    Unsupported,
    /// <summary>The recorded geometry does not yield a sufficient gap or length certificate.</summary>
    Uncertified,
    /// <summary>A certified gap or vertex movement bound exceeds the caller's maximum.</summary>
    ExceedsMaximumGap,
    /// <summary>The required edge or vertex zone exceeds the absolute zone limit.</summary>
    ExceedsZoneLimit,
    /// <summary>The required edge or vertex zone reaches the body-relative limit.</summary>
    ExceedsRatioLimit,
    /// <summary>The proposed edge zone reaches the edge's certified lower length bound.</summary>
    ExceedsEdgeLength,
    /// <summary>Clearance of the proposed edge zone could not be proved.</summary>
    EdgeClearance,
    /// <summary>Clearance of a proposed vertex position or zone could not be proved.</summary>
    VertexClearance,
    /// <summary>A face has an authored zone larger than the body zone supported by clearance checks.</summary>
    UnsupportedFaceTolerance,
    /// <summary>The full validation did not prove fewer failures without a regressed check class.</summary>
    Validation,
}

/// <summary>The decision and affected input entity for a certified affine gap repair.</summary>
/// <param name="Status">The result of the repair attempt.</param>
/// <param name="Edge">The candidate edge in the input snapshot, when one was found.</param>
/// <param name="CertifiedGap">The certified maximum gap used to enlarge a candidate edge or vertex zone, when available.</param>
public readonly record struct BrepBadGapRepairReport(BrepBadGapRepairStatus Status, BrepEdgeId? Edge = null,
    double? CertifiedGap = null)
{
    /// <summary>Gets the isolated vertex being repaired, when one was found.</summary>
    public BrepVertexId? Vertex { get; init; }

    /// <summary>Gets the distance in model units by which the kept repair moved the vertex, when applicable.</summary>
    public double? MovedDistance { get; init; }

    /// <summary>Gets whether the repair was kept.</summary>
    public bool Kept => Status == BrepBadGapRepairStatus.Repaired;
}

public sealed partial class Brep
{
    private const double BadGapZoneLimit = .5;
    private const double BadGapEdgeRatio = 1000;
    private const double BadGapVertexRatio = 2000;

    /// <summary>Repairs a certified gap at one affine edge or one isolated vertex of a planar solid.</summary>
    /// <param name="maximumGap">The finite positive upper limit on the repair gap or vertex movement, in model units.</param>
    /// <param name="cancellationToken">Cancels the gap and clearance proofs.</param>
    /// <returns>The snapshot and the repair decision.</returns>
    /// <remarks>
    /// The edge and trim curves must be affine and their faces must have bounded bilinear plane charts.
    /// The repair retains every curve and topology ID. Recentring preserves the existing tolerance zones.
    /// If spread incident ends cannot fit the original vertex zone, a vertex anchored at its existing position
    /// can instead have its tolerance enlarged. The original snapshot is returned when clearance or an
    /// improvement in the full validation findings cannot be proved.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="maximumGap"/> is invalid.</exception>
    /// <exception cref="OperationCanceledException">The repair was canceled.</exception>
    public (Brep Body, BrepBadGapRepairReport Report) RepairBadGaps(double maximumGap,
        CancellationToken cancellationToken = default)
    {
        if (!(maximumGap > 0 && double.IsFinite(maximumGap)))
            throw new ArgumentOutOfRangeException(nameof(maximumGap));
        cancellationToken.ThrowIfCancellationRequested();
        if (!(Tolerance > 0) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) || CheckTopology(cancellationToken).Length != 0)
            return (this, new(BrepBadGapRepairStatus.Unsupported));

        var edgeBounds = new RoundedInterval[_edges.Length];
        var vertexBounds = new double[_vertices.Length];
        var vertexEdgeZones = new double[_vertices.Length];
        var status = ReadAffineBadGapBounds(edgeBounds, vertexBounds, vertexEdgeZones, cancellationToken);
        if (status != BrepBadGapRepairStatus.Unchanged)
            return (this, new(status));

        BrepEdgeId? candidate = null;
        for (var i = 0; i < edgeBounds.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var gap = edgeBounds[i];
            var current = BadGapZone(_edges[i].Tolerance);
            if (gap.High <= current)
                continue;
            BrepEdgeId id = new(i);
            if (gap.Low <= current)
                return (this, new(BrepBadGapRepairStatus.Uncertified, id, gap.High));
            if (candidate.HasValue)
                return (this, new(BrepBadGapRepairStatus.Unsupported));
            candidate = id;
        }

        var affectedEdge = candidate is { } edge ? GetEdge(edge) : default;
        BrepVertexId? displacedVertex = null;
        for (var i = 0; i < vertexBounds.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepVertexId vertex = new(i);
            if (candidate.HasValue && (affectedEdge.StartVertex == vertex || affectedEdge.EndVertex == vertex))
                continue;
            var zone = BadGapZone(_vertices[i].Tolerance);
            var hasEndpointGap = vertexBounds[i] > zone / 2;
            if (vertexEdgeZones[i] > zone && (candidate.HasValue || !hasEndpointGap))
                return (this, new(BrepBadGapRepairStatus.Unsupported, candidate));
            if (!hasEndpointGap)
                continue;
            if (candidate.HasValue || displacedVertex.HasValue)
                return (this, new(BrepBadGapRepairStatus.Unsupported, candidate));
            displacedVertex = vertex;
        }

        if (candidate is { } repair)
            return GrowAffineBadGapZones(repair, edgeBounds[repair.Index].High, vertexBounds, vertexEdgeZones, maximumGap, cancellationToken);
        if (displacedVertex is { } vertexToRepair)
            return RepairAffineBadGapVertex(vertexToRepair, vertexEdgeZones[vertexToRepair.Index], maximumGap, cancellationToken);
        return (this, new(BrepBadGapRepairStatus.Unchanged));
    }

    private BrepBadGapRepairStatus ReadAffineBadGapBounds(RoundedInterval[] edgeBounds, double[] vertexBounds,
        double[] vertexEdgeZones, CancellationToken cancellationToken)
    {
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            // The clearance queries include the body zone around unrelated faces.
            if (face.Tolerance > Tolerance)
                return BrepBadGapRepairStatus.UnsupportedFaceTolerance;
            if (face.Plane is not { } plane || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.ScrewSweepDefinition is not null ||
                face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true })
                return BrepBadGapRepairStatus.Unsupported;

            var chart = face.Surface.ActiveSurfaceBounds;
            var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            var normalLength = normal.ScaledLength();
            if (!(normalLength.Low > 0 && normalLength.IsFinite))
                return BrepBadGapRepairStatus.Uncertified;
            var anchor = new RoundedVector3d(face.Surface.ControlPoints[0]);
            var faceSlab = default(RoundedInterval);
            foreach (var control in face.Surface.ControlPoints)
                faceSlab = faceSlab.Hull((new RoundedVector3d(control) - anchor).Dot(normal));
            if (!faceSlab.IsFinite)
                return BrepBadGapRepairStatus.Uncertified;
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                if (loop.Vertex.HasValue || loop.TrimCount != loop.Edges.Length)
                    return BrepBadGapRepairStatus.Unsupported;

                foreach (var use in loop.Edges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = GetEdge(use.Edge);
                    var trim = use.ParameterCurve;
                    if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
                        !IsBadGapAffineCurve(edge.Curve, null) || !IsBadGapAffineCurve(trim, chart))
                        return BrepBadGapRepairStatus.Unsupported;

                    var trimInterval = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
                    if (!TryReadBadGapEnds(edge.Curve, edge.Interval, out var edgeStart, out var edgeEnd) ||
                        !TryReadBadGapEnds(trim, trimInterval, out var uvStart, out var uvEnd) ||
                        !TryReadBadGapLift(face.Surface, chart, uvStart, uvEnd, edgeStart, edgeEnd,
                            out var liftStart, out var liftEnd, out var bound))
                        return BrepBadGapRepairStatus.Uncertified;

                    // A displaced trim alone cannot establish an edge-to-face defect.
                    var low = Math.Max(BadGapSlabDistance(edgeStart, anchor, normal, normalLength, faceSlab),
                        BadGapSlabDistance(edgeEnd, anchor, normal, normalLength, faceSlab));
                    var prior = edgeBounds[use.Edge.Index];
                    edgeBounds[use.Edge.Index] = new(Math.Max(prior.Low, low), Math.Max(prior.High, bound));
                    var edgeZone = BadGapZone(edge.Tolerance);
                    IncludeVertexGap(a, edgeStart, liftStart, edgeZone);
                    IncludeVertexGap(b, edgeEnd, liftEnd, edgeZone);
                }
            }
        }
        return BrepBadGapRepairStatus.Unchanged;

        void IncludeVertexGap(BrepVertexId vertex, RoundedVector3d spatial, RoundedVector3d lifted, double edgeZone)
        {
            var point = new RoundedVector3d(GetVertex(vertex).Point);
            var gap = Math.Max((point - spatial).ScaledLength().High, (point - lifted).ScaledLength().High);
            vertexBounds[vertex.Index] = Math.Max(vertexBounds[vertex.Index], gap);
            vertexEdgeZones[vertex.Index] = Math.Max(vertexEdgeZones[vertex.Index], edgeZone);
        }
    }

    private (Brep Body, BrepBadGapRepairReport Report) RepairAffineBadGapVertex(BrepVertexId id,
        double incidentEdgeZone, double maximumGap, CancellationToken cancellationToken)
    {
        var vertex = GetVertex(id);
        var zone = BadGapZone(vertex.Tolerance);
        var endpoints = new List<RoundedVector3d>();
        var trimEndpoints = new List<RoundedVector3d>();
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            var atStart = edge.StartVertex == id;
            if (!atStart && edge.EndVertex != id)
                continue;

            var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
            var parameter = atStart ? edge.Interval.Min : edge.Interval.Max;
            if (!ClearanceSearch.TryGetCurvePoint(edge.Curve, parameter, side, out var endpoint))
                return Finish(BrepBadGapRepairStatus.Uncertified);
            bounds = bounds.Include(new(double.Lerp(endpoint.X.Low, endpoint.X.High, .5),
                double.Lerp(endpoint.Y.Low, endpoint.Y.High, .5), double.Lerp(endpoint.Z.Low, endpoint.Z.High, .5)));
            endpoints.Add(endpoint);

            var uses = GetRadialEdgeUses(new(i));
            if (uses.IsEmpty)
                return Finish(BrepBadGapRepairStatus.Uncertified);
            foreach (var use in uses)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = GetFace(use.Face);
                var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                // The stored pcurve follows the intrinsic edge. Its reversal flag changes traversal only.
                var trimParameter = atStart ? trim.DomainStart : trim.DomainEnd;
                if (!ClearanceSearch.TryGetCurvePoint(trim, trimParameter, side, out var uv) ||
                    !TryReadBadGapFacePoint(face.Surface, face.Surface.ActiveSurfaceBounds, uv.X, uv.Y, out var lifted))
                    return Finish(BrepBadGapRepairStatus.Uncertified);
                trimEndpoints.Add(lifted);
            }
        }

        var target = bounds.Midpoint;
        if (endpoints.Count < 2 || !target.IsFinite)
            return Finish(BrepBadGapRepairStatus.Uncertified);
        var oldPoint = new RoundedVector3d(vertex.Point);
        var newPoint = new RoundedVector3d(target);

        // An intrinsic edge end independently proves the old defect. Each lift is a witness on
        // its incident face, so its distance bounds both the new trim and the face support gap.
        var oldGap = endpoints.Max(end => (end - oldPoint).ScaledLength().Low);
        var newGap = Math.Max(endpoints.Max(end => (end - newPoint).ScaledLength().High),
            trimEndpoints.Max(end => (end - newPoint).ScaledLength().High));
        if (!(oldGap > zone / 2))
            return Finish(BrepBadGapRepairStatus.Uncertified);
        if (newGap > zone / 2)
            return GrowSpreadBadGapVertex(id, vertex, zone, incidentEdgeZone, endpoints, trimEndpoints, maximumGap, cancellationToken);
        var move = (newPoint - oldPoint).ScaledLength();
        if (!move.IsFinite)
            return Finish(BrepBadGapRepairStatus.Uncertified);
        if (move.High > maximumGap || newGap > maximumGap)
            return Finish(BrepBadGapRepairStatus.ExceedsMaximumGap);
        if (incidentEdgeZone > zone || move.Low <= 0)
            return Finish(BrepBadGapRepairStatus.Uncertified);

        var vertices = (BrepVertex[])_vertices.Clone();
        vertices[id.Index] = vertex with { Point = target, Tolerance = zone };
        var clearanceProbe = CopyBadGapSnapshot(vertices, _edges);
        if (clearanceProbe.GetVertexClearance(id, cancellationToken).Status != BrepClearanceStatus.Clear)
            return Finish(BrepBadGapRepairStatus.VertexClearance);
        var candidate = clearanceProbe;
        if (vertex.Tolerance != zone)
        {
            vertices = (BrepVertex[])vertices.Clone();
            vertices[id.Index] = vertex with { Point = target };
            candidate = CopyBadGapSnapshot(vertices, _edges);
        }
        if (!ImprovesBadGapValidation(candidate, cancellationToken, requireValid: true))
            return Finish(BrepBadGapRepairStatus.Validation);

        cancellationToken.ThrowIfCancellationRequested();
        return (candidate, new(BrepBadGapRepairStatus.Repaired) { Vertex = id, MovedDistance = target.OffsetFrom(vertex.Point).Length });

        (Brep, BrepBadGapRepairReport) Finish(BrepBadGapRepairStatus reason) => (this, new(reason) { Vertex = id });
    }

    private (Brep Body, BrepBadGapRepairReport Report) GrowSpreadBadGapVertex(BrepVertexId id, BrepVertex vertex,
        double zone, double incidentEdgeZone, List<RoundedVector3d> endpoints, List<RoundedVector3d> trimEndpoints,
        double maximumGap, CancellationToken cancellationToken)
    {
        var point = new RoundedVector3d(vertex.Point);
        var halfZone = zone / 2;
        var anchors = endpoints.Where(end => (end - point).ScaledLength().High <= halfZone).Take(2).ToArray();
        // Use only unchanged corner anchors. A pair farther apart than the zone cannot both
        // fit within half that zone of any recentered point.
        if (anchors.Length != 2 || !trimEndpoints.Any(end => (end - point).ScaledLength().High <= halfZone) ||
            !endpoints.Any(end => anchors.Any(anchor => (end - anchor).ScaledLength().Low > zone)))
            return Finish(BrepBadGapRepairStatus.Uncertified);

        var gap = Math.Max(endpoints.Max(end => (end - point).ScaledLength().High),
            trimEndpoints.Max(end => (end - point).ScaledLength().High));
        if (!double.IsFinite(gap))
            return Finish(BrepBadGapRepairStatus.Uncertified);
        if (gap > maximumGap)
            return Finish(BrepBadGapRepairStatus.ExceedsMaximumGap, gap);
        var needed = GuardBadGapZone(((RoundedInterval)gap).TightMultiply(2).High);
        var grown = Math.Max(Math.Max(zone, Tolerance), Math.Max(incidentEdgeZone, needed));
        if (grown > BadGapZoneLimit)
            return Finish(BrepBadGapRepairStatus.ExceedsZoneLimit, gap);
        if (grown >= BadGapVertexRatio * Tolerance)
            return Finish(BrepBadGapRepairStatus.ExceedsRatioLimit, gap);

        var vertices = (BrepVertex[])_vertices.Clone();
        vertices[id.Index] = vertex with { Tolerance = grown };
        var candidate = CopyBadGapSnapshot(vertices, _edges);
        // The larger radius is tested against the same original incident geometry and zones.
        if (candidate.GetVertexClearance(id, cancellationToken).Status != BrepClearanceStatus.Clear)
            return Finish(BrepBadGapRepairStatus.VertexClearance, gap);
        if (!ImprovesBadGapValidation(candidate, cancellationToken, requireValid: true))
            return Finish(BrepBadGapRepairStatus.Validation, gap);

        cancellationToken.ThrowIfCancellationRequested();
        return (candidate, new(BrepBadGapRepairStatus.Repaired, CertifiedGap: gap) { Vertex = id });

        (Brep, BrepBadGapRepairReport) Finish(BrepBadGapRepairStatus reason, double? bound = null) =>
            (this, new(reason, CertifiedGap: bound) { Vertex = id });
    }

    private (Brep Body, BrepBadGapRepairReport Report) GrowAffineBadGapZones(BrepEdgeId id, double edgeGap,
        double[] vertexBounds, double[] vertexEdgeZones, double maximumGap, CancellationToken cancellationToken)
    {
        var edge = GetEdge(id);
        var start = edge.StartVertex!.Value;
        var end = edge.EndVertex!.Value;
        if (edgeGap > maximumGap || vertexBounds[start.Index] > maximumGap || vertexBounds[end.Index] > maximumGap)
            return Finish(BrepBadGapRepairStatus.ExceedsMaximumGap);

        var edgeZone = Math.Max(Tolerance, Math.Max(edge.Tolerance, GuardBadGapZone(edgeGap)));
        var startZone = NeededVertexZone(start);
        var endZone = NeededVertexZone(end);
        var largestVertexZone = Math.Max(startZone, endZone);
        if (Math.Max(edgeZone, largestVertexZone) > BadGapZoneLimit)
            return Finish(BrepBadGapRepairStatus.ExceedsZoneLimit);
        if (edgeZone >= BadGapEdgeRatio * Tolerance || largestVertexZone >= BadGapVertexRatio * Tolerance)
            return Finish(BrepBadGapRepairStatus.ExceedsRatioLimit);

        var width = Math.Max(edgeZone / 1024, 1e-12);
        if (!edge.Curve.TryGetLengthBounds(edge.Interval, width, out var length, cancellationToken))
            return Finish(BrepBadGapRepairStatus.Uncertified);
        if (edgeZone >= length.Lower)
            return Finish(BrepBadGapRepairStatus.ExceedsEdgeLength);

        var edges = (BrepEdge[])_edges.Clone();
        edges[id.Index] = edge with { Tolerance = edgeZone };
        if (CopyBadGapSnapshot(_vertices, edges).GetEdgeClearance(id, cancellationToken).Status != BrepClearanceStatus.Clear)
            return Finish(BrepBadGapRepairStatus.EdgeClearance);

        var vertices = (BrepVertex[])_vertices.Clone();
        GrowVertex(start, startZone);
        GrowVertex(end, endZone);
        // Probe the proposed balls with the original incident edge zones. A speculative tube
        // increase must not enlarge a ball's exemption for geometrically adjacent topology.
        var vertexProbe = CopyBadGapSnapshot(vertices, _edges);
        if (!HasVertexClearance(start) || !HasVertexClearance(end))
            return Finish(BrepBadGapRepairStatus.VertexClearance);

        var candidate = CopyBadGapSnapshot(vertices, edges);
        if (!ImprovesBadGapValidation(candidate, cancellationToken))
            return Finish(BrepBadGapRepairStatus.Validation);

        cancellationToken.ThrowIfCancellationRequested();
        return (candidate, new(BrepBadGapRepairStatus.Repaired, id, edgeGap));

        double NeededVertexZone(BrepVertexId vertex)
        {
            var current = GetVertex(vertex).Tolerance;
            var gap = vertexBounds[vertex.Index];
            var required = GuardBadGapZone(((RoundedInterval)gap).TightMultiply(2).High);
            return Math.Max(Math.Max(current, required), Math.Max(edgeZone, vertexEdgeZones[vertex.Index]));
        }

        void GrowVertex(BrepVertexId vertex, double zone) =>
            vertices[vertex.Index] = GetVertex(vertex) with { Tolerance = zone };

        bool HasVertexClearance(BrepVertexId vertex) =>
            vertices[vertex.Index].Tolerance <= GetVertex(vertex).Tolerance ||
            vertexProbe.GetVertexClearance(vertex, cancellationToken).Status == BrepClearanceStatus.Clear;

        (Brep, BrepBadGapRepairReport) Finish(BrepBadGapRepairStatus reason) => (this, new(reason, id, edgeGap));
    }

    private Brep CopyBadGapSnapshot(BrepVertex[] vertices, BrepEdge[] edges) =>
        new(vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

    private bool ImprovesBadGapValidation(Brep candidate, CancellationToken cancellationToken, bool requireValid = false)
    {
        var before = CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        var after = candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (!before.GeometryChecked || !after.GeometryChecked || (requireValid && !after.IsValid) ||
            after.Findings.Count(finding => finding.Severity == BrepValidationSeverity.Failure) >=
            before.Findings.Count(finding => finding.Severity == BrepValidationSeverity.Failure))
            return false;

        var original = before.Findings.Where(finding => finding.Severity != BrepValidationSeverity.Warning)
            .GroupBy(finding => (finding.Kind, finding.Severity))
            .ToDictionary(group => group.Key, group => group.Count());
        return after.Findings.Where(finding => finding.Severity != BrepValidationSeverity.Warning)
            .GroupBy(finding => (finding.Kind, finding.Severity))
            .All(group => group.Count() <= original.GetValueOrDefault(group.Key));
    }

    private double BadGapZone(double stored) => stored == 0 ? Tolerance : stored;

    private static double GuardBadGapZone(double value) => value == 0 ? 0 :
        Math.BitIncrement(Math.BitIncrement(Math.BitIncrement(Math.BitIncrement(value))));

    private static bool IsBadGapAffineCurve(ICurve3d curve, Bounds2d? chart)
    {
        while (curve is BoundedUvCurve bounded)
            curve = bounded.Source;
        switch (curve)
        {
            case LineSegment3d line:
                return IsInBadGapChart(line.Start, chart) && IsInBadGapChart(line.End, chart);
            case BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } spline:
                return IsInBadGapChart(spline.ControlPoints[0], chart) && IsInBadGapChart(spline.ControlPoints[1], chart);
            case BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } spline when chart is { } uv:
                return uv.Contains(spline.ControlPoints[0]) && uv.Contains(spline.ControlPoints[1]);
            default:
                return false;
        }
    }

    private static bool IsInBadGapChart(Point3d point, Bounds2d? chart) =>
        chart is not { } uv || (point.Z == 0 && uv.Contains(new(point.X, point.Y)));

    private static bool TryReadBadGapEnds(ICurve3d curve, ParameterInterval interval,
        out RoundedVector3d first, out RoundedVector3d last)
    {
        first = last = default;
        return interval.Length > 0 && double.IsFinite(interval.Length) &&
            ClearanceSearch.TryGetCurvePoint(curve, interval.Min, SplineKnotSide.Right, out first) &&
            ClearanceSearch.TryGetCurvePoint(curve, interval.Max, SplineKnotSide.Left, out last);
    }

    private static double BadGapSlabDistance(RoundedVector3d point, RoundedVector3d anchor, RoundedVector3d normal,
        RoundedInterval normalLength, RoundedInterval slab)
    {
        // The convex hull of the active face's corners bounds its projection on the plane normal.
        var offset = (point - anchor).Dot(normal);
        var below = ((RoundedInterval)slab.Low).TightSubtract(offset.High).Low;
        var above = ((RoundedInterval)offset.Low).TightSubtract(slab.High).Low;
        return ((RoundedInterval)Math.Max(0, Math.Max(below, above))).TightDivide(normalLength).Low;
    }

    private static bool TryReadBadGapLift(BSplineSurface surface, Bounds2d chart, RoundedVector3d first,
        RoundedVector3d last, RoundedVector3d edgeStart, RoundedVector3d edgeEnd,
        out RoundedVector3d liftStart, out RoundedVector3d liftEnd, out double bound)
    {
        liftStart = liftEnd = default;
        bound = default;
        if (!TryReadBadGapFacePoint(surface, chart, first.X, first.Y, out liftStart) ||
            !TryReadBadGapFacePoint(surface, chart, last.X, last.Y, out liftEnd) ||
            !TryReadBadGapFacePoint(surface, chart, first.X, last.Y, out var crossA) ||
            !TryReadBadGapFacePoint(surface, chart, last.X, first.Y, out var crossB))
            return false;

        // The residual of a bilinear lift along a line is quadratic. Its three Bernstein
        // coefficients enclose the whole gap, including the middle coefficient of the lift.
        var a = (liftStart - edgeStart).ScaledLength();
        var b = (((crossA - edgeStart) + (crossB - edgeEnd)) * .5).ScaledLength();
        var c = (liftEnd - edgeEnd).ScaledLength();
        bound = Math.Max(b.High, Math.Max(a.High, c.High));
        return double.IsFinite(bound);
    }

    private static bool TryReadBadGapFacePoint(BSplineSurface surface, Bounds2d chart, RoundedInterval u, RoundedInterval v,
        out RoundedVector3d lift)
    {
        lift = default;
        u = Intersect(u, chart.U);
        v = Intersect(v, chart.V);
        if (!u.IsFinite || !v.IsFinite || !SurfaceCertification.TryReadGapSurfaceJet(surface, u, v, 0, out var jet))
            return false;
        lift = jet.Position;
        return true;

        // The affine trim controls were already proved inside this chart.
        static RoundedInterval Intersect(RoundedInterval coordinate, ParameterInterval range) =>
            new(Math.Max(coordinate.Low, range.Min), Math.Min(coordinate.High, range.Max));
    }
}
