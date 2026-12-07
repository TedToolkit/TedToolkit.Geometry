// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p4.rs::has_seam_problem and face validity tests 29, 31 and 36.

namespace TedToolkit.Geometry;

/// <summary>Findings for the natural seams of a periodic face.</summary>
/// <param name="Crossed">Directions with an isolated contact in the interior of a boundary edge.</param>
/// <param name="Missing">Directions with seam portions in the face interior or through an unmarked vertex sector.</param>
/// <param name="NearMiss">Directions with a tolerant boundary association offset from the seam.</param>
/// <param name="Unmeasured">Directions for which part of the boundary or classification could not be evaluated.</param>
public readonly record struct BrepFaceSeamCheck(SurfaceSeamDirections Crossed, SurfaceSeamDirections Missing,
    SurfaceSeamDirections NearMiss, SurfaceSeamDirections Unmeasured);

public sealed partial class Brep
{
    private const double FaceSeamNearMiss = 1e-9;

    /// <summary>Checks whether the natural seams are represented by the boundary of a periodic face.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="outerLoopOnly">Whether to limit the boundary and region checks to the first loop.</param>
    /// <param name="cancellationToken">Cancels the trim, vertex, and edge scans.</param>
    /// <returns>Independent crossed, missing, near-miss, and incomplete directions.</returns>
    /// <remarks>This is a geometric check corresponding to the native Level 2 face checks. It uses the original
    /// support's periodic domain, lifted trims, and spatial edge contacts. A wholly closed support with only point
    /// loops retains its full surface and needs explicit seam edges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFaceSeamCheck CheckFaceSeams(BrepFaceId face, bool outerLoopOnly = false, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        if (source.Plane is not null)
            return default;
        var support = source.NurbsForm;
        var periodic = SurfaceSeamDirections.None;
        var unresolved = SurfaceSeamDirections.None;
        CheckPeriodicity(SurfaceParameterAxis.U, SurfaceSeamDirections.U);
        CheckPeriodicity(SurfaceParameterAxis.V, SurfaceSeamDirections.V);
        if (periodic == SurfaceSeamDirections.None)
            return new(default, default, default, unresolved);

        var selected = outerLoopOnly && source.Loops.Length > 1 ? source.WithLoops([source.Loops[0]]) : source;
        var (vertices, edges) = GetFaceBoundary(selected);
        var pointLoops = !selected.Loops.IsEmpty && selected.Loops.ToArray().All(id => GetLoop(id).Vertex.HasValue);
        var missing = SurfaceSeamDirections.None;
        if (pointLoops)
        {
            try
            {
                if (IsClosedAtPointLoops(support, periodic))
                    missing = periodic;
            }
            catch (ArithmeticException)
            {
                unresolved |= periodic;
            }
        }
        FaceUvRegion? region = null;
        if (edges.Length != 0)
        {
            try
            {
                region = new(this, selected, trimRecoveryTolerance: Tolerance, cancellationToken: cancellationToken,
                    liftedDirections: periodic);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                unresolved |= periodic;
            }
            var side = new BrepFaceUse(face, source.FirstSideIsReversed);
            foreach (var id in selected.Loops)
            {
                var loop = GetLoop(id);
                for (var i = 0; i < loop.TrimCount && (missing & periodic) != periodic; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (ReadDirectedLoopTrim(loop, i, side.IsReversed).Edge.HasValue &&
                        TryGetFaceVertexSector(side, id, i, out var sector, cancellationToken))
                        missing |= sector.MissingSeams & periodic;
                }
            }
        }

        var crossed = SurfaceSeamDirections.None;
        var near = SurfaceSeamDirections.None;
        var touched = SurfaceSeamDirections.None;
        CheckDirection(SurfaceSeamDirections.U);
        CheckDirection(SurfaceSeamDirections.V);
        if (periodic == SurfaceSeamDirections.Both && touched == SurfaceSeamDirections.None &&
            unresolved == SurfaceSeamDirections.None && missing != periodic && !selected.Loops.IsEmpty)
        {
            // With no boundary intersections a doubly periodic chart can retain the complement
            // of its loops. Clockwise loops are holes, so their common corner cannot clip either seam.
            try
            {
                var allHoles = true;
                foreach (var id in selected.Loops)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!GetLoop(id).Vertex.HasValue && GetFaceLoopOrientation(face, id, out _, useSpatialEdges: true,
                            cancellationToken: cancellationToken) != BrepLoopOrientation.Clockwise)
                    {
                        allHoles = false;
                        break;
                    }
                }
                if (allHoles)
                    missing |= periodic;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                unresolved |= periodic;
            }
        }
        return new(crossed, missing, near, unresolved);

        void CheckPeriodicity(SurfaceParameterAxis axis, SurfaceSeamDirections flag)
        {
            try
            {
                if (support.IsPeriodic(axis) && support.IsClosed(axis, distanceTolerance: Tolerance))
                    periodic |= flag;
            }
            catch (ArithmeticException)
            {
                unresolved |= flag;
            }
        }

        void CheckDirection(SurfaceSeamDirections flag)
        {
            if ((periodic & flag) == 0)
                return;
            var fixedU = flag == SurfaceSeamDirections.U;
            try
            {
                var domain = support.ActiveSurfaceBounds;
                var fixedValue = fixedU ? domain.Min.X : domain.Min.Y;
                var seam = fixedU ? support.CreateIsoCurveAtU(fixedValue) : support.CreateIsoCurveAtV(fixedValue);
                var contacts = new List<BrepFaceSeamContact>();
                var runs = new List<FaceSeamRun>();
                foreach (var id in edges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = GetEdge(id);
                    if (edge.Interval.Length > 0 && !TryReadSeamEdgeContacts(id, edge, seam, fixedU, fixedValue, contacts, runs))
                        unresolved |= flag;
                }
                if (contacts.Count != 0)
                    crossed |= flag;
                if ((missing & flag) == 0 && region is not null && ContainsUnmarkedSeamSpan(region, domain, fixedU, cancellationToken))
                    missing |= flag;
                var vertexHits = CheckSeamVertexContacts(support, seam, fixedU, fixedValue, vertices, edges, runs, cancellationToken);
                if (contacts.Count != 0 || runs.Count != 0 || vertexHits.HasContact)
                    touched |= flag;
                if (runs.Any(run => run.MidpointGap >= FaceSeamNearMiss) || vertexHits.NearMiss)
                    near |= flag;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                unresolved |= flag;
            }
        }
    }

    private bool IsClosedAtPointLoops(BSplineSurface surface, SurfaceSeamDirections periodic)
    {
        if (periodic == SurfaceSeamDirections.Both)
            return true;
        var poles = surface.FindSingularities(Tolerance / 2);
        var opposite = periodic == SurfaceSeamDirections.U
            ? SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV
            : SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU;
        return (poles & opposite) == opposite;
    }

    private static bool ContainsUnmarkedSeamSpan(FaceUvRegion region, Bounds2d natural, bool fixedU,
        CancellationToken cancellationToken)
    {
        var wrap = fixedU ? natural.U : natural.V;
        var across = fixedU ? region.Domain.U : region.Domain.V;
        var along = fixedU ? region.Domain.V : region.Domain.U;
        var first = Math.Ceiling((across.Min - wrap.Min) / wrap.Length);
        var last = Math.Floor((across.Max - wrap.Min) / wrap.Length);
        if (!double.IsFinite(first) || !double.IsFinite(last) || Math.Abs(first) >= 1L << 52 || Math.Abs(last) >= 1L << 52)
            throw new ArithmeticException("The lifted seam index exceeds the available parameter precision.");
        for (var turn = first; turn <= last; turn++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var coordinate = Math.FusedMultiplyAdd(turn, wrap.Length, wrap.Min);
            Point3d start = fixedU ? new(coordinate, along.Min, 0) : new(along.Min, coordinate, 0);
            Point3d end = fixedU ? new(coordinate, along.Max, 0) : new(along.Max, coordinate, 0);
            var line = new BSplineCurve(1, [start, end], [0, 0, 1, 1]);
            var cuts = region.FindCurveCuts(line, out _, cancellationToken);
            for (var i = 1; i < cuts.Length; i++)
            {
                var point = line.Evaluate(double.Lerp(cuts[i - 1], cuts[i], .5));
                if (region.IsInterior(new(point.X, point.Y)))
                    return true;
            }
        }
        return false;
    }

    private (bool HasContact, bool NearMiss) CheckSeamVertexContacts(BSplineSurface surface, BSplineCurve seam, bool fixedU, double fixedValue,
        BrepVertexId[] vertices, BrepEdgeId[] edges, List<FaceSeamRun> runs, CancellationToken cancellationToken)
    {
        var domain = new ParameterInterval(seam.DomainStart, seam.DomainEnd);
        var members = runs.Select(run => run.Edge).ToHashSet();
        var touchingEdges = new Dictionary<BrepVertexId, List<BrepEdgeId>>();
        var contact = false;
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            AddIncidentEdge(edge.StartVertex, id);
            if (edge.EndVertex != edge.StartVertex)
                AddIncidentEdge(edge.EndVertex, id);
        }
        foreach (var id in vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = GetVertex(id);
            var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, Math.Max(Tolerance, vertex.Tolerance), SingleResult: true);
            if (seam.SolvePoint(vertex.Point, options) is not [var hit, ..])
                continue;
            contact = true;
            if (hit.Distance < FaceSeamNearMiss)
                continue;
            var parameter = hit.Parameters.Min;
            var uv = fixedU ? new Point2d(fixedValue, parameter) : new(parameter, fixedValue);
            var tangent = seam.EvaluateWithDerivative(parameter).Derivative;
            var offset = vertex.Point.OffsetFrom(hit.Point);
            var gap = hit.Distance;
            if (surface.TryEvaluateNormal(uv.X, uv.Y, out var normal) && normal.Cross(tangent).TryNormalizeDirection(out var across))
                gap = Math.Abs(offset.Dot(across));
            if (gap < FaceSeamNearMiss)
                continue;
            if (gap > vertex.Tolerance || !touchingEdges.TryGetValue(id, out var incident) ||
                !HasCoincidentEdge(incident) || incident.Any(EdgeRunsBeside))
                return (true, true);
        }
        return (contact, false);

        void AddIncidentEdge(BrepVertexId? vertex, BrepEdgeId edge)
        {
            if (vertex is not { } id)
                return;
            if (!touchingEdges.TryGetValue(id, out var list))
                touchingEdges[id] = list = [];
            list.Add(edge);
        }

        bool HasCoincidentEdge(List<BrepEdgeId> incident)
        {
            foreach (var run in runs)
            {
                if (!incident.Contains(run.Edge) || run.MidpointGap >= FaceSeamNearMiss)
                    continue;
                var edge = GetEdge(run.Edge);
                if (CurveProximity.TryProveWithinDistance(edge.Curve, edge.Interval, seam, domain, FaceSeamNearMiss,
                        cancellationToken: cancellationToken))
                    return true;
            }
            return false;
        }

        bool EdgeRunsBeside(BrepEdgeId id)
        {
            if (members.Contains(id))
                return false;
            var edge = GetEdge(id);
            var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, Math.Max(Tolerance, edge.Tolerance), SingleResult: true);
            return seam.SolvePoint(edge.Curve.Evaluate(edge.Interval.Midpoint), options).Length != 0;
        }
    }
}
