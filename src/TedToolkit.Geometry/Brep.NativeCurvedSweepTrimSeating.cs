// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p3.rs::create_uv_trim_curves and
// topology/face/p2.rs::fix_uv_trim_curves_notified and keep_trim_covered for regular HCR joints.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TrySeatNativeSweepGuideTrims(int firstNewVertex, CancellationToken cancellationToken)
    {
        var loops = (BrepLoop[])_loops.Clone();
        var edited = new HashSet<BrepEdgeId>();
        BrepEdge[]? edges = null;
        BrepVertex[]? vertices = null;
        foreach (var face in _faces)
        {
            var surface = face.Surface;
            var domain = surface.ActiveSurfaceBounds;
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                BrepTrim[]? trims = null;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (ReadFaceVertexUse(loop, i, reversed: false) is not { } vertex || vertex.Index < firstNewVertex)
                        continue;
                    var previous = (i + loop.TrimCount - 1) % loop.TrimCount;
                    var outgoing = trims?[i] ?? loop.GetTrim(i);
                    var incoming = trims?[previous] ?? loop.GetTrim(previous);
                    if (outgoing.Edge is not { } outEdge || incoming.Edge is not { } inEdge || outEdge == inEdge)
                        return null;
                    var start = EvaluateParameterTrim(outgoing, 0);
                    var end = EvaluateParameterTrim(incoming, 1);
                    var uvGap = start.DistanceTo(end);

                    // CreateUVTrimCurves only asks to close a nonzero scaled joint gap.
                    const double effectiveZero = 1e-12;
                    if (uvGap <= effectiveZero * (1 + Math.Max(Math.Abs(start.X), Math.Abs(start.Y))) ||
                        uvGap > domain.MinimumLength / 20)
                        continue;
                    if (!TryProjectFaceVertexUse(face, loop, reversed: false, i, out var projection, cancellationToken) ||
                        !TrySeatNativeSweepTrimEnd(outgoing, surface, projection.Parameters, atStart: !outgoing.IsReversed,
                            out var seatedOutgoing) ||
                        !TrySeatNativeSweepTrimEnd(incoming, surface, projection.Parameters, atStart: incoming.IsReversed,
                            out var seatedIncoming))
                        return null;

                    trims ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                    trims[i] = seatedOutgoing;
                    trims[previous] = seatedIncoming;
                    KeepCovered(face, outEdge, outgoing, seatedOutgoing);
                    KeepCovered(face, inEdge, incoming, seatedIncoming);
                }
                if (trims is not null)
                    loops[id.Index] = new(trims, loop.Vertex);
            }
        }

        if (edited.Count == 0)
            return this;
        var body = new Brep(vertices ?? _vertices, edges ?? _edges, loops, _faces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);
        // The HCR path also requires a whole-edge lift proof at equal parameters.
        foreach (var edge in edited)
        {
            var budget = Math.Max(Tolerance, body.GetEdge(edge).Tolerance);
            if (!body.TryBoundEdgeTrimGap(edge, budget, out _, cancellationToken, usePiecewiseSplineProof: true))
                return null;
        }
        return body;

        void KeepCovered(BrepFace face, BrepEdgeId id, BrepTrim before, BrepTrim after)
        {
            edited.Add(id);
            CoverEditedTrim(face, id, before, after, ref edges, ref vertices, certifyGeometry: true, cancellationToken);
        }
    }

    private void CoverEditedTrim(BrepFace face, BrepEdgeId id, BrepTrim before, BrepTrim after,
        ref BrepEdge[]? edges, ref BrepVertex[]? vertices, bool certifyGeometry, CancellationToken cancellationToken)
    {
        var edge = edges?[id.Index] ?? GetEdge(id);
        var zone = HeldTrimCoverageTolerance(face, id, edge.Tolerance, before.ParameterCurve,
            after.ParameterCurve, cancellationToken, certifyGeometry);
        if (zone <= edge.Tolerance)
            return;
        edges ??= (BrepEdge[])_edges.Clone();
        edges[id.Index] = edge with { Tolerance = zone };
        GrowVertex(edge.StartVertex, zone, ref vertices);
        GrowVertex(edge.EndVertex, zone, ref vertices);

        void GrowVertex(BrepVertexId? endpoint, double required, ref BrepVertex[]? updated)
        {
            if (endpoint is not { } vertex)
                return;
            var value = updated?[vertex.Index] ?? GetVertex(vertex);
            if (value.Tolerance >= required)
                return;
            updated ??= (BrepVertex[])_vertices.Clone();
            updated[vertex.Index] = value with { Tolerance = required };
        }
    }

    // topology/face/p2.rs::keep_trim_covered. The certified policy uses samples only
    // to select the proof order. Fast edits fall back here when the samples cannot decide.
    internal double HeldTrimCoverageTolerance(BrepFace face, BrepEdgeId id, double tolerance,
        ICurve3d before, ICurve3d after, CancellationToken cancellationToken, bool certifyGeometry = true)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var edge = GetEdge(id);
        if (ReferenceEquals(before, after) || IsEdgeToleranceTooWide(tolerance))
            return tolerance;
        if (!certifyGeometry && TrySampleEditedTrimTolerance(face, edge, tolerance, before, after, cancellationToken, out var sampled))
            return sampled;
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.OffsetDefinition is not null || face.DraftedSurface is not null ||
            edge.Interval.Length <= 0 || edge.Curve is null)
            return tolerance;

        var spatial = edge.Curve switch
        {
            BSplineCurve spline => spline,
            LineSegment3d line => line.ToBSplineCurve(),
            _ => null,
        };
        if (spatial is null)
            return tolerance;
        var formError = face.Plane is { } plane ? BoundEdgeTrimPlaneForm(plane, face.Surface) : 0;
        var room = ((RoundedInterval)tolerance).TightSubtract(formError).Low;
        if (!(room > 0 && double.IsFinite(room)))
            return tolerance;
        var resolution = .001 * ReadHeldTrimFit(id, tolerance, cancellationToken);
        var seenPast = TrimGapSeenPast(face, edge, before, tolerance, out _, cancellationToken);
        if (seenPast && !WasCovered())
            return tolerance;

        // The edited image has a conditional budget while it can still prove coverage.
        // The original image needs its own proof only when a raise remains possible.
        const int editedPieces = 64;
        if (!Bound(after, editedPieces, out var allowance) || !(allowance > tolerance && double.IsFinite(allowance)) ||
            !(seenPast || WasCovered()) || IsEdgeToleranceTooWide(allowance))
            return tolerance;
        return allowance;

        bool WasCovered() => Bound(before, null, out var gap) && gap <= tolerance;

        bool Bound(ICurve3d trim, int? budget, out double bound)
        {
            bound = 0;
            if (trim.DomainStart > edge.Interval.Min || trim.DomainEnd < edge.Interval.Max)
                return false;
            if (trim is BoundedUvCurve bounded)
                trim = bounded.Source;
            if (trim is LineSegment3d line)
                trim = line.ToBSplineCurve();
            if (!CurveGapQueries.TryBoundTrimImageGapCore(spatial, trim, face.Surface, null, out var gap,
                    edge.Interval, edge.Interval, face.Surface.ActiveSurfaceBounds, resolution, room, budget, cancellationToken))
                return false;
            bound = ((RoundedInterval)gap).TightAdd(formError).High;
            return true;
        }
    }

    // topology/edgeuse/p3.rs::fit_tolerance. A large zone inherited from another
    // trim can never grant the proof a coarser fit than the edge's support requires.
    private double ReadHeldTrimFit(BrepEdgeId id, double tolerance, CancellationToken cancellationToken)
    {
        var incident = DefaultTolerance;
        var uses = GetRadialEdgeUses(id);
        foreach (var occurrence in uses)
            incident = Math.Max(incident, GetFace(occurrence.Face).Tolerance);
        if (tolerance <= Math.Max(incident, Tolerance))
            return tolerance;

        var maximum = 0d;
        var seen = new HashSet<BrepFaceId>();
        foreach (var occurrence in uses)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (seen.Add(occurrence.Face) && TryGetMaximumEdgeFaceGap(occurrence, out var sample, cancellationToken))
                maximum = Math.Max(maximum, sample.Target.Distance);
        }
        return tolerance <= HealingGapGain * maximum
            ? Math.Min(tolerance, HealingTolerance(Tolerance, 0, maximum, incident))
            : tolerance;
    }

    private static bool TrySeatNativeSweepTrimEnd(BrepTrim trim, BSplineSurface surface, Point2d target, bool atStart,
        out BrepTrim result)
    {
        result = trim;
        var span = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
        var spline = BrepCurveGeometry.ToBoundedSpline(trim.ParameterCurve, span, 0);
        if (!spline.IsClamped || spline.ControlPoints.Length < 2)
            return false;
        foreach (var weight in spline.Weights)
            if (weight != 1)
                return false;
        var domain = surface.ActiveSurfaceBounds;
        var points = spline.ControlPoints.ToArray();
        var index = atStart ? 0 : points.Length - 1;
        var nextIndex = atStart ? 1 : points.Length - 2;
        var point = new Point2d(points[index].X, points[index].Y);
        var next = new Point2d(points[nextIndex].X, points[nextIndex].Y);
        if (point == target)
            return true;

        // The pinned end move stops at the first control leg when it reaches
        // twenty times the gap, both in UV and on the lifted surface polygon.
        // A degree-one two-pole trim always stops at its other endpoint.
        if (points.Length > 2)
        {
            const double reach = 20;
            var lift = Lift(point);
            var surfaceLeg = Math.Sqrt(Lift(next).OffsetFrom(lift).LengthSquared);
            var surfaceGap = Math.Sqrt(Lift(target).OffsetFrom(lift).LengthSquared);
            if (!(next.DistanceTo(point) >= reach * target.DistanceTo(point) && surfaceLeg >= reach * surfaceGap))
                return false;
        }

        points[index] = new(target.X, target.Y, points[index].Z);
        result = trim with { ParameterCurve = new BSplineCurve(spline.Degree, points, spline.Knots, spline.Weights) };
        return true;

        Point3d Lift(Point2d uv)
        {
            uv = domain.Clamp(uv);
            return surface.Evaluate(uv.X, uv.Y);
        }
    }
}
