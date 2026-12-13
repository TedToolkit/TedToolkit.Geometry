// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the smooth-End patch and trim/merge in solidcore/src/blend/fillet_executive/p3.rs.

using System.Diagnostics.CodeAnalysis;
using Retry = TedToolkit.Geometry.ExactRoundBuilder.PreparedCylinderRetry;
using EndCuts = TedToolkit.Geometry.ExactRoundBuilder.CylinderRetrySupportCuts;
using ContactRail = TedToolkit.Geometry.ExactRoundBuilder.CylinderRetryContactRail;
using SupportCut = TedToolkit.Geometry.ExactRoundBuilder.CylinderRetrySupportCut;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record CylinderRetryOpening(Brep Retained, BrepEdgeId[] Boundary,
        IReadOnlyDictionary<BrepEdgeId, BrepEdgeId> HeldEdges, BrepEdgeId Ruling, ParameterInterval RulingClock,
        BrepVertexId NearCorner, BrepVertexId FarCorner, BrepVertexId Transition);

    internal CylinderRetryOpening? TryPrepareCylinderRetryOpening(Retry retry, EndCuts ends, double tolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;

        try
        {
            return Prepare();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        CylinderRetryOpening? Prepare()
        {
            var near = retry.Near.Vertex;
            var far = retry.Far.Vertex;
            var cylinder = retry.CylinderFace;
            var flat = retry.Far.PlaneFace;
            var pocket = retry.PocketFace;
            var guide = GetEdge(retry.Guide);
            var ruling = GetEdge(retry.Far.TangentRuling);
            if (near == far || cylinder == flat || cylinder == pocket || flat == pocket ||
                !HasRetryRadialPair(retry.Guide, cylinder, pocket) ||
                !HasRetryRadialPair(retry.Far.TangentRuling, cylinder, flat) ||
                !((guide.StartVertex == near && guide.EndVertex == far) || (guide.StartVertex == far && guide.EndVertex == near)) ||
                ruling.StartVertex is not { } oldA || ruling.EndVertex is not { } oldB || oldA == oldB ||
                (oldA == far) == (oldB == far))
                return null;

            var curveBranch = retry.Rails.Curved;
            var flatBranch = retry.Rails.Flat;
            var arriving = curveBranch.Wall.Curve.Evaluate(curveBranch.TransitionParameter);
            var departing = flatBranch.Wall.Curve.Evaluate(flatBranch.TransitionParameter);
            var crossing = BrepCurveGeometry.SolvePoint(ruling, departing, new(CurvePointQuery.Intersect, tolerance));
            if (crossing is not [var hit] || hit.IsRange || !(ruling.Interval.Min < hit.Parameters.Min &&
                hit.Parameters.Min < ruling.Interval.Max))
                return null;
            var station = hit.Parameters.Min;
            var heldPoint = ruling.Curve.Evaluate(station);
            if (!RetryPointsAgree(heldPoint, arriving, tolerance) || !RetryPointsAgree(heldPoint, departing, tolerance))
                return null;

            var transition = new BrepVertexId(_vertices.Length);
            var uvCyl = ReadRetryEdgeUv(retry.Far.TangentRuling, cylinder, station);
            var uvFlat = ReadRetryEdgeUv(retry.Far.TangentRuling, flat, station);
            var sphereJoint = curveBranch.Pocket.Curve.Evaluate(curveBranch.TransitionParameter);
            if (uvCyl is null || uvFlat is null ||
                !RetryPointsAgree(sphereJoint, flatBranch.Pocket.Curve.Evaluate(flatBranch.TransitionParameter), tolerance) ||
                !TryGetFaceParametersAtPoint(pocket, sphereJoint, tolerance, out var spherePosition))
                return null;
            var sphereUv = new Point3d(spherePosition.X, spherePosition.Y, 0);

            // Split the authored cylinder/plane ruling once in its held clock. All incident
            // traces use that same vertex and the old trim from each side at that parameter.
            var oldRemote = oldA == far ? oldB : oldA;
            var cutVertex = new BrepVertex(heldPoint) { Tolerance = tolerance };
            var (divided, pieces) = ApplyBoundarySplits([.. _vertices, cutVertex],
                new() { [retry.Far.TangentRuling] = [(station, transition)] }, cancellationToken, preserveMatchedTrimParameters: true);
            var children = pieces[retry.Far.TangentRuling];
            if (children is not [var first, var second])
                return null;
            var (goneRuling, heldRuling) = oldA == far ? (first, second) : (second, first);

            if (Side(ends.Near.Wall, cylinder, near, retry.Near.TangentRuling) is not { } nearWall ||
                Side(ends.Far.Wall, flat, far, retry.Far.PocketContinuation) is not { } farWall ||
                Side(ends.Near.Pocket, pocket, near, retry.Near.PocketContinuation) is not { } nearPocket ||
                Side(ends.Far.Pocket, pocket, far, retry.Far.PocketContinuation) is not { } farPocket ||
                Rail(curveBranch.Wall, curveBranch.TransitionParameter, ends.Near.Wall, uvCyl.Value) is not { } cylinderRail ||
                Rail(flatBranch.Wall, flatBranch.TransitionParameter, ends.Far.Wall, uvFlat.Value) is not { } planeRail ||
                Rail(curveBranch.Pocket, curveBranch.TransitionParameter, ends.Near.Pocket, sphereUv) is not { } sphereNear ||
                Rail(flatBranch.Pocket, flatBranch.TransitionParameter, ends.Far.Pocket, sphereUv) is not { } sphereFar)
                return null;

            // Each path divides one original face into a kept fragment and the guide-side
            // fragment. Interior joints share one authored UV before trim-network insertion.
            var fragments = new HashSet<BrepFaceId>();
            var barriers = new HashSet<BrepEdgeId>();
            var partitions = new List<(BrepFaceId First, BrepFaceId Second)>();
            if (!Partition(cylinder, [nearWall, cylinderRail]) || !Partition(flat, [planeRail, farWall]) ||
                !Partition(pocket, [nearPocket, sphereNear, sphereFar, farPocket]))
                return null;

            var guideUses = divided.GetRadialEdgeUses(retry.Guide);
            if (guideUses.Length != 2 || !TryReadRolloverDiscard(divided, guideUses[0].Face, fragments, barriers, [],
                    cancellationToken, out var discard) || discard.Count != 3 || !discard.Contains(guideUses[1].Face) ||
                partitions.Any(pair => discard.Contains(pair.First) == discard.Contains(pair.Second)) ||
                !BothIn(goneRuling, discard, expected: true) || !BothIn(heldRuling, discard, expected: false))
                return null;

            var retained = divided.RemoveFacesWithMaps([.. discard], out var edgeMap, out var vertexMap, out _, cancellationToken);
            if (retained.Faces.Length != Faces.Length || edgeMap.ContainsKey(retry.Guide) || edgeMap.ContainsKey(goneRuling) ||
                !edgeMap.TryGetValue(heldRuling, out var keptRuling) ||
                !vertexMap.TryGetValue(near, out var keptNear) || !vertexMap.TryGetValue(far, out var keptFar) ||
                !vertexMap.TryGetValue(transition, out var keptTransition) ||
                !vertexMap.TryGetValue(oldRemote, out var keptRemote) ||
                !SameRetryVertex(GetVertex(near), retained.GetVertex(keptNear)) ||
                !SameRetryVertex(GetVertex(far), retained.GetVertex(keptFar)) ||
                !SameRetryVertex(GetVertex(oldRemote), retained.GetVertex(keptRemote)))
                return null;

            var shortened = retained.GetEdge(keptRuling);
            var expected = oldA == far ? new ParameterInterval(station, ruling.Interval.Max) : new(ruling.Interval.Min, station);
            if (!ReferenceEquals(shortened.Curve, ruling.Curve) || !Equals(shortened.CurveLabel, ruling.CurveLabel) ||
                shortened.Interval != expected || shortened.Tolerance != ruling.Tolerance ||
                shortened.StartVertex != (oldA == far ? keptTransition : keptRemote) ||
                shortened.EndVertex != (oldA == far ? keptRemote : keptTransition) ||
                !RetainsRetryEdgeTrims(retry.Far.TangentRuling, retained, keptRuling, clip: true))
                return null;

            var boundary = barriers.Select(edge => edgeMap[edge]).OrderBy(edge => edge.Index).ToArray();
            if (boundary.Length != 8 || boundary.Any(edge => retained.GetRadialEdgeUses(edge).Length != 1) ||
                Enumerable.Range(0, retained.Edges.Length).Count(i => retained.GetRadialEdgeUses(new(i)).Length == 1) != 8)
                return null;

            var held = new Dictionary<BrepEdgeId, BrepEdgeId>();
            foreach (var source in new[] { retry.Near.TangentRuling, retry.Near.PocketContinuation, retry.Far.PocketContinuation })
            {
                if (!edgeMap.TryGetValue(source, out var mapped) || !SameRetryEdge(this, source, retained, mapped) ||
                    !RetainsRetryEdgeTrims(source, retained, mapped, clip: false))
                    return null;
                held.Add(source, mapped);
            }

            return new(retained, boundary, held, keptRuling, expected, keptNear, keptFar, keptTransition);

            bool Partition(BrepFaceId owner, List<FaceCutGuide> path)
            {
                if (divided.SplitFaceByTraces(owner, path, tolerance, cancellationToken) is not { } split || split.Regions.Length != 2)
                    return false;
                divided = split.Body;
                var a = split.Regions[0].Face;
                var b = split.Regions[1].Face;
                var added = divided.GetFaceEdgeIds(a).Intersect(divided.GetFaceEdgeIds(b)).ToArray();
                if (added.Length != path.Count || added.Any(edge => !barriers.Add(edge)))
                    return false;
                fragments.Add(a);
                fragments.Add(b);
                partitions.Add((a, b));
                return true;
            }

            bool BothIn(BrepEdgeId id, HashSet<BrepFaceId> faces, bool expected) =>
                divided.GetRadialEdgeUses(id) is [var left, var right] &&
                faces.Contains(left.Face) == expected && faces.Contains(right.Face) == expected;
        }

        FaceCutGuide? Side(SupportCut cut, BrepFaceId owner, BrepVertexId corner, BrepEdgeId held)
        {
            if (cut.Owner != owner || cut.Corner != corner || cut.HeldSide != held ||
                cut.Curve.ControlPoints[0] != GetVertex(corner).Point || !(cut.OwnerLiftGap <= tolerance))
                return null;
            return new(cut.Curve, new(GetFace(owner).Surface, cut.OwnerParameters));
        }

        FaceCutGuide? Rail(ContactRail rail, double transition, SupportCut side, Point3d transitionUv)
        {
            var face = GetFace(side.Owner);
            var surface = face.Surface;
            var end = rail.End.Parameters.Min;
            var sideUv = side.OwnerParameters.ControlPoints[^1];
            var interval = new ParameterInterval(Math.Min(end, transition), Math.Max(end, transition));
            if (side.RailParameter != end || side.Curve.ControlPoints[^1] != rail.End.Point || !(interval.Length > 0) ||
                !ExactRoundBuilder.TryFitCylinderRetryStockTrim(rail, transition, face, tolerance, out var uv, out _,
                    cancellationToken) || !uv.IsClamped)
                return null;

            var controls = uv.ControlPoints.ToArray();
            controls[0] = end < transition ? sideUv : transitionUv;
            controls[^1] = end < transition ? transitionUv : sideUv;
            var trim = BSplineCurve.FromControlNet(uv.Degree, controls, uv.Knots, uv.Weights);
            var spatial = rail.Curve.Extract(interval);
            if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, trim, surface, surface.ActiveSurfaceBounds, interval, tolerance,
                    cancellationToken, out _, allowPolynomialTaylor: true))
                return null;
            return new(spatial, new(surface, trim));
        }
    }

    internal bool TryInsertCylinderRetryPrepared(Retry retry, EndCuts ends, Brep replacement, double tolerance,
        [NotNullWhen(true)] out Brep? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (replacement.Faces.Length != 4 || !replacement.IsOrientedSheet ||
            TryPrepareCylinderRetryOpening(retry, ends, tolerance, cancellationToken) is not { } opening)
            return false;

        try
        {
            var retained = opening.Retained;
            var fillBoundary = Enumerable.Range(0, replacement.Edges.Length)
                .Where(id => replacement.GetRadialEdgeUses(new(id)).Length == 1).Select(id => id + retained.Edges.Length).ToHashSet();
            if (fillBoundary.Count != opening.Boundary.Length)
                return false;
            var retainedOutwardSenses = ReadRetryRetainedOutwardSenses(retained);
            int[][] origins;
            var sewn = retainedOutwardSenses is not null
                ? BrepStitcher.ClosePreparedOpening(retained, replacement, tolerance, retainedOutwardSenses, cancellationToken, out origins)
                : BrepStitcher.ClosePreparedOpening(retained, replacement, tolerance, out origins);
            if (!IsValidRolloverClosure(sewn, opening.Boundary.Length, cancellationToken) ||
                sewn.Body.Faces.Length != retained.Faces.Length + replacement.Faces.Length)
                return false;

            var boundary = opening.Boundary.Select(id => id.Index).ToHashSet();
            var combined = new HashSet<BrepEdgeId>();
            var mapping = new Dictionary<BrepEdgeId, BrepEdgeId>();
            for (var i = 0; i < origins.Length; i++)
            {
                var target = new BrepEdgeId(i);
                if (origins[i] is [var source] && source < retained.Edges.Length)
                    mapping.Add(new(source), target);
                else if (origins[i].Any(id => boundary.Contains(id) || fillBoundary.Contains(id)))
                {
                    if (origins[i].Length != 2 || origins[i].Count(boundary.Remove) != 1 ||
                        origins[i].Count(fillBoundary.Remove) != 1 || sewn.Body.GetRadialEdgeUses(target).Length != 2)
                        return false;
                    combined.Add(target);
                }
            }
            if (boundary.Count != 0 || fillBoundary.Count != 0 || combined.Count != opening.Boundary.Length ||
                !mapping.TryGetValue(opening.Ruling, out var ruled))
                return false;

            var candidate = sewn.Body.MatchSewnTrimIntervals(combined, cancellationToken, makePortable: true);
            if (!SameRetryRuling(opening, candidate, ruled, tolerance) ||
                !retained.RetainsRetryEdgeTrims(opening.Ruling, candidate, ruled, clip: false))
                return false;
            foreach (var held in opening.HeldEdges.Values)
            {
                if (!mapping.TryGetValue(held, out var mapped) || !SameRetryEdge(retained, held, candidate, mapped) ||
                    !retained.RetainsRetryEdgeTrims(held, candidate, mapped, clip: false))
                    return false;
            }
            foreach (var edge in combined)
                if (!candidate.TryBoundEdgeTrimGap(edge, tolerance, out _, cancellationToken))
                    return false;
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            result = candidate;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool[]? ReadRetryRetainedOutwardSenses(Brep retained)
    {
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0) || _faces.Length != retained.Faces.Length)
            return null;
        var sourceFaces = new Dictionary<BSplineSurface, BrepFaceId>(ReferenceEqualityComparer.Instance);
        for (var i = 0; i < _faces.Length; i++)
            if (!sourceFaces.TryAdd(_faces[i].Surface, new(i)))
                return null;

        var senses = new bool[_faces.Length];
        for (var i = 0; i < senses.Length; i++)
        {
            var face = retained.GetFace(new(i));
            if (!sourceFaces.Remove(face.Surface, out var source) || !ReferenceEquals(face.NurbsForm, _faces[source.Index].NurbsForm) ||
                !ReferenceEquals(face.Plane, _faces[source.Index].Plane))
                return null;
            senses[i] = ReadOutwardFaceUse(source).IsReversed;
        }
        return senses;
    }

    private bool HasRetryRadialPair(BrepEdgeId edge, BrepFaceId faceA, BrepFaceId faceB) =>
        GetRadialEdgeUses(edge) is [var a, var b] &&
        (a.Face == faceA && b.Face == faceB || a.Face == faceB && b.Face == faceA);

    private Point3d? ReadRetryEdgeUv(BrepEdgeId edge, BrepFaceId face, double station)
    {
        var uses = GetRadialEdgeUses(edge);
        var interval = GetEdge(edge).Interval;
        foreach (var use in uses)
        {
            if (use.Face != face)
                continue;
            var trim = ReadRetryTrim(use);
            if (!interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                return null;
            return trim.ParameterCurve.Evaluate(station);
        }
        return null;
    }

    private bool RetainsRetryEdgeTrims(BrepEdgeId source, Brep target, BrepEdgeId mapped, bool clip)
    {
        var oldUses = GetRadialEdgeUses(source);
        var newUses = target.GetRadialEdgeUses(mapped);
        var range = target.GetEdge(mapped).Interval;
        if (oldUses.Length != 2 || newUses.Length != 2)
            return false;
        foreach (var read in oldUses)
        {
            var old = ReadRetryTrim(read);
            var support = GetFace(read.Face).Surface;
            var match = 0;
            foreach (var write in newUses)
            {
                var next = target.ReadRetryTrim(write);
                if (!ReferenceEquals(support, target.GetFace(write.Face).Surface) || old.IsReversed != next.IsReversed)
                    continue;
                var original = old.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : old.ParameterCurve;
                if (clip ? next.ParameterCurve is BoundedUvCurve window && ReferenceEquals(window.Source, original) &&
                    range.HasSameBounds(window.DomainStart, window.DomainEnd) : ReferenceEquals(old.ParameterCurve, next.ParameterCurve))
                    match++;
            }
            if (match != 1)
                return false;
        }
        return true;
    }

    private BrepTrim ReadRetryTrim(BrepEdgeUseReference use) =>
        GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool SameRetryRuling(CylinderRetryOpening opening, Brep target, BrepEdgeId mapped, double tolerance)
    {
        var retained = opening.Retained;
        var a = retained.GetEdge(opening.Ruling);
        var b = target.GetEdge(mapped);
        return ReferenceEquals(a.Curve, b.Curve) && Equals(a.CurveLabel, b.CurveLabel) &&
            b.Interval == opening.RulingClock && a.Tolerance == b.Tolerance &&
            Vertex(a.StartVertex, b.StartVertex) && Vertex(a.EndVertex, b.EndVertex);

        bool Vertex(BrepVertexId? oldId, BrepVertexId? newId)
        {
            if (oldId is not { } source || newId is not { } destination)
                return false;
            var first = retained.GetVertex(source);
            var second = target.GetVertex(destination);
            // The station is new. It keeps its exact position on the held ruling and may
            // absorb only the bounded gap to the fill's incident edges.
            return source == opening.Transition
                ? first.Point == second.Point && second.Tolerance <= first.Tolerance + 2 * tolerance
                : SameRetryVertex(first, second);
        }
    }

    private static bool SameRetryEdge(Brep source, BrepEdgeId original, Brep target, BrepEdgeId mapped)
    {
        var a = source.GetEdge(original);
        var b = target.GetEdge(mapped);
        return ReferenceEquals(a.Curve, b.Curve) && Equals(a.CurveLabel, b.CurveLabel) &&
            a.Interval == b.Interval && a.Tolerance == b.Tolerance &&
            a.StartVertex is { } aStart && b.StartVertex is { } bStart &&
            a.EndVertex is { } aEnd && b.EndVertex is { } bEnd &&
            SameRetryVertex(source.GetVertex(aStart), target.GetVertex(bStart)) &&
            SameRetryVertex(source.GetVertex(aEnd), target.GetVertex(bEnd));
    }

    private static bool SameRetryVertex(BrepVertex first, BrepVertex second) =>
        first.Point == second.Point && first.Tolerance == second.Tolerance;

    private static bool RetryPointsAgree(Point3d first, Point3d second, double tolerance) =>
        CertifiedGeometry.Distance(first, second).AtMost(tolerance) == ToleranceVerdict.Yes;
}
