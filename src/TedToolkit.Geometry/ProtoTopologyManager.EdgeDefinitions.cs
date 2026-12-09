// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge definition lookup and resolution in topology/proto_topology/p1/proto.rs and p2.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private const double TwoBranchesBeyondReach = 10;
    private bool KeepDistinctBooleanRims { get; init; }

    internal (ProtoEdgeId Edge, bool IdenticalDefinition)? FindEdge(ProtoEdge candidate,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (candidate.Start is not { } start || candidate.End is not { } end)
            return null;
        var startVertex = RequireVertex(start);
        var endVertex = RequireVertex(end);
        var candidateCurve = candidate.PrimaryCurve;
        foreach (var id in endVertex.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var existing = GetEdge(id);
            if (!HaveSameEnds(existing, candidate, reverse: false) && !HaveSameEnds(existing, candidate, reverse: true))
                continue;
            var sameShape = false;
            if (Compare(existing.PrimaryCurve))
                return (id, true);
            foreach (var other in existing.OtherCurves.Span)
                if (Compare(other))
                    return (id, true);
            if (sameShape)
                return (id, false);

            bool Compare(ProtoEdgeCurve curve)
            {
                if (!HaveSameSampledShape(curve, candidateCurve, _captureDistance, out var match) ||
                    KeepDistinctBooleanRims && ProvesDistinctBooleanRimRuns(curve, candidateCurve, cancellationToken))
                    return false;
                var identical = HaveSameSources(curve, candidateCurve);
                if (identical && match is { } drop && ProvesDistinctFaceBranches(curve, drop, startVertex, endVertex))
                    return false;
                sameShape = true;
                return identical;
            }
        }
        return null;
    }

    private bool ProvesDistinctFaceBranches(ProtoEdgeCurve first, SampledEdgeMatch match, Vertex start, Vertex end)
    {
        if (first.Definition is not { Sources: { } sources } definition || !sources.First.IsOnFace || !sources.Second.IsOnFace ||
            ReferenceEquals(sources.First.Body, sources.Second.Body) || start.AbsorptionIsIncomplete || end.AbsorptionIsIncomplete)
            return false;

        // SolidCore's IsSameEdgeDefinition uses the capture distance to find a candidate. The definition and
        // working endpoint balls decide whether two runs of the same interior face pair can be one edge.
        var midpoint = new RoundedVector3d(match.Midpoint);
        var gap = (midpoint - new RoundedVector3d(match.Foot)).Length().Low;
        var reach = ((RoundedInterval)definition.Tolerance + _contactTolerance) * TwoBranchesBeyondReach;
        return gap > reach.High && gap > Math.Min(start.Tolerance, end.Tolerance) &&
            (midpoint - new RoundedVector3d(start.Position)).Length().Low > start.Tolerance &&
            (midpoint - new RoundedVector3d(end.Position)).Length().Low > end.Tolerance;
    }

    private bool ProvesDistinctBooleanRimRuns(ProtoEdgeCurve first, ProtoEdgeCurve second, CancellationToken cancellationToken)
    {
        if (first.Definition?.Sources is not { } a || second.Definition?.Sources is not { } b ||
            !ReferenceEquals(a.First.Body, b.First.Body) || !ReferenceEquals(a.Second.Body, b.Second.Body))
            return false;
        if (a.Second.Witness.Edge.HasValue && b.First.Witness.Edge.HasValue)
            (first, second, a, b) = (second, first, b, a);
        return b.First.IsOnFace && b.First.Witness.Face is { } capA && a.Second.IsOnFace && a.Second.Witness.Face is { } capB &&
            ReadBooleanCapRim(first, a.First, capA) is { } rimA && ReadBooleanCapRim(second, b.Second, capB) is { } rimB &&
            ProvesDistinctBooleanRimRuns(rimA, rimB, cancellationToken);
    }

    private readonly record struct BooleanCapRim(ProtoEdgeCurve Guide, Brep Body, BrepEdgeId Edge, BrepFaceId? Cap);

    private static BooleanCapRim? ReadBooleanCapRim(ProtoEdgeCurve guide, ProtoBoundaryContact contact, BrepFaceId? cap = null) =>
        contact.Witness.Edge is { } id && contact.Witness.EdgeParameter is { } station && contact.Body.GetEdge(id).Interval.Contains(station)
            ? new(guide, contact.Body, id, cap) : null;

    private bool ProvesDistinctBooleanRimRuns(BooleanCapRim a, BooleanCapRim b, CancellationToken cancellationToken)
    {
        var first = a.Guide;
        var second = b.Guide;
        try
        {
            if (!IsCylinderCapRim(a, _contactTolerance, cancellationToken) || !IsCylinderCapRim(b, _contactTolerance, cancellationToken) ||
                !CertifiedCurveSegments.TryGetPoint(first.Curve, first.Interval.Midpoint, SplineKnotSide.Right, out var midpoint) ||
                !CertifiedCurveSegments.TryReadProfile(second.Curve, second.Interval, out var pieces) || pieces.Count == 0)
                return false;

            var chord = first.Curve.Evaluate(first.Interval.Max, SplineKnotSide.Left).OffsetFrom(first.Curve.Evaluate(first.Interval.Min));
            if (!chord.TryNormalizeDirection(out var along))
                return false;
            var difference = first.Curve.Evaluate(first.Interval.Midpoint).OffsetFrom(second.Curve.Evaluate(second.Interval.Midpoint));
            if (!difference.Subtract(along.Scale(difference.Dot(along))).TryNormalizeDirection(out var direction))
                return false;
            var normal = new RoundedVector3d(direction);
            var margin = ((RoundedInterval)(_contactTolerance / 8)).TightMultiply(normal.ScaledLength()).High;
            // The two rim arcs can share both end vertices. An enclosed point outside the entire
            // other positive-weight control hull proves that the runs are distinct.
            foreach (var piece in pieces)
            foreach (var control in piece)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!(control.Weight.Low > 0 && (midpoint - control.Project()).Dot(normal).Low > margin))
                    return false;
            }
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool IsCylinderCapRim(BooleanCapRim rim, double tolerance, CancellationToken cancellationToken)
    {
        var guide = rim.Guide;
        if (guide.Curve is not BSplineCurve { Degree: 2, Weights.IsEmpty: false } curve ||
            !(curve.DomainStart <= guide.Interval.Min && guide.Interval.Min < guide.Interval.Max && guide.Interval.Max <= curve.DomainEnd))
            return false;

        var body = rim.Body;
        var edge = body.GetEdge(rim.Edge);
        var radial = body.GetRadialEdgeUses(rim.Edge);
        if (edge.StartVertex is not { } vertex || edge.EndVertex != vertex || edge.Curve is not BSplineCurve original ||
            edge.Interval.Min != original.DomainStart || edge.Interval.Max != original.DomainEnd || radial is not [var a, var b])
            return false;
        var (wall, cap) = body.GetFace(a.Face).SurfaceLabel is CylinderFaceLabel first
            ? (first, b.Face) : (body.GetFace(b.Face).SurfaceLabel as CylinderFaceLabel, a.Face);
        if (wall is not { Radius: > 0 } || rim.Cap is { } requiredCap && requiredCap != cap)
            return false;
        var capFace = body.GetFace(cap);
        var plane = capFace.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(capFace.Surface, relativeTolerance: 0) ??
            body.TryReadBooleanCylinderCapPlane(cap, tolerance, cancellationToken);
        if (plane is null || !plane.TryGetCertifiedNormal(default, out var normal))
            return false;

        var axis = wall.Frame.ZAxis;
        if (!(axis.Cross(normal.Direction).Length + normal.ErrorBound <= CertifiedGeometry.Gamma(64)))
            return false;
        var center = wall.Frame.Origin.Along(axis, plane.Origin.OffsetFrom(wall.Frame.Origin).Dot(axis));
        if (!Frame3d.TryReadOrthonormalAxes(center, wall.Frame.XAxis, wall.Frame.YAxis, out var frame))
            return false;
        var circle = new Circle3d(frame, wall.Radius);
        return ConicSectionForm.FromSpline(circle, original) is { Angles.Length: >= Math.Tau - 1e-9 } &&
            ConicSectionForm.FromSpline(circle, curve) is not null;
    }

    internal (ProtoEdgeId Edge, bool IsNew) FindOrAddEdge(ProtoEdge candidate, CancellationToken cancellationToken = default)
    {
        if (FindEdge(candidate, cancellationToken) is not { } found)
            return (AddEdge(candidate), true);
        _ = ValidateEdge(candidate);
        var existing = GetEdge(found.Edge);
        if (found.IdenticalDefinition && candidate.OtherCurves.IsEmpty)
            return (found.Edge, false);
        if (ReadOppositeDirection(existing, candidate) is not { } reversed)
            return (AddEdge(candidate), true);
        _edges[found.Edge.Index] = AppendEdgeDefinitions(existing, candidate, reversed, includePrimary: !found.IdenticalDefinition);
        return (found.Edge, false);
    }

    internal bool TryCombineCoincidentEdges(ProtoEdgeId survivor, ProtoEdgeId removed, double distance,
        CancellationToken cancellationToken = default)
    {
        ValidateTolerance(distance, nameof(distance));
        cancellationToken.ThrowIfCancellationRequested();
        var keep = GetEdge(survivor);
        var gone = GetEdge(removed);
        if (survivor == removed)
            return true;
        if (ReadOppositeDirection(keep, gone) is not { } backwards ||
            !HaveCertifiedSameRun(keep.Guide, gone.Guide, backwards, distance, cancellationToken))
            return false;

        CombineEdgeDefinitionsAndUses(survivor, removed, backwards);
        return true;
    }

    private void CombineEdgeDefinitionsAndUses(ProtoEdgeId survivor, ProtoEdgeId removed, bool backwards)
    {
        var keep = GetEdge(survivor);
        var gone = GetEdge(removed);
        _edges[survivor.Index] = AppendEdgeDefinitions(keep, gone, backwards, includePrimary: true) with
        {
            Tolerance = Math.Max(keep.Tolerance, gone.Tolerance),
        };
        CopyEdgeRelationships(removed, survivor);
        RemoveEdge(removed);
    }

    internal ProtoLoopResolution ResolveEdge(ProtoEdgeId id, CancellationToken cancellationToken = default)
    {
        var resolution = ResolveSelfLoop(id, cancellationToken);
        if (resolution.Kind == ProtoLoopResolutionKind.Retained)
            ResolveEdgeDefinitions(id, cancellationToken);
        else if (resolution.Kind == ProtoLoopResolutionKind.Split)
            foreach (var part in resolution.Segments.Span)
                ResolveEdgeDefinitions(part, cancellationToken);
        return resolution;
    }

    internal int ResolveEdgeDefinitions(ProtoEdgeId id, CancellationToken cancellationToken = default)
    {
        var edge = GetEdge(id);
        cancellationToken.ThrowIfCancellationRequested();
        if (edge.OtherCurves.IsEmpty)
            return 0;
        var definitions = new List<ProtoEdgeCurve>(edge.OtherCurves.Length + 1) { edge.PrimaryCurve };
        foreach (var curve in edge.OtherCurves.Span)
            definitions.Add(curve);
        for (var i = 0; i < definitions.Count - 1;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var removedFirst = false;
            for (var j = i + 1; j < definitions.Count;)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var discard = CompareDefinitions(definitions[i], definitions[j], edge.Tolerance);
                if (discard == DefinitionDiscard.First)
                {
                    definitions.RemoveAt(i);
                    i = Math.Max(0, i - 1);
                    removedFirst = true;
                    break;
                }
                if (discard == DefinitionDiscard.Second)
                    definitions.RemoveAt(j);
                else
                    j++;
            }
            if (!removedFirst)
                i++;
        }
        var count = edge.OtherCurves.Length + 1 - definitions.Count;
        if (count == 0)
            return 0;
        if (edge.IsSplitPart)
        {
            _edges[id.Index] = edge.WithDefinitions(definitions);
            return count;
        }
        var primary = definitions[0];
        var secondary = new ProtoEdgeCurve[definitions.Count - 1];
        for (var i = 1; i < definitions.Count; i++)
            secondary[i - 1] = definitions[i] with { IsReversed = primary.IsReversed ^ definitions[i].IsReversed };
        _edges[id.Index] = edge with
        {
            Curve = primary.Curve, Interval = primary.Interval, Definition = primary.Definition, OtherCurves = secondary,
            Start = primary.IsReversed ? edge.End : edge.Start, End = primary.IsReversed ? edge.Start : edge.End,
            StartDefinition = primary.IsReversed ? edge.EndDefinition : edge.StartDefinition,
            EndDefinition = primary.IsReversed ? edge.StartDefinition : edge.EndDefinition,
        };
        return count;
    }

    private static ProtoEdge AppendEdgeDefinitions(ProtoEdge keep, ProtoEdge other, bool reversed, bool includePrimary)
    {
        var sources = new ProtoEdgeCurve[keep.OtherCurves.Length + other.OtherCurves.Length + (includePrimary ? 1 : 0)];
        keep.OtherCurves.Span.CopyTo(sources);
        var next = keep.OtherCurves.Length;
        for (var i = 0; i < next; i++)
            sources[i] = WithKnownTolerance(sources[i], keep.Tolerance);
        if (includePrimary)
            sources[next++] = WithKnownTolerance(other.PrimaryCurve, other.Tolerance) with
            {
                IsReversed = other.PrimaryCurve.IsReversed ^ reversed,
            };
        foreach (var curve in other.OtherCurves.Span)
            sources[next++] = WithKnownTolerance(curve, other.Tolerance) with { IsReversed = curve.IsReversed ^ reversed };
        return keep with
        {
            Definition = keep.Definition ?? new(keep.Tolerance),
            StartDefinition = keep.StartDefinition ?? (reversed ? other.EndDefinition : other.StartDefinition),
            EndDefinition = keep.EndDefinition ?? (reversed ? other.StartDefinition : other.EndDefinition),
            OtherCurves = sources,
        };

        static ProtoEdgeCurve WithKnownTolerance(ProtoEdgeCurve curve, double tolerance) =>
            curve.Definition.HasValue ? curve : curve with { Definition = new(tolerance) };
    }

    private static bool HaveSameEnds(ProtoEdge first, ProtoEdge second, bool reverse) =>
        Same(first.Start, first.StartDefinition, reverse ? second.End : second.Start,
            reverse ? second.EndDefinition : second.StartDefinition) &&
        Same(first.End, first.EndDefinition, reverse ? second.Start : second.End,
            reverse ? second.StartDefinition : second.EndDefinition);

    private static bool Same(ProtoVertexId? first, int? firstDefinition, ProtoVertexId? second, int? secondDefinition) =>
        first == second && (firstDefinition is null || secondDefinition is null || firstDefinition == secondDefinition);

    private static bool? ReadOppositeDirection(ProtoEdge first, ProtoEdge second)
    {
        var aligned = HaveSameEnds(first, second, reverse: false);
        var opposed = HaveSameEnds(first, second, reverse: true);
        if (!aligned || !opposed)
            return aligned ? false : opposed ? true : null;
        try
        {
            var a = first.Curve.EvaluateJet(first.Interval.Evaluate(.5), SplineKnotSide.Right).FirstDerivative;
            var b = second.Curve.EvaluateJet(second.Interval.Evaluate(.5), SplineKnotSide.Right).FirstDerivative;
            return a.TryNormalizeDirection(out var x) && b.TryNormalizeDirection(out var y) ? x.Dot(y) < 0 : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool HaveCertifiedSameRun(ProtoEdgeCurve a, ProtoEdgeCurve b, bool backwards, double distance,
        CancellationToken cancellationToken)
    {
        try
        {
            if (!backwards && ReferenceEquals(a.Curve, b.Curve) && a.Interval == b.Interval)
                return true;
            if (ReadCertifiedEnds(a) is not { } first || ReadCertifiedEnds(b) is not { } second ||
                !(UpperDistance(first.Start, backwards ? second.End : second.Start) <= distance &&
                    UpperDistance(first.End, backwards ? second.Start : second.End) <= distance))
                return false;
            if (IsLine(a.Curve) && IsLine(b.Curve))
                return (first.End - first.Start).Length().Low > 0 && (second.End - second.Start).Length().Low > 0;
            if (CurveProximity.TryBoundLineGap(a.Curve, a.Interval, b.Curve, b.Interval, backwards, cancellationToken, out var gap) &&
                gap <= distance)
                return true;
            return CurveProximity.TryProveWithinDistance(a.Curve, a.Interval, b.Curve, b.Interval, distance,
                    cancellationToken: cancellationToken) &&
                CurveProximity.TryProveWithinDistance(b.Curve, b.Interval, a.Curve, a.Interval, distance,
                    cancellationToken: cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct SampledEdgeMatch(Point3d Midpoint, Point3d Foot);

    private static bool HaveSameSampledShape(ProtoEdgeCurve first, ProtoEdgeCurve second, double tolerance) =>
        HaveSameSampledShape(first, second, tolerance, out _);

    private static bool HaveSameSampledShape(ProtoEdgeCurve first, ProtoEdgeCurve second, double tolerance, out SampledEdgeMatch? match)
    {
        match = null;
        if (ReferenceEquals(first.Curve, second.Curve))
            return first.Interval == second.Interval;
        try
        {
            var point = first.Curve.Evaluate(first.Interval.Evaluate(.5));
            var options = new CurvePointDropOptions(CurvePointQuery.Intersect, tolerance, second.Interval.Evaluate(.5));
            if (second.Curve.DropPoint(point, options, second.Interval).Solution is not { } drop || !(drop.Distance < tolerance))
                return false;
            match = new(point, drop.Point);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HaveSameSources(ProtoEdgeCurve first, ProtoEdgeCurve second) =>
        first.Definition?.Sources is { } a && second.Definition?.Sources is { } b && a.IsSameAs(b);

    private static DefinitionDiscard CompareDefinitions(ProtoEdgeCurve first, ProtoEdgeCurve second, double edgeTolerance)
    {
        if (first.Definition?.Sources is not { } a || second.Definition?.Sources is not { } b)
            return DefinitionDiscard.None;
        if (a.IsSameAs(b))
            return DefinitionDiscard.Second;
        if (!AreRelated(a.First, b.First) || !AreRelated(a.Second, b.Second))
            return DefinitionDiscard.None;

        var firstDimension = ReadDimension(a.First);
        var otherFirstDimension = ReadDimension(b.First);
        var secondDimension = ReadDimension(a.Second);
        var otherSecondDimension = ReadDimension(b.Second);
        if (firstDimension == otherFirstDimension && secondDimension == otherSecondDimension)
            return DefinitionDiscard.None;
        var tolerance = (first.Definition?.Tolerance ?? edgeTolerance) + (second.Definition?.Tolerance ?? edgeTolerance);
        var exact = IsLine(first.Curve) && IsLine(second.Curve) && IsExactlyPlaced(a.First) && IsExactlyPlaced(a.Second) &&
            IsExactlyPlaced(b.First) && IsExactlyPlaced(b.Second);
        if (!(exact ? HaveCoincidentLineSegments(first, second, tolerance) : HaveSameSampledShape(first, second, 5 * tolerance)))
            return DefinitionDiscard.None;

        if (firstDimension <= otherFirstDimension && secondDimension <= otherSecondDimension)
            return DefinitionDiscard.Second;
        if (otherFirstDimension <= firstDimension && otherSecondDimension <= secondDimension)
            return DefinitionDiscard.First;
        return DefinitionDiscard.None;
    }

    private static bool HaveCoincidentLineSegments(ProtoEdgeCurve first, ProtoEdgeCurve second, double tolerance)
    {
        if (ReadCertifiedEnds(first) is not { } a || ReadCertifiedEnds(second) is not { } b ||
            !((a.End - a.Start).Length().Low > 0) || !((b.End - b.Start).Length().Low > 0))
            return false;
        return CurveProximity.ReadEnclosedChordDistance(a.Start, b.Start, b.End) < tolerance &&
            CurveProximity.ReadEnclosedChordDistance(a.End, b.Start, b.End) < tolerance &&
            CurveProximity.ReadEnclosedChordDistance(b.Start, a.Start, a.End) < tolerance &&
            CurveProximity.ReadEnclosedChordDistance(b.End, a.Start, a.End) < tolerance;
    }

    private static (RoundedVector3d Start, RoundedVector3d End)? ReadCertifiedEnds(ProtoEdgeCurve curve) =>
        CertifiedCurveSegments.TryGetPoint(curve.Curve, curve.Interval.Min, SplineKnotSide.Right, out var start) &&
        CertifiedCurveSegments.TryGetPoint(curve.Curve, curve.Interval.Max, SplineKnotSide.Left, out var end)
            ? (start, end) : null;

    private static bool IsExactlyPlaced(ProtoBoundaryContact contact)
    {
        if (contact.Witness.Vertex.HasValue)
            return true;
        if (contact.Witness.Edge is { } edge)
            return IsLine(contact.Body.GetEdge(edge).Curve);
        if (!contact.IsOnFace || contact.Witness.Face is not { } id)
            return false;
        var face = contact.Body.GetFace(id);
        return face.Plane is not null || SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0) is not null;
    }

    private static bool IsLine(ICurve3d curve) => curve is Line3d or LineSegment3d;

    private static int ReadDimension(ProtoBoundaryContact contact) =>
        contact.Witness.Vertex.HasValue ? 0 : contact.Witness.Edge.HasValue ? 1 : 2;

    private static bool AreRelated(ProtoBoundaryContact first, ProtoBoundaryContact second)
    {
        if (first.HasSameEntity(second))
            return true;
        if (!ReferenceEquals(first.Body, second.Body))
            return false;
        if (ReadDimension(first) > ReadDimension(second))
            (first, second) = (second, first);
        var body = first.Body;
        if (first.Witness.Vertex is { } vertex)
        {
            if (second.Witness.Vertex.HasValue)
                return false;
            if (second.Witness.Edge is { } edge)
                return IsEnd(body.GetEdge(edge), vertex);
            if (second.Witness.Face is not { } face)
                return false;
            foreach (var loopId in body.GetFace(face).Loops)
            {
                var loop = body.GetLoop(loopId);
                if (loop.Vertex == vertex)
                    return true;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.SingularVertex == vertex || trim.Edge is { } boundary && IsEnd(body.GetEdge(boundary), vertex))
                        return true;
                }
            }
            return false;
        }
        if (first.Witness.Edge is not { } source || !second.IsOnFace || second.Witness.Face is not { } target)
            return false;
        foreach (var use in body.GetRadialEdgeUses(source))
            if (use.Face == target)
                return true;
        return false;

        static bool IsEnd(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;
    }

    private enum DefinitionDiscard { None, First, Second }
}
