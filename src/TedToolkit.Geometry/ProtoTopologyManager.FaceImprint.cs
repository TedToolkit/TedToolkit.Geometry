// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the two-sided edge definition imprint in topology/proto_topology/p2.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed record ProtoFaceSectionImprint(Brep Body, IReadOnlyDictionary<(ProtoEdgeId Edge, bool IsSecond), BrepEdgeId> Edges,
    IReadOnlyDictionary<ProtoVertexContactId, BrepVertexId> Vertices,
    IReadOnlyDictionary<BrepFaceId, ImmutableArray<BrepFaceId>> FaceDescendants, BrepImprintEdits? Edits = null)
{
    internal IReadOnlyDictionary<(ProtoEdgeId Edge, bool IsSecond), ProtoOmittedSection>? OmittedSections { get; init; }
}

internal readonly record struct ProtoOmittedSection(BrepVertexId Vertex, double CaptureTolerance);

internal readonly record struct SectionVertexPair(BrepVertexId? First, BrepVertexId? Second)
{
    internal BrepVertexId? OnSide(bool isSecond) => isSecond ? Second : First;
}

internal sealed record BrepImprintEdits(List<BrepProvenanceEdit> Faces, List<BrepProvenanceEdit> Edges)
{
    internal int GetFaceSource(int index) => GetSource(Faces, index);
    internal int GetEdgeSource(int index) => GetSource(Edges, index);

    internal static void RecordEdgeSplits(List<BrepProvenanceEdit> edits, BrepEdgeId parent,
        IReadOnlyList<BrepEdgeId> pieces)
    {
        var source = parent;
        for (var i = 1; i < pieces.Count; i++)
        {
            var piece = pieces[i];
            // The Boolean curve and topology split rules share the edge attribute key.
            var split = new BrepProvenanceEdit(BrepProvenanceEditKind.Split, source.Index, piece.Index);
            edits.Add(split);
            edits.Add(split);
            // Increasing cuts split the previous child containing the remaining interval.
            source = piece;
        }
    }

    private static int GetSource(List<BrepProvenanceEdit> splits, int index)
    {
        for (var i = splits.Count - 1; i >= 0; i--)
            if (splits[i].Target == index)
                index = splits[i].Source;
        return index;
    }
}

internal sealed partial class ProtoTopologyManager
{
    private (Brep Box, TangentBoxEndpointAuthority Geometry)? _positiveTangentImprint;

    internal ProtoFaceSectionImprint ImprintFaceSections(Brep source, ReadOnlySpan<ProtoEdgeId> sections,
        CancellationToken cancellationToken = default, bool trackProvenance = false) =>
        ImprintFaceSections(source, sections, new SectionImprintPreparation(this, cancellationToken),
            cancellationToken, trackProvenance);

    internal (ProtoFaceSectionImprint First, ProtoFaceSectionImprint Second) ImprintFaceSections(Brep first, Brep second,
        ReadOnlySpan<ProtoEdgeId> sections, CancellationToken cancellationToken = default, bool trackProvenance = false,
        bool resolveLinearDefinitions = false)
    {
        var preparation = new SectionImprintPreparation(this, cancellationToken, resolveLinearDefinitions);
        preparation.Materialize(first, required: true);
        preparation.Materialize(second, required: true);
        return (ImprintFaceSections(first, sections, preparation, cancellationToken, trackProvenance),
            ImprintFaceSections(second, sections, preparation, cancellationToken, trackProvenance));
    }

    private ProtoFaceSectionImprint ImprintFaceSections(Brep source, ReadOnlySpan<ProtoEdgeId> sections,
        SectionImprintPreparation preparation, CancellationToken cancellationToken, bool trackProvenance)
    {
        var boundary = preparation.Materialize(source, required: true)!;
        var body = boundary.Body;
        var edits = trackProvenance ? new BrepImprintEdits([], []) : null;
        if (edits is not null)
        {
            if (_lineVertexSplitOrigins?.TryGetValue(source, out var preclassified) == true)
                AppendEdgeSplits(preclassified, edits);
            AppendEdgeSplits(boundary.EdgePieces, edits);
        }
        var used = new Dictionary<(ProtoEdgeId Edge, bool IsSecond), BrepEdgeId>();
        Dictionary<(ProtoEdgeId Edge, bool IsSecond), ProtoOmittedSection>? omitted = null;
        var descendants = new Dictionary<BrepFaceId, List<BrepFaceId>>();
        var visited = new HashSet<ProtoEdgeId>();
        foreach (var id in sections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!visited.Add(id))
                continue;
            var section = GetEdge(id);
            var geometry = section.PrimaryCurve;
            if (geometry.Definition is not { Sources: { } links } definition)
                throw new InvalidOperationException("A section requires classified source contacts.");
            if (!ReferenceEquals(source, links.First.Body) && !ReferenceEquals(source, links.Second.Body))
                continue;
            if (geometry.IsReversed || geometry.Interval != section.Interval ||
                !ReferenceEquals(geometry.Curve, section.Curve))
                throw new NotSupportedException("Additional or independently parameterized section definitions require endpoint remapping.");
            if (!section.OtherCurves.IsEmpty)
            {
                if (ReadCollapsedDefinitions(section, links, preparation, cancellationToken) is { } collapsed)
                {
                    if (ReferenceEquals(source, links.First.Body))
                        (omitted ??= new()).Add((id, false), collapsed.First);
                    if (ReferenceEquals(source, links.Second.Body))
                        (omitted ??= new()).Add((id, true), collapsed.Second);
                    continue;
                }
                if (preparation.ReadAlias(id, section) is not { } aliases)
                    throw new NotSupportedException("Additional or independently parameterized section definitions require endpoint remapping.");
                if (ReferenceEquals(source, links.First.Body))
                    UseAlias(id, aliases.First, isSecond: false);
                if (ReferenceEquals(source, links.Second.Body))
                    UseAlias(id, aliases.Second, isSecond: true);
                continue;
            }
            var originalCurve = section.Curve;
            var prepared = preparation.ReadSection(id, section, links);
            // resolve_proto_edge removes a sub-tolerance loop before imprinting.
            if (preparation.ResolveLinearDefinitions && IsLine(originalCurve) && section.Start == section.End &&
                prepared.Start is { First: not null, Second: not null } && prepared.Start == prepared.End &&
                originalCurve.ApproximateLength(5, section.Interval) < 2 * section.Tolerance)
                continue;
            section = prepared.Edge;
            definition = section.Definition!.Value;
            ICurve3d? label = section.Curve is BSplineCurve spline ? definition.Conic?.ReadLabel(spline) : null;
            if (label is Circle3d circle && ReadActiveCylinderCapSection(section, links, definition, circle, cancellationToken) is { } active)
                prepared = prepared with { Edge = section with { Curve = active, PrimaryGeometry = null } };
            if (originalCurve is Line3d or LineSegment3d && section.Curve is BSplineCurve)
                label = new LineSegment3d(section.Curve.Evaluate(section.Interval.Min),
                    section.Curve.Evaluate(section.Interval.Max, SplineKnotSide.Left));
            Apply(id, prepared, links.First, definition.FirstTrim, definition.Tolerance, label, isSecond: false);
            Apply(id, prepared, links.Second, definition.SecondTrim, definition.Tolerance, label, isSecond: true);
        }
        return new(body, used, boundary.Vertices, descendants.ToDictionary(pair => pair.Key, pair => pair.Value.ToImmutableArray()), edits)
        {
            OmittedSections = omitted,
        };

        void UseAlias(ProtoEdgeId id, SectionAliasSide alias, bool isSecond)
        {
            if ((uint)alias.Edge.Index >= body.Edges.Length || body.GetEdge(alias.Edge) != boundary.Body.GetEdge(alias.Edge) ||
                !IsIncident(alias.Face) || alias.EdgeFace is { } edgeFace && !IsIncident(edgeFace))
                throw new NotSupportedException("The existing edge for a section definition no longer belongs to its incident face.");
            used.Add((id, isSecond), alias.Edge);

            bool IsIncident(BrepFaceId face)
            {
                descendants.TryGetValue(face, out var faces);
                foreach (var use in body.GetRadialEdgeUses(alias.Edge))
                    if (use.Face == face || faces?.Contains(use.Face) == true)
                        return true;
                return false;
            }
        }

        static void AppendEdgeSplits(IReadOnlyDictionary<BrepEdgeId, BrepEdgeId[]> children, BrepImprintEdits edits)
        {
            foreach (var (parent, pieces) in children.OrderBy(entry => entry.Key.Index))
                BrepImprintEdits.RecordEdgeSplits(edits.Edges, parent, pieces);
        }

        void Apply(ProtoEdgeId id, PreparedSection prepared, ProtoBoundaryContact contact, ICurve2d? trim, double tolerance,
            ICurve3d? label, bool isSecond)
        {
            if (!ReferenceEquals(source, contact.Body))
                return;
            if (prepared.Start.OnSide(isSecond) is not { } start || prepared.End.OnSide(isSecond) is not { } end)
                throw new NotSupportedException("Section endpoints need incident materialized vertices on this body.");
            var section = prepared.Edge;

            if (contact.Witness.Edge is { } original && contact.Witness.EdgeParameter is { } parameter)
            {
                var pieces = boundary.EdgePieces.TryGetValue(original, out var children) ? children : [original];
                foreach (var piece in pieces)
                {
                    var candidate = body.GetEdge(piece);
                    if (candidate.Interval.Contains(parameter) &&
                        (candidate.StartVertex == start && candidate.EndVertex == end || candidate.StartVertex == end && candidate.EndVertex == start))
                    {
                        used.Add((id, isSecond), piece);
                        return;
                    }
                }
                // This side can already have one vertex in the zone of both ends of a short section.
                if (start == end)
                {
                    var vertex = body.GetVertex(start);
                    // A related vertex and its declared line drop own the same contact.
                    // Their combined search zone is only used to certify an omitted section.
                    var zone = _lineVertexPairZones?.GetValueOrDefault((source, start)) ?? 0;
                    var limit = Math.Max(vertex.Tolerance, zone);
                    if (SectionFitsVertex(section.Guide, vertex with { Tolerance = limit }, cancellationToken))
                    {
                        if (zone > 0)
                            (omitted ??= new()).Add((id, isSecond), new(start, limit));
                        return;
                    }
                }
                throw new InvalidOperationException($"No part of edge {original.Index} connects section {id.Index}'s vertices {start.Index} and {end.Index}.");
            }

            if (contact.Witness.Face is not { } face || trim is not ICurve3d planar || !contact.IsOnFace)
                throw new InvalidOperationException("A face section requires a face source and an authored UV trim.");
            // The native face-edge proof walks the face boundary before making a new cut.
            // Its analytic branch can retain an existing straight edge even when the UV midpoint is interior.
            if (preparation.ResolveLinearDefinitions && IsLine(section.Curve) && start != end &&
                body.GetFace(face).Plane is not null)
            {
                foreach (var edge in body.GetFaceEdgeIds(face))
                {
                    var boundaryEdge = body.GetEdge(edge);
                    var backwards = boundaryEdge.StartVertex == end && boundaryEdge.EndVertex == start;
                    if (!IsLine(boundaryEdge.Curve) ||
                        !backwards && (boundaryEdge.StartVertex != start || boundaryEdge.EndVertex != end) ||
                        body.GetRadialEdgeUses(edge).ToArray().Count(use => use.Face == face) > 1)
                        continue;
                    var limit = Math.Max(body.GetFace(face).Tolerance, tolerance) + Math.Min(body.Tolerance, boundaryEdge.Tolerance);
                    if (!HaveCertifiedSameRun(section.Guide, new(boundaryEdge.Curve, boundaryEdge.Interval), backwards,
                            limit, cancellationToken))
                        continue;
                    used.Add((id, isSecond), edge);
                    return;
                }
            }
            var incomingRim = KeepDistinctBooleanRims && section.Definition?.Sources is { } sources
                ? ReadBooleanCapRim(section.Guide, isSecond ? sources.First : sources.Second) : null;
            if (!descendants.TryGetValue(face, out var faces))
                descendants.Add(face, faces = [face]);
            var uv = trim.Evaluate(section.Interval.Midpoint);
            var sites = faces.Select(candidate => (Face: candidate, Uv: body.ClassifyFaceUv(candidate, uv, tolerance))).ToArray();
            var interiors = sites.Where(site => site.Uv.Location == BrepFacePointLocation.Interior).ToArray();
            if (interiors.Length == 0 && start != end)
            {
                // A crossing can be discovered again from the face on the other side of an existing edge.
                var matches = sites.Where(site => site.Uv.Edge.HasValue).Select(site => site.Uv.Edge!.Value)
                    .Distinct().Where(ProvesSameEdge).ToArray();
                if (matches.Length == 1)
                {
                    used.Add((id, isSecond), matches[0]);
                    return;
                }
                interiors = sites.Where(site => body.ClassifyFaceUv(site.Face, uv, tolerance: 0).Location ==
                    BrepFacePointLocation.Interior).ToArray();
            }
            if (interiors.Length != 1)
                throw new InvalidOperationException($"Section {id.Index} does not enter a unique descendant of face {face.Index}.");
            var selected = interiors[0].Face;
            var tangentEndpointAuthority = _positiveTangentImprint is { } tangent && ReferenceEquals(source, tangent.Box)
                ? (TangentBoxEndpointAuthority?)tangent.Geometry : null;
            var heldTangentBaseRim = section.Definition?.HeldTangentBaseRim;
            if (heldTangentBaseRim is { } held &&
                (!ReferenceEquals(source, held.RimContact.Body) || face != held.RimContact.Witness.Face))
                heldTangentBaseRim = null;
            var inserted = body.InsertFaceSection(selected, new(section.Curve, section.Interval, start, end)
                { Tolerance = tolerance, CurveLabel = label },
                planar, tolerance, cancellationToken, fitSectionEndpoints: true, mergeEndpointRoundoff: CanMergeEndpointRoundoff(),
                tangentEndpointAuthority: tangentEndpointAuthority, heldTangentBaseRim: heldTangentBaseRim);
            if (inserted.NewFace is { } newFace)
            {
                faces.Add(newFace);
                edits?.Faces.Add(new(BrepProvenanceEditKind.Split, selected.Index, newFace.Index));
            }
            used.Add((id, isSecond), inserted.Edge);
            body = inserted.Body;

            bool CanMergeEndpointRoundoff()
            {
                try
                {
                    if (incomingRim is { } rim && IsCylinderCapRim(rim, tolerance, cancellationToken))
                    {
                        var support = source.GetFace(face);
                        if ((support.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(support.Surface, relativeTolerance: 0) ??
                                source.TryReadBooleanCylinderCapPlane(face, tolerance, cancellationToken)) is not null)
                            return true;
                    }
                    // An opposite edge has a witness before its curve type is certified.
                    return IsCoplanarEdgeEndingOnRim();
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
                {
                    return false;
                }
            }

            bool IsCoplanarEdgeEndingOnRim()
            {
                if (!KeepDistinctBooleanRims || !_edgeFaces.TryGetValue(id, out var related) ||
                    section.Definition?.Sources is not { } operands)
                    return false;
                var support = source.GetFace(face);
                if ((support.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(support.Surface, relativeTolerance: 0) ??
                    source.TryReadBooleanCylinderCapPlane(face, tolerance, cancellationToken)) is null)
                    return false;
                var straightSpline = section.Curve is BSplineCurve { Degree: 1, ControlPoints.Length: 2 } guide &&
                    (guide.Weights.IsEmpty || guide.Weights[0] > 0 && guide.Weights[1] > 0);
                if (!IsLine(section.Curve) && !straightSpline)
                    return false;
                var opposite = isSecond ? operands.First : operands.Second;
                if (opposite.Witness.Edge is not { } toolEdge ||
                    !related.Any(pair => GetCoincidentFace(pair, first: !isSecond) == (source, face) &&
                        opposite.Body.GetRadialEdgeUses(toolEdge).ToArray().Any(use =>
                            GetCoincidentFace(pair, first: isSecond) == (opposite.Body, use.Face))))
                    return false;

                // Native imprint_edge_definition_inner uses the materialized endpoint on the rim.
                // The UV partition can report it twice. The insertion still proves the tiny span
                // fits that same vertex and checks the rest of the authored section.
                foreach (var rim in source.GetFaceEdgeIds(face))
                {
                    if (!boundary.EdgePieces.TryGetValue(rim, out var pieces) || !pieces.Any(piece =>
                    {
                        var edge = boundary.Body.GetEdge(piece);
                        return edge.StartVertex == start || edge.EndVertex == start ||
                            edge.StartVertex == end || edge.EndVertex == end;
                    }))
                        continue;
                    var original = source.GetEdge(rim);
                    var uses = source.GetRadialEdgeUses(rim);
                    if (original.CurveLabel is not Circle3d circle || original.StartVertex is null ||
                        original.StartVertex != original.EndVertex || uses is not [var a, var b] ||
                        a.Face == b.Face || a.Face != face && b.Face != face ||
                        source.GetFace(a.Face == face ? b.Face : a.Face).SurfaceLabel is not CylinderFaceLabel wall ||
                        Math.Abs(wall.Radius - circle.Radius) > tolerance ||
                        circle.Center.OffsetFrom(wall.Frame.Origin).Cross(wall.Frame.ZAxis).Length > tolerance ||
                        circle.Frame.ZAxis.Cross(wall.Frame.ZAxis).Length * circle.Radius > tolerance)
                        continue;
                    var spatial = BrepCurveGeometry.ToBoundedSpline(original, 0);
                    if (ConicSectionForm.FromSpline(circle, spatial) is { Angles.Length: >= Math.Tau - 1e-9 })
                        return true;
                }
                return false;
            }

            bool ProvesSectionLiftReuse(BrepEdgeId edge, BrepEdge candidate, bool reversed)
            {
                if (section.Curve is not BSplineCurve guide || candidate.Curve is not CurveOnSurface carrier ||
                    used.Count(pair => pair.Key.IsSecond == isSecond && pair.Value == edge) != 1)
                    return false;
                try
                {
                    var target = body.GetFace(face);
                    var limit = GetSectionLiftReuseLimit(tolerance, target.Tolerance, body.Tolerance, candidate.Tolerance);
                    return IsUniqueSectionLiftEdge(body, faces, edge, start, end) &&
                        CanReuseSectionLift(guide, section.Interval, planar, target.Surface, carrier, candidate.Interval,
                            reversed, (body.GetVertex(start), body.GetVertex(end)), tolerance, limit, cancellationToken);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
                {
                    return false;
                }
            }

            bool ProvesSameEdge(BrepEdgeId edge)
            {
                var candidate = body.GetEdge(edge);
                var reversed = candidate.StartVertex == end && candidate.EndVertex == start;
                if (!reversed && !(candidate.StartVertex == start && candidate.EndVertex == end))
                    return false;
                var limit = Math.Max(tolerance, body.Tolerance) + candidate.Tolerance;
                var guide = new ProtoEdgeCurve(candidate.Curve, candidate.Interval);
                if (!HaveCertifiedSameRun(section.Guide, guide, reversed, limit, cancellationToken) &&
                    !ProvesSectionLiftReuse(edge, candidate, reversed))
                    return false;

                if (incomingRim is not { } incoming)
                    return true;

                // A split rim keeps the original cap and cylinder as its support evidence.
                foreach (var rim in source.GetFaceEdgeIds(face))
                    if (boundary.EdgePieces.TryGetValue(rim, out var children) ? children.Contains(edge) : rim == edge)
                        return !ProvesDistinctBooleanRimRuns(incoming, new(guide, source, rim, face), cancellationToken);
                return true;
            }
        }
    }

    private static BSplineCurve? ReadActiveCylinderCapSection(ProtoEdge section, ProtoEdgeSources sources,
        ProtoEdgeDefinitionInfo definition, Circle3d circle, CancellationToken token)
    {
        if (section.Curve is not BSplineCurve curve || section.Start == section.End ||
            sources.First.Witness.Face is not { } firstId || sources.Second.Witness.Face is not { } secondId ||
            !sources.First.IsOnFace || !sources.Second.IsOnFace ||
            definition.FirstTrim is not ICurve3d firstTrim || definition.SecondTrim is not ICurve3d secondTrim)
            return null;
        var range = section.Interval;
        var head = ((RoundedInterval)range.Min).TightSubtract(curve.DomainStart);
        var tail = ((RoundedInterval)curve.DomainEnd).TightSubtract(range.Max);
        // Some conic intersections retain a numerical continuation past their actual endpoint.
        // The imprint only owns the active curve, with its original parameter clock and both lifts.
        var terminalBudget = 8e-12 * (1 + range.MaximumMagnitude);
        if (!(range.Length > 0 && head.Low >= 0 && tail.Low >= 0 &&
              Math.Max(head.High, tail.High) > 0 && Math.Max(head.High, tail.High) <= terminalBudget))
            return null;

        var first = sources.First.Body.GetFace(firstId);
        var second = sources.Second.Body.GetFace(secondId);
        if (!IsPlaneAndCylinder(first, second) && !IsPlaneAndCylinder(second, first))
            return null;
        try
        {
            token.ThrowIfCancellationRequested();
            var clipped = curve.Extract(range);
            if (definition.Conic?.ReadLabel(clipped) is not Circle3d ||
                !clipped.TryBoundLiftGap(firstTrim, first.Surface, out var firstGap, range, sufficientBound: definition.Tolerance,
                    cancellationToken: token) || firstGap > definition.Tolerance ||
                !clipped.TryBoundLiftGap(secondTrim, second.Surface, out var secondGap, range, sufficientBound: definition.Tolerance,
                    cancellationToken: token) || secondGap > definition.Tolerance)
                return null;
            return clipped;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }

        bool IsPlaneAndCylinder(BrepFace planar, BrepFace wall) => planar.Plane is { } plane &&
            wall is { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralSweep: null, ProceduralBlend: null } &&
            Math.Abs(cylinder.Radius - circle.Radius) <= CertifiedGeometry.Gamma(256) * cylinder.Radius &&
            plane.Normal.Cross(cylinder.Frame.ZAxis).Length <= CertifiedGeometry.Gamma(64) &&
            circle.Frame.ZAxis.Cross(cylinder.Frame.ZAxis).Length <= CertifiedGeometry.Gamma(64);
    }

    private readonly record struct PreparedSection(ProtoEdge Edge, SectionVertexPair Start, SectionVertexPair End);

    private sealed class SectionImprintPreparation(ProtoTopologyManager owner, CancellationToken cancellationToken,
        bool resolveLinearDefinitions = false)
    {
        private readonly Dictionary<Brep, ProtoVertexImprint?> _bodies = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<ProtoEdgeId, PreparedSection> _sections = [];
        private Dictionary<ProtoEdgeId, SectionAliasEdges?>? _aliases;
        internal bool ResolveLinearDefinitions => resolveLinearDefinitions;

        internal ProtoVertexImprint? Materialize(Brep body, bool required = false)
        {
            if (_bodies.TryGetValue(body, out var prepared) && (!required || prepared is not null))
                return prepared;
            try
            {
                prepared = owner.ImprintBoundaryAndFaceVertices(body, cancellationToken, ResolveLinearDefinitions);
            }
            catch (Exception error) when (!required && error is NotSupportedException or ArithmeticException or InvalidOperationException)
            {
                // A one-sided imprint can still insert its sections when the tool side cannot supply new vertices.
                prepared = null;
            }
            _bodies[body] = prepared;
            return prepared;
        }

        internal PreparedSection ReadSection(ProtoEdgeId id, ProtoEdge section, ProtoEdgeSources sources)
        {
            if (_sections.TryGetValue(id, out var prepared))
                return prepared;
            prepared = owner.PrepareSection(section, sources, this, cancellationToken);
            _sections.Add(id, prepared);
            return prepared;
        }

        internal SectionAliasEdges? ReadAlias(ProtoEdgeId id, ProtoEdge section)
        {
            var aliases = _aliases ??= [];
            if (aliases.TryGetValue(id, out var prepared))
                return prepared;
            try
            {
                prepared = owner.ReadSectionAlias(section, this, cancellationToken);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                prepared = null;
            }
            aliases.Add(id, prepared);
            return prepared;
        }
    }

    private (ProtoOmittedSection First, ProtoOmittedSection Second)? ReadCollapsedDefinitions(ProtoEdge section,
        ProtoEdgeSources sources, SectionImprintPreparation preparation, CancellationToken cancellationToken)
    {
        if (section.Start is not { } owner || section.End != owner ||
            section.StartDefinition is not int contact || section.EndDefinition != contact ||
            ReferenceEquals(sources.First.Body, sources.Second.Body) ||
            preparation.Materialize(sources.First.Body) is not { } first ||
            preparation.Materialize(sources.Second.Body) is not { } second ||
            !first.Vertices.TryGetValue(new(owner, contact, false), out var from) ||
            !second.Vertices.TryGetValue(new(owner, contact, true), out var to))
            return null;

        var anchor = first.Body.GetVertex(from).Point;
        if (anchor != second.Body.GetVertex(to).Point)
            return null;
        var placement = GetDefinitions(owner)[contact];
        var anchorGap = UpperDistance(new(placement.Position), new(anchor));
        var contactReach = ((RoundedInterval)placement.Tolerance).TightSubtract(anchorGap).Low;
        // The selected contact must cover the whole section even if its materialized point moved.
        // Use the terminal fit's numerical-zero rule independently of the model tolerances.
        var limit = Math.Min(contactReach, Math.Min(section.Tolerance / 1024, 1e-12 * (1 + anchor.MaximumMagnitude)));
        if (!(limit > 0 && double.IsFinite(limit)) || !Fits(section.PrimaryCurve))
            return null;
        foreach (var definition in section.OtherCurves.Span)
            if (!Fits(definition))
                return null;

        return (new(from, limit), new(to, limit));

        bool Fits(ProtoEdgeCurve geometry)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (geometry.Definition is not { Sources: { } links } definition ||
                !ReferenceEquals(links.First.Body, sources.First.Body) || !ReferenceEquals(links.Second.Body, sources.Second.Body))
                return false;
            var proofRadius = Math.Min(limit, definition.Tolerance / 1024);
            if (!(proofRadius > 0 && double.IsFinite(proofRadius)))
                return false;
            var vertex = new BrepVertex(anchor) { Tolerance = proofRadius };
            return SectionFitsVertex(geometry, vertex, cancellationToken) &&
                FitsSide(links.First, definition.FirstTrim, first, from, false) &&
                FitsSide(links.Second, definition.SecondTrim, second, to, true);

            bool FitsSide(ProtoBoundaryContact source, ICurve2d? trim, ProtoVertexImprint imprint, BrepVertexId expected, bool other)
            {
                if (source.Witness is not { Edge: { } edge, Face: { } face, EdgeParameter: not null } ||
                    !source.Body.GetFaceEdgeIds(face).Contains(edge) ||
                    !(UpperDistance(new(anchor), new(source.Witness.Point)) <= proofRadius) ||
                    SelectSectionVertex(owner, geometry, !geometry.IsReversed, source, other, imprint) != expected ||
                    SelectSectionVertex(owner, geometry, geometry.IsReversed, source, other, imprint) != expected ||
                    trim is not ICurve3d planar || !ClearanceSearch.TryGetCurveBounds(planar, geometry.Interval, out var uv))
                    return false;
                var support = source.Body.GetFace(face).Surface;
                var domain = support.ActiveSurfaceBounds;
                var slack = FaceUvRegion.ReadResolution(domain);
                return domain.Contains(new(uv.Min.X, uv.Min.Y), slack) && domain.Contains(new(uv.Max.X, uv.Max.Y), slack) &&
                    LiftFitsVertex(support, domain, uv, vertex);
            }
        }
    }

    private static bool SectionFitsVertex(ProtoEdgeCurve section, BrepVertex vertex, CancellationToken cancellationToken)
    {
        if (section.Curve is not CurveOnSurface lifted)
            return AllPiecesInside([section], new(vertex.Point, vertex.Tolerance), null, null, cancellationToken);
        return !lifted.UsesStoredUv && !lifted.ContinuesEndSpans &&
            lifted.ParameterCurve.TryGetCertifiedPieceBounds(section.Interval, out var uv) &&
            LiftFitsVertex(lifted.Surface, lifted.SurfaceDomain, uv, vertex);
    }

    private static bool LiftFitsVertex(BSplineSurface surface, Bounds2d domain, Bounds3d uv, BrepVertex vertex)
    {
        var support = surface.ActiveSurfaceBounds;
        var u = Pad(domain.U.Clamp(uv.Min.X), domain.U.Clamp(uv.Max.X), support.U);
        var v = Pad(domain.V.Clamp(uv.Min.Y), domain.V.Clamp(uv.Max.Y), support.V);
        if (!surface.TryGetCertifiedPieceBounds(new(u, v), out var bounds))
            return false;
        var varyingPoint = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X), new(bounds.Min.Y, bounds.Max.Y),
            new(bounds.Min.Z, bounds.Max.Z));
        return UpperDistance(new(vertex.Point), varyingPoint) <= vertex.Tolerance;

        static ParameterInterval Pad(double minimum, double maximum, ParameterInterval domain) =>
            new(domain.Clamp(Math.BitDecrement(minimum)), domain.Clamp(Math.BitIncrement(maximum)));
    }
}
