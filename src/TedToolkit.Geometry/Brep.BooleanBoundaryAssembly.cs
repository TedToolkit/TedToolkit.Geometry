// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the manifold result face assembly in boolean/merge/p4.rs to immutable snapshots.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct BooleanEdgeMate(BrepEdgeId First, BrepEdgeId Second, bool Reversed, double Gap = 0,
        bool HasIndependentParameterization = false, ICurve3d? SecondTrim = null, double EndpointTolerance = 0,
        BSplineCurve? SpatialGuide = null, double RoundedSlabVertexReach = 0)
    {
        internal bool UsesPositiveTangentStation { get; init; }
    }

    private static Brep AssembleBooleanBoundary(BooleanFaceClassification classified, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken, ShellLineage? lineage = null, BrepBooleanTrace? provenance = null)
    {
        var selected = classified.SelectBoundary(operation);
        var first = classified.First.Body;
        var second = classified.Second.Body;
        if (operation == BrepBooleanOperation.Union && classified.CommonEdgeOrder is { } ordered &&
            selected.First.Length == first._faces.Length && selected.Second.Length == second._faces.Length &&
            first.HasSingleBooleanSolidShell() && second.HasSingleBooleanSolidShell())
        {
            var pairedEdges = ordered.CommonEdges.ToHashSet();
            if (FindBooleanPerimeterMates(first, second, ordered.CommonEdges.Select(pair => pair.First).ToArray(),
                    ordered.CommonEdges.Select(pair => pair.Second).ToArray(), tolerance, cancellationToken,
                    certifyCurves: true, imprintedPairs: pairedEdges) is { } merged &&
                merged.TrueForAll(mate => pairedEdges.Contains((mate.First, mate.Second))))
                return AssembleBooleanBoundary(first, second, selected.First.AsSpan(), selected.Second.AsSpan(),
                    merged, tolerance, cancellationToken, matchSplineTrimIntervals: true, lineage: lineage,
                    provenance: provenance, guardUnionMaterial: true, commonEdgeMerge: (classified.First.Imprint, ordered));
        }
        if (classified.HasCoincidentFaces)
        {
            var firstPerimeter = OpenEdges(CountSelectedEdges(first, selected.First.AsSpan()));
            var secondPerimeter = OpenEdges(CountSelectedEdges(second, selected.Second.AsSpan()));
            var paired = new HashSet<(BrepEdgeId First, BrepEdgeId Second)>();
            foreach (var (source, edge) in classified.First.Imprint.Edges)
                if (!source.IsSecond && classified.Second.Imprint.Edges.TryGetValue((source.Edge, true), out var counterpart))
                    paired.Add((edge, counterpart));
            var retained = (selected.First.Select(side => side.Face).ToHashSet(), selected.Second.Select(side => side.Face).ToHashSet());
            var tangentPerimeter = operation == BrepBooleanOperation.Union && lineage is null && provenance is null
                ? ReadPositiveTangentPerimeter(classified.PositiveTangentEndpoints, classified.First.Imprint,
                    classified.Second.Imprint, retained.Item1, retained.Item2) : null;
            List<BooleanEdgeMate>? Match(BrepEdgeId[] a, BrepEdgeId[] b) => FindBooleanPerimeterMates(first, second, a, b,
                tolerance, cancellationToken, certifyCurves: true, retainedFaces: retained, imprintedPairs: paired,
                tangentPerimeter: tangentPerimeter);
            var perimeterMates = Match(firstPerimeter, secondPerimeter);
            Dictionary<(bool Other, BrepEdgeId Edge), ProtoOmittedSection>? dropped = null;
            if (perimeterMates is null)
            {
                dropped = ReadOmittedPerimeterSections(classified, firstPerimeter, secondPerimeter, cancellationToken);
                if (dropped.Count == 0 || (perimeterMates = Match(firstPerimeter.Where(edge => !dropped.ContainsKey((false, edge))).ToArray(),
                    secondPerimeter.Where(edge => !dropped.ContainsKey((true, edge))).ToArray())) is null)
                    throw new InvalidOperationException("The retained Boolean perimeters have no certified correspondence.");
            }
            var trackSpurs = operation == BrepBooleanOperation.Union && classified.CanRemovePlanarSectionSpurs &&
                paired.Count != 0 && perimeterMates.Count != 0 && dropped is not { Count: > 0 };
            var trace = trackSpurs ? provenance ?? new BrepBooleanTrace() : provenance;
            var joined = AssembleBooleanBoundary(first, second, selected.First.AsSpan(), selected.Second.AsSpan(),
                perimeterMates, tolerance, cancellationToken, planarCuts: dropped is { Count: > 0 } ||
                    classified.HasOpposedPlanarStrip || classified.CommonEdgeOrder is not null ? [] : null,
                matchSplineTrimIntervals: true, provenance: trace,
                droppedSections: dropped, guardUnionMaterial: operation == BrepBooleanOperation.Union);
            if (perimeterMates.Count == 0 || dropped is { Count: > 0 })
                return FinishCorners(joined);

            var stages = trace is null ? null : new List<BrepCleanupProvenanceStage>();
            var cleaned = joined.RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: false, cancellationToken,
                provenance: stages, requireExactLineage: true,
                booleanCapPair: operation == BrepBooleanOperation.Union ? classified.CapCleanupPair : null);
            if (!ReferenceEquals(cleaned, joined) && (!cleaned.IsManifoldSolid || cleaned.CheckTopology(cancellationToken).Length != 0))
                return FinishCorners(joined);
            if (trackSpurs && trace?.Boundary is { } origins && origins.Edges.Length == joined._edges.Length && stages is not null)
            {
                var candidates = ReadBooleanPlanarSpurCandidates(paired, origins, stages, cancellationToken);
                cleaned = cleaned.RemoveBooleanPlanarPerimeterSpurs(candidates, stages, cancellationToken);
            }
            if (provenance is not null && stages is { Count: > 0 })
                provenance.RedundantCleanup = (joined, stages);
            return FinishCorners(cleaned);

            Brep FinishCorners(Brep result)
            {
                var usedStation = perimeterMates is { } mated && mated.Any(mate => mate.UsesPositiveTangentStation);
                if (usedStation && tangentPerimeter is { } held)
                    result = result.CoverTangentBoxEndpointZones(first, second, perimeterMates!, held.Endpoints, cancellationToken);
                var placed = result.PlaceBooleanFaceCorners(cancellationToken);
                if (classified.HasGrazingPair)
                    placed = placed.FitEndpointRoundoff(cancellationToken);
                var finished = operation == BrepBooleanOperation.Union ? placed.ComposeBooleanCylinderBridges(cancellationToken) : placed;
                if (operation == BrepBooleanOperation.Union && finished._faces.Any(f => f.ProceduralBlend is not null))
                    finished = BooleanBoundaryReturns.Repair(finished, cancellationToken);
                if (usedStation && !CertifiesPositiveTangentBoundary(finished, cancellationToken))
                {
                    if (tangentPerimeter?.Endpoints.CylinderFirst == false)
                        throw new BoxFirstTangentBoundaryException();
                    throw new InvalidOperationException("The proved tangent perimeter did not produce a valid outward solid.");
                }
                if (classified.HasOpposedPlanarStrip &&
                    (!finished.IsManifoldSolid || !finished.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid))
                    throw new InvalidOperationException("The opposed planar strip did not produce a valid solid.");
                return finished;
            }
        }

        var sections = new List<(BrepEdgeId First, BrepEdgeId Second, bool SharedGuide)>();
        var firstEdges = selected.First.SelectMany(side => first.GetFaceEdgeIds(side.Face)).ToHashSet();
        var secondEdges = selected.Second.SelectMany(side => second.GetFaceEdgeIds(side.Face)).ToHashSet();
        foreach (var (section, firstEdge) in classified.First.Imprint.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (section.IsSecond || !firstEdges.Contains(firstEdge) ||
                !classified.Second.Imprint.Edges.TryGetValue((section.Edge, true), out var secondEdge) || !secondEdges.Contains(secondEdge))
                continue;
            var a = first.GetEdge(firstEdge);
            var b = second.GetEdge(secondEdge);
            sections.Add((firstEdge, secondEdge, ReferenceEquals(a.Curve, b.Curve) && a.Interval == b.Interval));
        }
        var firstFaces = selected.First.Select(side => side.Face).ToHashSet();
        var secondFaces = selected.Second.Select(side => side.Face).ToHashSet();
        if (sections.Any(section => !section.SharedGuide))
        {
            // A contact coincident with an existing seam can keep that edge's own chart.
            // Detach the retrace before welding so the surviving seam keeps both of its UV uses.
            first = first.DetachSectionSlitsWithIndependentGuides(firstFaces, second, secondFaces, sections, cancellationToken);
            second = second.DetachSectionSlitsWithIndependentGuides(secondFaces, first, firstFaces,
                sections.Select(section => (section.Second, section.First, section.SharedGuide)), cancellationToken);
            firstEdges = selected.First.SelectMany(side => first.GetFaceEdgeIds(side.Face)).ToHashSet();
            secondEdges = selected.Second.SelectMany(side => second.GetFaceEdgeIds(side.Face)).ToHashSet();
        }
        var retainedSections = sections.Where(section => firstEdges.Contains(section.First) && secondEdges.Contains(section.Second)).ToArray();
        var mates = new List<BooleanEdgeMate>(retainedSections.Length);
        var hasIndependentGuides = retainedSections.Any(section => !section.SharedGuide);
        var firstUseCounts = hasIndependentGuides
            ? retainedSections.GroupBy(section => section.First).ToDictionary(group => group.Key, group => group.Count()) : [];
        var secondUseCounts = hasIndependentGuides
            ? retainedSections.GroupBy(section => section.Second).ToDictionary(group => group.Key, group => group.Count()) : [];
        foreach (var (a, b, shared) in retainedSections)
        {
            if (shared)
            {
                mates.Add(new(a, b, false));
                continue;
            }

            // An existing edge can carry the section on one operand in its original clock.
            // Only a unique same-section perimeter pair may use the full guide and trim proof.
            if (firstUseCounts[a] != 1 || secondUseCounts[b] != 1 ||
                !HasOneRetainedUse(first, a, firstFaces) || !HasOneRetainedUse(second, b, secondFaces) ||
                FindBooleanPerimeterMates(first, second, [a], [b], tolerance, cancellationToken, certifyCurves: true,
                    retainedFaces: (firstFaces, secondFaces), imprintedPairs: new HashSet<(BrepEdgeId, BrepEdgeId)> { (a, b) })
                    is not [var mate])
                throw new NotSupportedException("Matched Boolean edges must share an increasing guide and interval.");
            mates.Add(mate);
        }
        // Tracked imprints identify shortened source edges and distinguish new sections.
        var imprinted = classified.First.Imprint.Edges.Count != 0 || classified.Second.Imprint.Edges.Count != 0 ||
            classified.First.Imprint.Vertices.Count != 0 || classified.Second.Imprint.Vertices.Count != 0;
        if (imprinted)
        {
            if (lineage?.TrackTransverseImprints == true && classified.First.Imprint.Edits is not null &&
                classified.Second.Imprint.Edits is not null && ReferenceEquals(first, classified.First.Body) &&
                ReferenceEquals(second, classified.Second.Body))
                lineage.ReadTransverseImprints(classified.First.Imprint, classified.Second.Imprint);
            else
                lineage = null;
        }
        return AssembleBooleanBoundary(first, second, selected.First.AsSpan(), selected.Second.AsSpan(), mates, tolerance, cancellationToken,
            matchSplineTrimIntervals: true, lineage: lineage, provenance: provenance,
            guardUnionMaterial: operation == BrepBooleanOperation.Union,
            uncutDifference: operation == BrepBooleanOperation.Difference && !imprinted && mates.Count == 0)
            .PlaceBooleanFaceCorners(cancellationToken);
    }

    private static bool HasOneRetainedUse(Brep body, BrepEdgeId edge, HashSet<BrepFaceId> faces)
    {
        var count = 0;
        foreach (var use in body.GetRadialEdgeUses(edge))
        {
            if (faces.Contains(use.Face) && ++count > 1)
                return false;
        }
        return count == 1;
    }

    private static Brep AssembleBooleanBoundary(Brep first, Brep second, ReadOnlySpan<BrepFaceUse> firstSides,
        ReadOnlySpan<BrepFaceUse> secondSides, List<BooleanEdgeMate> mates, double tolerance, CancellationToken cancellationToken,
        IEnumerable<(bool Other, BrepEdgeId Edge)>? planarCuts = null, bool matchSplineTrimIntervals = false,
        bool mergeContinuousSplineBands = false, IReadOnlyList<PeriodicBandDeparture>? movedBands = null, ShellLineage? lineage = null,
        BrepBooleanTrace? provenance = null, IReadOnlyDictionary<(bool Other, BrepEdgeId Edge), ProtoOmittedSection>? droppedSections = null,
        bool guardUnionMaterial = false, bool uncutDifference = false,
        (ProtoFaceSectionImprint Primary, BooleanOrderedClassification Order)? commonEdgeMerge = null)
    {
        if (firstSides.IsEmpty && secondSides.IsEmpty)
        {
            if (guardUnionMaterial)
                throw new InvalidOperationException("The union lost its material regions.");
            return CreateEmptyBody(tolerance);
        }

        var offset = first._vertices.Length;
        BrepVertex[] inputVertices = [.. first._vertices, .. second._vertices];
        var parents = Enumerable.Range(0, inputVertices.Length).ToArray();
        var collapseAnchors = droppedSections is null ? null : ReadOmittedSectionAnchors(first, second, droppedSections);
        var sharedEdges = new Dictionary<BrepEdgeId, BooleanEdgeMate>();
        var sharedZones = new Dictionary<BrepEdgeId, double>();
        var sharedGuides = new Dictionary<BrepEdgeId, BSplineCurve>();
        var jointVertices = provenance is null ? null : new HashSet<(bool Other, int Index)>();
        var toleratedEnds = new List<(int Vertex, Point3d First, Point3d Second, double RoundedSlabReach)>();
        foreach (var mate in mates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = first.GetEdge(mate.First);
            var b = second.GetEdge(mate.Second);
            if (a.StartVertex is not { } a0 || a.EndVertex is not { } a1 || b.StartVertex is not { } b0 || b.EndVertex is not { } b1)
                throw new NotSupportedException("Matched Boolean edges require both endpoint vertices.");
            if (!sharedEdges.TryAdd(mate.Second, mate) && sharedEdges[mate.Second] != mate)
                throw new InvalidOperationException("A Boolean edge has more than one retained mate.");
            sharedZones[mate.First] = Math.Max(sharedZones.GetValueOrDefault(mate.First), Math.Max(a.Tolerance, b.Tolerance + mate.Gap));
            if (mate.SpatialGuide is { } guide)
                sharedGuides.Add(mate.First, guide);
            Weld(a0.Index, offset + (mate.Reversed ? b1 : b0).Index, mate.EndpointTolerance);
            Weld(a1.Index, offset + (mate.Reversed ? b0 : b1).Index, mate.EndpointTolerance);
            if (mate.EndpointTolerance > tolerance || mate.RoundedSlabVertexReach > 0)
            {
                var firstEnd = a.Curve.Evaluate(a.Interval.Min);
                var lastEnd = a.Curve.Evaluate(a.Interval.Max, SplineKnotSide.Left);
                var otherFirst = b.Curve.Evaluate(b.Interval.Min);
                var otherLast = b.Curve.Evaluate(b.Interval.Max, SplineKnotSide.Left);
                AddToleratedEnd(a0.Index, firstEnd, mate.Reversed ? otherLast : otherFirst);
                AddToleratedEnd(a1.Index, lastEnd, mate.Reversed ? otherFirst : otherLast);

                void AddToleratedEnd(int vertex, Point3d start, Point3d end)
                {
                    // Independent trims can retain the slab chart at a displaced station.
                    var reach = mate.RoundedSlabVertexReach;
                    if (reach > 0)
                    {
                        var scale = Math.Max(start.MaximumMagnitude, end.MaximumMagnitude);
                        var separation = (new RoundedVector3d(start) - new RoundedVector3d(end)).ScaledLength().Low;
                        if (!(separation > CertifiedGeometry.Gamma(256) * scale))
                            reach = 0;
                    }
                    if (mate.EndpointTolerance > tolerance || reach > 0)
                        toleratedEnds.Add((vertex, start, end, reach));
                }
            }
            jointVertices?.Add((false, a0.Index));
            jointVertices?.Add((false, a1.Index));
            jointVertices?.Add((true, b0.Index));
            jointVertices?.Add((true, b1.Index));
        }
        if (droppedSections is not null)
            foreach (var (key, omitted) in droppedSections)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var source = key.Other ? second : first;
                var edge = source.GetEdge(key.Edge);
                var sideOffset = key.Other ? offset : 0;
                var target = Root(omitted.Vertex.Index + (key.Other ? 0 : offset));
                if (edge.StartVertex is not { } from || edge.EndVertex is not { } to ||
                    Root(from.Index + sideOffset) != target || Root(to.Index + sideOffset) != target)
                    throw new InvalidOperationException("A skipped section must join endpoints already welded to its corresponding vertex.");
                var vertex = inputVertices[target];
                if (!ClearanceSearch.TryGetCurveBounds(edge.Curve, edge.Interval, out var extent))
                    throw new InvalidOperationException("The skipped section has no certified extent.");
                var radius = ClearanceSearch.UpperDistance(extent, new(vertex.Point));
                var needed = Math.BitIncrement(2 * radius);
                if (!(radius <= omitted.CaptureTolerance && double.IsFinite(needed)))
                    throw new InvalidOperationException("The result vertex does not cover the skipped section within its capture tolerance.");
                inputVertices[target] = vertex with { Tolerance = Math.Max(vertex.Tolerance, needed) };
                jointVertices?.Add((key.Other, from.Index));
                jointVertices?.Add((key.Other, to.Index));
                jointVertices?.Add((!key.Other, omitted.Vertex.Index));
            }
        foreach (var (index, firstEnd, secondEnd, roundedSlabReach) in toleratedEnds)
        {
            var root = Root(index);
            var vertex = inputVertices[root];
            var center = new RoundedVector3d(vertex.Point);
            var radius = Math.Max((center - new RoundedVector3d(firstEnd)).Length().High,
                (center - new RoundedVector3d(secondEnd)).Length().High);
            // The individual vertex-to-edge check uses half the stored tolerance.
            var diameter = Math.BitIncrement(2 * Math.Max(radius, roundedSlabReach));
            inputVertices[root] = vertex with { Tolerance = Math.Max(vertex.Tolerance, diameter) };
        }

        var vertices = new List<BrepVertex>();
        var vertexIds = new Dictionary<int, BrepVertexId>();
        var edges = new List<BrepEdge>();
        var edgeIds = new Dictionary<(bool Other, BrepEdgeId Edge), BrepEdgeId>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var exterior = new List<BrepFaceUse>();
        var secondaryFaces = movedBands is null ? null : new Dictionary<BrepFaceId, BrepFaceId>();
        CopyFaces(first, firstSides, false);
        CopyFaces(second, secondSides, true);
        if (collapseAnchors is not null)
        {
            var affected = collapseAnchors.Values.Select(Root).Distinct().Select(index => vertexIds[index]).ToHashSet();
            CheckOmittedSectionClearance(vertices, edges, affected, cancellationToken);
        }

        var boundary = new Brep([.. vertices], [.. edges], [.. loops], [.. faces],
            [new(new(0), [.. exterior])], [new(true, [new(0)])], tolerance).RemoveSharedSlitLoopUses(cancellationToken);
        if (commonEdgeMerge is { } ordered)
        {
            var merged = boundary.MergeCommonEdgeRadialUses(ordered.Primary, second, ordered.Order, edgeIds,
                firstSides.Length, cancellationToken);
            lineage?.ReadBoundary(firstSides, secondSides, edgeIds, mates, edges.Count);
            if (provenance is not null)
                PublishBoundary(provenance, firstSides, secondSides);
            return merged;
        }
        // Contact imprints can temporarily add two uses to an edge that already bounds a solid.
        // The retained oriented boundary uses each curve twice in opposite directions.
        var incidence = new (int Count, int Balance)[edges.Count];
        foreach (var side in exterior)
            foreach (var loop in boundary.GetFace(side.Face).Loops)
                foreach (var use in boundary.GetLoop(loop).Edges)
                {
                    ref var edge = ref incidence[use.Edge.Index];
                    edge.Count++;
                    edge.Balance += use.IsReversed == side.IsReversed ? 1 : -1;
                }
        if (incidence.Any(edge => edge.Count != 2 || edge.Balance != 0))
            throw new InvalidOperationException("The selected Boolean boundary does not close with opposite edge uses.");

        lineage?.ReadBoundary(firstSides, secondSides, edgeIds, mates, edges.Count);
        if (planarCuts is not null)
        {
            if (provenance is not null)
                provenance.CopyMatedBoundaryValues = true;
            var candidates = mates.Select(mate => (false, mate.First)).Concat(planarCuts);
            boundary = boundary.RemovePlanarBooleanSeams(candidates.Select(cut => edgeIds[cut]).Distinct(), cancellationToken,
                lineage, provenance);
        }
        else if (mergeContinuousSplineBands)
        {
            if (provenance is not null)
                provenance.CopyMatedBoundaryValues = true;
            var departures = movedBands?.Select(band => band with
            {
                Face = secondaryFaces![band.Face],
                Rim = edgeIds[(false, sharedEdges[band.Rim].First)],
                FarRim = edgeIds[(true, band.FarRim)],
            }).ToArray();
            boundary = boundary.MergeContinuousBooleanBands(mates.Select(mate => edgeIds[(false, mate.First)]), departures,
                null, null, cancellationToken, out _, out _, provenance);
        }
        // Keep the normal face walk and its source maps even when a thin wall
        // needs a geometric containment proof in place of the winding integral.
        var result = BrepStitcher.TryAssembleSelectedBoundary(boundary, cancellationToken);
        if (result is null && uncutDifference && firstSides.Length == first._faces.Length && secondSides.Length == second._faces.Length)
            result = first.TrySubtractNestedBox(second, boundary, tolerance, cancellationToken);
        if (result is null)
            throw new InvalidOperationException(BrepStitcher.AmbiguousMaterialSides);
        if (guardUnionMaterial && !RetainsUnionMaterial(result, boundary._shells[0].Faces))
            throw new InvalidOperationException("The union lost a material region at its selected boundary.");
        if (!result.IsManifoldSolid || result.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The selected Boolean boundary did not assemble into a valid manifold solid.");
        if (provenance is not null)
            PublishBoundary(provenance, firstSides, secondSides);
        return result;

        void PublishBoundary(BrepBooleanTrace trace, ReadOnlySpan<BrepFaceUse> primarySides,
            ReadOnlySpan<BrepFaceUse> opposingSides)
        {
            var jointEdges = mates.SelectMany(mate => new[] { (false, mate.First.Index), (true, mate.Second.Index) }).Distinct().ToArray();
            var faceSources = primarySides.ToArray().Select(side => (false, side.Face.Index))
                .Concat(opposingSides.ToArray().Select(side => (true, side.Face.Index))).ToArray();
            var edgeSources = new (bool Other, int Index)[edges.Count];
            foreach (var (source, target) in edgeIds)
                edgeSources[target.Index] = (source.Other, source.Edge.Index);
            var vertexSources = new (bool Other, int Index)[vertices.Count];
            foreach (var (root, target) in vertexIds)
                vertexSources[target.Index] = root < offset ? (false, root) : (true, root - offset);
            var edgeCopies = new List<(int Source, int Target)>();
            if (trace.CopyMatedBoundaryValues)
            {
                var movedRims = movedBands?.Select(band => band.OtherRim).ToHashSet();
                foreach (var mate in mates)
                    if (movedRims?.Contains(mate.Second) != true)
                        edgeCopies.Add((mate.Second.Index, edgeIds[(false, mate.First)].Index));
            }
            var vertexCopies = new List<(int Source, int Target)>();
            if (trace.CopyMatedBoundaryValues)
            {
                var movedVertices = movedBands?.Select(band => band.OtherContactVertex.Index).ToHashSet();
                foreach (var (other, index) in jointVertices!)
                    if (other && movedVertices?.Contains(index) != true &&
                        vertexIds.TryGetValue(Root(offset + index), out var target))
                        vertexCopies.Add((index, target.Index));
            }
            trace.Boundary = new(faceSources, edgeSources, vertexSources, jointEdges, jointVertices!.ToArray(), edgeCopies, vertexCopies);
        }

        int Root(int index)
        {
            while (parents[index] != index)
            {
                parents[index] = parents[parents[index]];
                index = parents[index];
            }
            return index;
        }

        void Weld(int firstVertex, int secondVertex, double endpointTolerance)
        {
            var a = Root(firstVertex);
            var b = Root(secondVertex);
            if (a == b)
                return;
            // The existing vertex which owns an omitted section supplies the common position.
            var anchored = collapseAnchors?.GetValueOrDefault(a, -1) == b;
            if (anchored || a > b && collapseAnchors?.GetValueOrDefault(b, -1) != a)
                (a, b) = (b, a);
            var gap = inputVertices[a].Point.OffsetFrom(inputVertices[b].Point).Length;
            if (!(gap <= Math.Max(tolerance, endpointTolerance)) || !double.IsFinite(inputVertices[b].Tolerance + gap))
                throw new InvalidOperationException("Two corresponding Boolean vertices do not fit within the intersection tolerance.");
            inputVertices[a] = inputVertices[a] with
            {
                Tolerance = Math.Max(tolerance, Math.Max(inputVertices[a].Tolerance, inputVertices[b].Tolerance + gap)),
            };
            parents[b] = a;
        }

        BrepVertexId? CopyVertex(BrepVertexId? original, bool other)
        {
            if (original is not { } id)
                return null;
            var root = Root(id.Index + (other ? offset : 0));
            if (!vertexIds.TryGetValue(root, out var mapped))
            {
                vertexIds.Add(root, mapped = new(vertices.Count));
                vertices.Add(inputVertices[root]);
            }
            return mapped;
        }

        BrepEdgeId CopyEdge(BrepEdgeId id, bool other)
        {
            if (other && sharedEdges.TryGetValue(id, out var mate))
                (other, id) = (false, mate.First);
            if (edgeIds.TryGetValue((other, id), out var mapped))
                return mapped;
            var edge = (other ? second : first).GetEdge(id);
            if (!other && sharedZones.TryGetValue(id, out var zone))
                edge = edge with { Tolerance = zone };
            if (!other && sharedGuides.TryGetValue(id, out var guide))
                edge = edge with { Curve = guide };
            edgeIds.Add((other, id), mapped = new(edges.Count));
            edges.Add(edge with { StartVertex = CopyVertex(edge.StartVertex, other), EndVertex = CopyVertex(edge.EndVertex, other) });
            return mapped;
        }

        void CopyFaces(Brep source, ReadOnlySpan<BrepFaceUse> selectedSides, bool other)
        {
            foreach (var side in selectedSides)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = source.GetFace(side.Face);
                var loopIds = new BrepLoopId[face.Loops.Length];
                for (var i = 0; i < loopIds.Length; i++)
                {
                    var loop = source.GetLoop(face.Loops[i]);
                    var trims = new BrepTrim[loop.TrimCount];
                    var count = 0;
                    for (var j = 0; j < loop.TrimCount; j++)
                    {
                        var trim = loop.GetTrim(j);
                        if (trim.Edge is not { } edge)
                            trims[count++] = trim with { SingularVertex = CopyVertex(trim.SingularVertex, other) };
                        else
                        {
                            if (droppedSections?.ContainsKey((other, edge)) == true)
                                continue;
                            if (other && sharedEdges.TryGetValue(edge, out var mate) && mate.HasIndependentParameterization)
                                trim = mate.SecondTrim is { } parameters
                                    ? trim with { IsReversed = trim.IsReversed ^ mate.Reversed, ParameterCurve = parameters }
                                    : RetimeBooleanTrim(trim, first.GetEdge(mate.First).Interval, mate.Reversed);
                            else if (matchSplineTrimIntervals)
                            {
                                var interval = source.GetEdge(edge).Interval;
                                var curve = trim.ParameterCurve;
                                var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                                if (domain != interval && domain.Length is > 0 and < double.PositiveInfinity &&
                                    interval.Length is > 0 and < double.PositiveInfinity &&
                                    BrepCurveGeometry.ReadExactAffineSpline(curve, domain) is { } spline)
                                    trim = trim with { ParameterCurve = spline.Reparameterize(interval) };
                            }
                            trims[count++] = trim with { Edge = CopyEdge(edge, other) };
                        }
                    }
                    if (count != trims.Length)
                        Array.Resize(ref trims, count);
                    loopIds[i] = new(loops.Count);
                    loops.Add(new(trims, CopyVertex(loop.Vertex, other)));
                }
                if (other)
                    secondaryFaces?.Add(side.Face, new(faces.Count));
                exterior.Add(side with { Face = new(faces.Count) });
                faces.Add(face.WithLoops(loopIds, firstSideIsReversed: side.IsReversed));
            }
        }
    }

    private static BrepTrim RetimeBooleanTrim(BrepTrim trim, ParameterInterval interval, bool reversed)
    {
        var curve = trim.ParameterCurve;
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!reversed && domain == interval)
            return trim;
        var spline = BrepCurveGeometry.ToBoundedSpline(curve, domain, 0);
        if (reversed)
            spline = spline.Reverse();
        return trim with { IsReversed = trim.IsReversed ^ reversed, ParameterCurve = spline.Reparameterize(interval) };
    }

    private static PlanarSurface3d? ReadBooleanTrimPlane(BrepFace face) =>
        face.ProceduralBlend is null && face.ProceduralSweep is null
            ? face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)
            : null;

    private static ICurve3d? ReadSharedBooleanTrim(Brep left, BrepEdgeId first, Brep right, BrepEdgeId second, bool reversed,
        IReadOnlySet<BrepFaceId> retainedFirst, IReadOnlySet<BrepFaceId> retainedSecond, double tolerance,
        CancellationToken cancellationToken)
    {
        var (target, oldTrim) = ReadRetainedTrim(right, second, retainedSecond);
        var guide = left.GetEdge(first);
        if (ReadBooleanTrimPlane(target) is { } plane)
        {
            var projected = SurfaceParameterCurves.OnPlane(plane, guide.Curve, guide.Interval) as ICurve3d;
            return projected is not null && CheckLift(projected) ? projected : null;
        }

        var (source, firstTrim) = ReadRetainedTrim(left, first, retainedFirst);
        var firstDomain = source.Surface.ActiveSurfaceBounds;
        var secondDomain = target.Surface.ActiveSurfaceBounds;
        var sourceParameters = BrepCurveGeometry.ReadExactAffineSpline(firstTrim, new(firstTrim.DomainStart, firstTrim.DomainEnd));
        if (sourceParameters is null)
            return null;
        var contact = SurfaceIntersections.IntersectSplineSupports(source.Surface, firstDomain, target.Surface, secondDomain,
            tolerance, useTrimBoundaries: true, cancellationToken: cancellationToken);
        if (contact.TrimCharts is not { } charts)
            return null;
        var chartTolerance = 8 * FaceUvRegion.ReadResolution(secondDomain);
        var oldStart = oldTrim.Evaluate(reversed ? oldTrim.DomainEnd : oldTrim.DomainStart);
        var oldEnd = oldTrim.Evaluate(reversed ? oldTrim.DomainStart : oldTrim.DomainEnd);
        var aligned = sourceParameters.Reparameterize(guide.Interval);
        var matches = charts.FirstToSecond(aligned, cancellationToken).Select(pair => pair.Target)
            .Where(p => guide.Interval.HasSameBounds(p.DomainStart, p.DomainEnd) &&
                p.Evaluate(p.DomainStart).OffsetFrom(oldStart).Length <= chartTolerance &&
                p.Evaluate(p.DomainEnd).OffsetFrom(oldEnd).Length <= chartTolerance && CheckLift(p)).ToArray();
        return matches.Length == 1 ? matches[0] : null;

        bool CheckLift(ICurve3d parameters) => guide.Curve.TryBoundLiftGap(parameters, target.Surface, out var gap, guide.Interval,
            sufficientBound: tolerance, cancellationToken: cancellationToken) && gap <= tolerance;

        static (BrepFace Face, ICurve3d Trim) ReadRetainedTrim(Brep body, BrepEdgeId edge, IReadOnlySet<BrepFaceId> selected)
        {
            foreach (var use in body.GetRadialEdgeUses(edge))
            {
                if (!selected.Contains(use.Face))
                    continue;
                var face = body.GetFace(use.Face);
                return (face, body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve);
            }
            throw new InvalidOperationException("A retained Boolean edge must have an incident face.");
        }
    }
}
