// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the manifold classification and region selection in boolean/merge/p4.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal enum BooleanFaceLocation { Undetermined = 0, Outside = 1, Inside = 2, SameBoundary = 4, OpposedBoundary = 8 }

internal sealed record BooleanFragmentBody(ProtoFaceSectionImprint Imprint, ImmutableArray<BooleanFaceLocation> Locations,
    ImmutableArray<BrepFaceUse?> MaterialSides)
{
    internal Brep Body => Imprint.Body;
}

internal sealed record BooleanCapCleanupPair(BSplineSurface FirstForm, PlanarSurface3d FirstPlane,
    BSplineSurface SecondForm, PlanarSurface3d SecondPlane)
{
    internal static bool ShareExactPlane(PlanarSurface3d a, PlanarSurface3d b)
    {
        if (!ExactVectorAlignment.IsCoplanar(a.AxisU, a.AxisV, b.AxisU) ||
            !ExactVectorAlignment.IsCoplanar(a.AxisU, a.AxisV, b.AxisV))
            return false;

        // Keep exact coincidence independent of the Boolean contact zone. A constant coordinate
        // certifies a plane even if subtracting its two in-plane origins would lose a low bit.
        if (a.AxisU.X == 0 && a.AxisV.X == 0)
            return a.Origin.X == b.Origin.X;
        if (a.AxisU.Y == 0 && a.AxisV.Y == 0)
            return a.Origin.Y == b.Origin.Y;
        if (a.AxisU.Z == 0 && a.AxisV.Z == 0)
            return a.Origin.Z == b.Origin.Z;
        var offset = b.Origin.OffsetFrom(a.Origin);
        return offset.IsFinite &&
            ExactVectorAlignment.HasExactOffset(a.Origin.X, b.Origin.X, offset.X) &&
            ExactVectorAlignment.HasExactOffset(a.Origin.Y, b.Origin.Y, offset.Y) &&
            ExactVectorAlignment.HasExactOffset(a.Origin.Z, b.Origin.Z, offset.Z) &&
            ExactVectorAlignment.IsCoplanar(a.AxisU, a.AxisV, offset);
    }
}

internal sealed record BooleanFaceClassification(BooleanFragmentBody First, BooleanFragmentBody Second)
{
    internal bool HasCoincidentFaces { get; init; }
    internal bool HasGrazingPair { get; init; }
    internal bool HasOpposedPlanarStrip { get; init; }
    internal bool CanRemovePlanarSectionSpurs { get; init; }
    internal BooleanCapCleanupPair? CapCleanupPair { get; init; }
    internal TangentBoxEndpointAuthority? PositiveTangentEndpoints { get; init; }
    internal BooleanOrderedClassification? CommonEdgeOrder { get; init; }

    // Material side normals point into their region. Selections carry the result's outward orientation.
    internal (ImmutableArray<BrepFaceUse> First, ImmutableArray<BrepFaceUse> Second) SelectBoundary(BrepBooleanOperation operation)
    {
        if (operation is not (BrepBooleanOperation.Union or BrepBooleanOperation.Intersection or BrepBooleanOperation.Difference))
            throw new ArgumentOutOfRangeException(nameof(operation));
        return (SelectBoundary(First.Locations.AsSpan(), First.MaterialSides.AsSpan(), operation, other: false),
            SelectBoundary(Second.Locations.AsSpan(), Second.MaterialSides.AsSpan(), operation, other: true));
    }

    internal static ImmutableArray<BrepFaceUse> SelectBoundary(ReadOnlySpan<BooleanFaceLocation> locations,
        ReadOnlySpan<BrepFaceUse?> sides, BrepBooleanOperation operation, bool other)
    {
        var faces = ImmutableArray.CreateBuilder<BrepFaceUse>();
        var reverse = other && operation == BrepBooleanOperation.Difference;
        for (var i = 0; i < locations.Length; i++)
        {
            if (sides[i] is not { } side)
                continue;
            var keep = locations[i] switch
            {
                BooleanFaceLocation.Outside => operation == BrepBooleanOperation.Union || !other && operation == BrepBooleanOperation.Difference,
                BooleanFaceLocation.Inside => operation == BrepBooleanOperation.Intersection || reverse,
                BooleanFaceLocation.SameBoundary => !other && operation != BrepBooleanOperation.Difference,
                BooleanFaceLocation.OpposedBoundary => !other && operation == BrepBooleanOperation.Difference,
                _ => throw new InvalidOperationException($"The location of boundary face {i} is undetermined."),
            };
            if (keep)
                faces.Add(side with { IsReversed = side.IsReversed == reverse });
        }
        return faces.ToImmutable();
    }
}

public sealed partial class Brep
{
    internal static BooleanFaceClassification ClassifyBooleanFaces(ProtoBodyFaceIntersections intersections, double tolerance,
        CancellationToken cancellationToken = default, bool trackProvenance = false, double? planarStripBand = null)
    {
        ArgumentNullException.ThrowIfNull(intersections);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (!intersections.First.IsManifoldSolid || !intersections.Second.IsManifoldSolid)
            throw new NotSupportedException("This classification stage requires closed manifold operands.");

        var graph = intersections.Topology;
        BooleanFaceClassification classified;
        if (planarStripBand.HasValue && graph.HasCoincidentLineEdges && TryReadOrderedImprints() is { } ordered)
            classified = ordered;
        else
        {
            var (first, second) = graph.ImprintFaceSections(intersections.First, intersections.Second, intersections.Edges.AsSpan(),
                cancellationToken, trackProvenance);
            var sidesA = ReadMaterialSides(first.Body);
            var sidesB = ReadMaterialSides(second.Body);
            var primary = ClassifyFragments(first, second, intersections.Second, sidesA, sidesB, false);
            var opposing = ClassifyFragments(second, first, intersections.First, sidesB, sidesA, true);
            var isPlanarStrip = planarStripBand is { } band && primary.Locations.Contains(BooleanFaceLocation.Undetermined) &&
                opposing.Locations.Contains(BooleanFaceLocation.Undetermined) &&
                IsShallowPlanarStripContact(intersections.First, intersections.Second, band, cancellationToken,
                    requireConvexOperands: true);
            classified = RelateGrazingFragments(primary, opposing, intersections.Edges.AsSpan(), tolerance, isPlanarStrip,
                cancellationToken);
        }
        return classified with
        {
            HasCoincidentFaces = classified.HasGrazingPair || !intersections.CoincidentFaces.IsEmpty,
            CapCleanupPair = ReadCapCleanupPair(classified.First, classified.Second),
            PositiveTangentEndpoints = intersections.HasOutsideTangentCylinderBox ? null : intersections.TangentEndpoints,
            CanRemovePlanarSectionSpurs = !intersections.CoincidentFaces.IsEmpty && !intersections.Edges.IsEmpty &&
                !intersections.First.HasAuthoredBooleanOuterRetrace(cancellationToken) &&
                !intersections.Second.HasAuthoredBooleanOuterRetrace(cancellationToken),
        };

        BooleanFaceClassification? TryReadOrderedImprints()
        {
            try
            {
                var (first, second) = graph.ImprintFaceSections(intersections.First, intersections.Second,
                    intersections.Edges.AsSpan(), cancellationToken, trackProvenance, resolveLinearDefinitions: true);
                var a = ReadMaterialSides(first.Body);
                var b = ReadMaterialSides(second.Body);
                return TryClassifyByCommonEdgeOrder(intersections, first, second, a, b, cancellationToken) is { } ordered
                    ? new(ordered.First, ordered.Second) { CommonEdgeOrder = ordered.Order } : null;
            }
            catch (Exception error) when (error is ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // This ordered edit needs a complete set of regular linear mates on both operands.
                return null;
            }
        }

        BooleanCapCleanupPair? ReadCapCleanupPair(BooleanFragmentBody left, BooleanFragmentBody right)
        {
            BooleanCapCleanupPair? result = null;
            foreach (var relation in intersections.CoincidentFaces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var sections = graph.GetCoincidentEdges(relation);
                if (sections.Length != 2)
                    continue;
                var a = graph.GetCoincidentFace(relation, first: true).Face;
                var b = graph.GetCoincidentFace(relation, first: false).Face;
                if (!left.Imprint.FaceDescendants.TryGetValue(a, out var fragmentsA) ||
                    !right.Imprint.FaceDescendants.TryGetValue(b, out var fragmentsB))
                    continue;
                var formA = intersections.First.GetFace(a).Surface;
                var formB = intersections.Second.GetFace(b).Surface;
                if (ReferenceEquals(formA, formB))
                    continue;
                var matches = 0;
                foreach (var fragmentA in fragmentsA)
                    foreach (var fragmentB in fragmentsB)
                        if (left.Locations[fragmentA.Index] == BooleanFaceLocation.SameBoundary &&
                            right.Locations[fragmentB.Index] == BooleanFaceLocation.SameBoundary &&
                            ReferenceEquals(left.Body.GetFace(fragmentA).Surface, formA) &&
                            ReferenceEquals(right.Body.GetFace(fragmentB).Surface, formB) &&
                            graph.HasMatchedBooleanCapLens(sections, left.Imprint, fragmentA, right.Imprint, fragmentB,
                                false, cancellationToken))
                            matches++;
                if (matches != 1 ||
                    intersections.First.TryReadBooleanCylinderCapPlane(a, tolerance, cancellationToken) is not { } planeA ||
                    intersections.Second.TryReadBooleanCylinderCapPlane(b, tolerance, cancellationToken) is not { } planeB ||
                    !BooleanCapCleanupPair.ShareExactPlane(planeA, planeB) ||
                    !HasOnlyCapDescendants(left.Body, fragmentsA, formA, formB) ||
                    !HasOnlyCapDescendants(right.Body, fragmentsB, formB, formA))
                    continue;

                // Keep the certificate local to the one reciprocal cap pair in this contact.
                if (result is not null)
                    return null;
                result = new(formA, planeA, formB, planeB);
            }
            return result;

            static bool HasOnlyCapDescendants(Brep body, ImmutableArray<BrepFaceId> descendants,
                BSplineSurface ownForm, BSplineSurface otherForm)
            {
                for (var i = 0; i < body.Faces.Length; i++)
                {
                    var form = body.Faces[i].Surface;
                    if (ReferenceEquals(form, otherForm) ||
                        ReferenceEquals(form, ownForm) && !descendants.Contains(new BrepFaceId(i)))
                        return false;
                }
                return true;
            }
        }

        BooleanFragmentBody ClassifyFragments(ProtoFaceSectionImprint source, ProtoFaceSectionImprint other,
            Brep originalOther, BrepFaceUse?[] sourceSides, BrepFaceUse?[] otherSides, bool sourceIsSecond)
        {
            var body = source.Body;
            var opposing = other.Body;
            var locations = new BooleanFaceLocation[body._faces.Length];
            LocateCoincidentFragments(source, other, sourceSides, otherSides, sourceIsSecond, locations);
            if (!intersections.Edges.IsEmpty)
            {
                for (var i = 0; i < locations.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (locations[i] != BooleanFaceLocation.Undetermined || !sourceSides[i].HasValue ||
                        !body.TryGetParallelCylinderStripWitness(new(i), originalOther, out var witness, cancellationToken))
                        continue;
                    try
                    {
                        if (Probe(witness, queryTolerance: Line3d.EffectiveZero) is { } location)
                            locations[i] = location;
                    }
                    catch (ArithmeticException)
                    {
                        // Leave the strip for the ordinary classification if the other body's region cannot be read.
                    }
                }
            }
            var edgeMarks = new BooleanFaceLocation[locations.Length];
            var barriers = new HashSet<BrepEdgeId>();
            foreach (var section in intersections.Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!source.Edges.TryGetValue((section, sourceIsSecond), out var id))
                    continue;
                barriers.Add(id);
                if (!other.Edges.TryGetValue((section, !sourceIsSecond), out var otherId))
                    continue;
                foreach (var sector in opposing.GetRadialEdgeUses(otherId))
                {
                    if (otherSides[sector.Face.Index] is not { } sectorSide)
                        continue;
                    foreach (var candidate in body.GetRadialEdgeUses(id))
                    {
                        if (locations[candidate.Face.Index] != BooleanFaceLocation.Undetermined ||
                            sourceSides[candidate.Face.Index] is not { } side)
                            continue;
                        if (!opposing.TryClassifySharedSectionAtClearAngle(sector, sectorSide, candidate, side, body,
                                out var sectorClass, cancellationToken) &&
                            !opposing.TryClassifyFaceInRadialSector(sector, sectorSide, .5, candidate, side,
                                out sectorClass, body, cancellationToken))
                            continue;
                        if (sectorClass is BrepRadialFaceClass.Inside or BrepRadialFaceClass.Outside)
                            edgeMarks[candidate.Face.Index] |= sectorClass == BrepRadialFaceClass.Inside
                                ? BooleanFaceLocation.Inside : BooleanFaceLocation.Outside;
                    }
                    break;
                }
            }

            var visited = new bool[locations.Length];
            var next = new Queue<BrepFaceId>();
            var component = new List<BrepFaceId>();
            for (var i = 0; i < locations.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (visited[i] || locations[i] != BooleanFaceLocation.Undetermined || !sourceSides[i].HasValue)
                    continue;
                visited[i] = true;
                next.Enqueue(new(i));
                component.Clear();
                var evidence = BooleanFaceLocation.Undetermined;
                while (next.TryDequeue(out var face))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    component.Add(face);
                    evidence |= edgeMarks[face.Index];
                    foreach (var edge in body.GetFaceEdgeIds(face))
                    {
                        if (barriers.Contains(edge))
                            continue;
                        foreach (var occurrence in body.GetRadialEdgeUses(edge))
                        {
                            var member = occurrence.Face;
                            if (visited[member.Index] || locations[member.Index] != BooleanFaceLocation.Undetermined ||
                                !sourceSides[member.Index].HasValue)
                                continue;
                            visited[member.Index] = true;
                            next.Enqueue(member);
                        }
                    }
                }
                if (evidence is not (BooleanFaceLocation.Inside or BooleanFaceLocation.Outside))
                    evidence = ProbeComponent();
                foreach (var face in component)
                    locations[face.Index] = evidence;
            }
            return new(source, [.. locations], [.. sourceSides]);

            BooleanFaceLocation ProbeComponent()
            {
                // Edges of a connected patch are equivalent until an imprinted intersection is crossed.
                foreach (var face in component)
                {
                    foreach (var id in body.GetFaceEdgeIds(face))
                    {
                        if (barriers.Contains(id))
                            continue;
                        var edge = body.GetEdge(id);
                        var position = edge.Curve.Evaluate(edge.Interval.Evaluate(sourceIsSecond ? .456789 : .45678));
                        if (Probe(position, face) is { } location)
                            return location;
                    }
                    if (body.TryGetFaceInteriorPoint(face, out var interior) && Probe(interior.Point, face) is { } found)
                        return found;
                }
                return BooleanFaceLocation.Undetermined;
            }

            BooleanFaceLocation? Probe(Point3d position, BrepFaceId? sourceFace = null, double? queryTolerance = null)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var zone = queryTolerance ?? tolerance;
                var found = originalOther.ClassifyPoint(position, tolerance: zone, bodyTolerance: zone);
                // boolean/merge/p1.rs::classify_unmated_other_face_with_query probes a region
                // with zero query tolerance and boundary testing off. A combined contact search
                // can report a face even though neither face reaches the other (#32157).
                // Keep the individual zones for unresolved near contacts and retain every
                // imprinted or coincident classification's original boundary rules.
                if (sourceFace is { } own && found.Boundary is { Face: { } support } boundary &&
                    intersections.Edges.IsEmpty && intersections.CoincidentFaces.IsEmpty && intersections.IsolatedVertices.IsEmpty &&
                    boundary.Distance > Math.Max(zone, Math.Max(body.GetFace(own).Tolerance, originalOther.GetFace(support).Tolerance)))
                    found = originalOther.ClassifyPoint(position, includeBoundary: false, tolerance: 0, bodyTolerance: 0);
                return found.Region is { } region ? (originalOther.GetRegion(region).IsVoid
                    ? BooleanFaceLocation.Outside : BooleanFaceLocation.Inside) : null;
            }
        }

        void LocateCoincidentFragments(ProtoFaceSectionImprint source, ProtoFaceSectionImprint other,
            BrepFaceUse?[] sourceSides, BrepFaceUse?[] otherSides, bool sourceIsSecond, BooleanFaceLocation[] locations)
        {
            foreach (var relation in intersections.CoincidentFaces)
            {
                var sharedSections = graph.GetCoincidentEdges(relation);
                var face = graph.GetCoincidentFace(relation, first: !sourceIsSecond).Face;
                var mate = graph.GetCoincidentFace(relation, first: sourceIsSecond).Face;
                var fragments = source.FaceDescendants.TryGetValue(face, out var cuts) ? cuts : [face];
                var partners = other.FaceDescendants.TryGetValue(mate, out var otherCuts) ? otherCuts : [mate];
                foreach (var fragment in fragments)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (sourceSides[fragment.Index] is not { } own ||
                        !source.Body.TryGetFaceInteriorPoint(fragment, out var sample) ||
                        !source.Body.TryGetFaceNormalAtUv(own, sample.SurfaceParameters, out var normal))
                        continue;
                    var boundary = source.Body.GetFaceEdgeIds(fragment).ToHashSet();
                    foreach (var partner in partners)
                    {
                        if (otherSides[partner.Index] is not { } opposite || !SharesSection(sharedSections, boundary, partner) ||
                            !other.Body.TryGetFaceParametersAtPoint(partner, sample.Point, tolerance, out var uv))
                            continue;
                        var locationAtTolerance = other.Body.ClassifyFaceUv(partner, uv, tolerance).Location;
                        // A genuine cap lens can be narrower than the boundary read tolerance.
                        // Check its interior without that zone only after pairing both complete boundaries.
                        if (locationAtTolerance != BrepFacePointLocation.Interior &&
                            (locationAtTolerance != BrepFacePointLocation.Edge ||
                                !graph.HasMatchedBooleanCapLens(sharedSections, source, fragment, other, partner,
                                    sourceIsSecond, cancellationToken) ||
                                other.Body.ClassifyFaceUv(partner, uv, tolerance: 0).Location != BrepFacePointLocation.Interior))
                            continue;
                        if (!other.Body.TryGetFaceNormalAtUv(opposite, uv, out var opposingNormal))
                            continue;
                        // IntersectBodyFaces establishes the common support. The imprinted trims establish the patch.
                        var alignment = normal.Direction.Dot(opposingNormal.Direction);
                        if (Math.Abs(alignment) <= .5)
                            continue;
                        var location = alignment > 0 ? BooleanFaceLocation.SameBoundary : BooleanFaceLocation.OpposedBoundary;
                        var previous = locations[fragment.Index];
                        if (previous != BooleanFaceLocation.Undetermined && previous != location)
                            throw new InvalidOperationException($"Coincident faces disagree on the material side of fragment {fragment.Index}.");
                        locations[fragment.Index] = location;
                    }
                }
            }

            bool SharesSection(ReadOnlySpan<ProtoEdgeId> sections, HashSet<BrepEdgeId> boundary, BrepFaceId partner)
            {
                var opposing = other.Body.GetFaceEdgeIds(partner).ToHashSet();
                foreach (var section in sections)
                    if (source.Edges.TryGetValue((section, sourceIsSecond), out var ownEdge) && boundary.Contains(ownEdge) &&
                        other.Edges.TryGetValue((section, !sourceIsSecond), out var otherEdge) && opposing.Contains(otherEdge))
                        return true;
                return false;
            }
        }
    }

    private static BrepFaceUse?[] ReadMaterialSides(Brep body)
    {
        var sides = new BrepFaceUse?[body._faces.Length];
        var counts = new int[sides.Length];
        foreach (var shell in body._shells)
        {
            if (body.GetRegion(shell.Region).IsVoid)
                continue;
            foreach (var use in shell.Faces)
            {
                sides[use.Face.Index] = use;
                counts[use.Face.Index]++;
            }
        }
        for (var i = 0; i < sides.Length; i++)
            if (counts[i] != 1)
                sides[i] = null;
        return sides;
    }
}
