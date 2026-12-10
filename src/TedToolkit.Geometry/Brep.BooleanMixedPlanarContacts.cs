// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident pairing and residual classification from boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static PlanarBooleanImprint ReadTrackedPlanarImprint(ProtoFaceSectionImprint imprint, int sourceEdges)
    {
        var origins = Enumerable.Range(0, imprint.Body.Faces.Length).Select(i => (new BrepFaceId(i), (Point3d?)null)).ToArray();
        foreach (var (source, pieces) in imprint.FaceDescendants)
            foreach (var piece in pieces)
                origins[piece.Index] = (source, null);
        int[]? edgeSources = null;
        if (imprint.Edits is { } edits)
        {
            edgeSources = new int[imprint.Body.Edges.Length];
            for (var i = 0; i < edgeSources.Length; i++)
            {
                var source = edits.GetEdgeSource(i);
                edgeSources[i] = source < sourceEdges ? source : -1;
            }
        }
        return new(imprint.Body, origins, edgeSources);
    }

    private static Brep? TryCombineMixedPlanarContacts(ProtoBodyFaceIntersections intersections, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken, ShellLineage? lineage = null, BrepBooleanTrace? provenance = null)
    {
        var first = intersections.First;
        var second = intersections.Second;
        if (ReadInwardNormals(first) is not { } firstNormals || ReadInwardNormals(second) is not { } secondNormals)
            return null;
        var relations = intersections.CoincidentFaces.Select(id =>
            (First: intersections.Topology.GetCoincidentFace(id, first: true).Face,
                Second: intersections.Topology.GetCoincidentFace(id, first: false).Face))
            .ToHashSet();
        if (relations.Any(pair => !firstNormals[pair.First.Index].HasValue || !secondNormals[pair.Second.Index].HasValue))
            return null;
        var allPolygonal = HasPolygonalFaces(first, firstNormals) && HasPolygonalFaces(second, secondNormals);
        (ProtoFaceSectionImprint First, ProtoFaceSectionImprint Second)? tracked = null;
        (PlanarBooleanImprint First, PlanarBooleanImprint Second)? imprints;
        if (provenance is null && allPolygonal)
            imprints = BrepStitcher.ImprintPlanarBooleanPair(first, second, cancellationToken, trackOrigins: lineage is not null);
        else
        {
            var graph = intersections.Topology;
            var sections = intersections.Edges.AsSpan();
            var (a, b) = graph.ImprintFaceSections(first, second, sections, cancellationToken,
                trackProvenance: provenance is not null || lineage is not null);
            tracked = (a, b);
            imprints = (ReadTrackedPlanarImprint(a, first.Edges.Length), ReadTrackedPlanarImprint(b, second.Edges.Length));
        }
        if (imprints is not { } fragments)
            return null;
        var left = fragments.First;
        var right = fragments.Second;
        var leftLocations = Locate(left, second, ownNormals: firstNormals, opposingNormals: secondNormals, other: false);
        var rightLocations = Locate(right, first, ownNormals: secondNormals, opposingNormals: firstNormals, other: true);
        if (leftLocations is null || rightLocations is null)
            return null;
        var firstSides = BooleanFaceClassification.SelectBoundary(leftLocations, ReadMaterialSides(left.Body), operation, other: false);
        var secondSides = BooleanFaceClassification.SelectBoundary(rightLocations, ReadMaterialSides(right.Body), operation, other: true);
        var countsA = CountSelectedEdges(left.Body, firstSides.AsSpan());
        var countsB = CountSelectedEdges(right.Body, secondSides.AsSpan());
        var localMates = tracked is { } imprinted ? intersections.Topology.ReadRoundedSlabMates(imprinted.First, imprinted.Second) : null;
        var tangentPerimeter = operation == BrepBooleanOperation.Union && lineage is null && provenance is null &&
            !intersections.HasOutsideTangentCylinderBox &&
            intersections.TangentEndpoints is { } endpoints && tracked is { } tangentImprints
            ? ReadPositiveTangentPerimeter(endpoints, tangentImprints.First, tangentImprints.Second,
                firstSides.Select(side => side.Face).ToHashSet(), secondSides.Select(side => side.Face).ToHashSet()) : null;
        if (FindBooleanPerimeterMates(left.Body, right.Body, OpenEdges(countsA), OpenEdges(countsB), tolerance, cancellationToken,
                certifyCurves: !allPolygonal, roundedSlabMates: localMates, tangentPerimeter: tangentPerimeter) is not { } mates)
            return null;
        var planarCuts = InteriorCuts(left, countsA, other: false).Concat(InteriorCuts(right, countsB, other: true));
        var usedStation = mates.Any(mate => mate.UsesPositiveTangentStation);
        if (lineage is not null)
        {
            // Spatial imprints already record the early line splits as well as their own cuts.
            if (tracked is null)
                lineage.ReadImprints(intersections.Topology.RestoreLineVertexEdgeOrigins(first, left),
                    intersections.Topology.RestoreLineVertexEdgeOrigins(second, right));
            else
                lineage.ReadImprints(left, right);
        }
        if (provenance is not null)
            provenance.Imprints = tracked;
        try
        {
            var merged = AssembleBooleanBoundary(left.Body, right.Body, firstSides.AsSpan(), secondSides.AsSpan(), mates, tolerance,
                cancellationToken, planarCuts, matchSplineTrimIntervals: !allPolygonal, lineage: lineage, provenance: provenance,
                guardUnionMaterial: operation == BrepBooleanOperation.Union);
            if (intersections.TangentEndpoints is { } heldEndpoints)
                merged = merged.CoverTangentBoxEndpointZones(left.Body, right.Body, mates, heldEndpoints, cancellationToken);
            return !usedStation || CertifiesPositiveTangentBoundary(merged, cancellationToken) ? merged : null;
        }
        catch (Exception error) when (usedStation &&
            (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException))
        {
            return null;
        }

        static bool HasPolygonalFaces(Brep body, Vector3d?[] normals) =>
            normals.All(normal => normal.HasValue) && body._edges.All(edge => IsAffineBooleanEdge(edge.Curve));

        Vector3d?[]? ReadInwardNormals(Brep body)
        {
            foreach (var edge in body._edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (edge.StartVertex is null || edge.EndVertex is null)
                    return null;
            }
            var sides = ReadMaterialSides(body);
            var normals = new Vector3d?[sides.Length];
            for (var i = 0; i < sides.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = body._faces[i];
                if (sides[i] is not { } side)
                    return null;
                if (face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                    (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0) ??
                        body.TryReadBooleanCylinderCapPlane(new(i), tolerance, cancellationToken)) is not { } plane)
                    continue;
                if (!plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                    !u.Cross(v).TryNormalizeDirection(out var normal))
                    return null;
                normals[i] = normal.Scale(side.IsReversed ? -1 : 1);
            }
            return normals;
        }

        BooleanFaceLocation[]? Locate(PlanarBooleanImprint imprint, Brep opposing, Vector3d?[] ownNormals,
            Vector3d?[] opposingNormals, bool other)
        {
            var result = new BooleanFaceLocation[imprint.Body._faces.Length];
            for (var i = 0; i < result.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (source, interior) = imprint.Fragments[i];
                if (interior is { } point && Classify(point, source) is { } classified)
                    result[i] = classified;
                else if (imprint.Body.TryGetFaceInteriorPoint(new(i), out var probe) && Classify(probe.Point, source) is { } location)
                    result[i] = location;
                else
                    return null;
            }
            return result;

            BooleanFaceLocation? Classify(Point3d point, BrepFaceId source)
            {
                var contact = opposing.ClassifyPoint(point, tolerance: tolerance, bodyTolerance: tolerance);
                if (contact.Region is { } region)
                    return opposing.GetRegion(region).IsVoid ? BooleanFaceLocation.Outside : BooleanFaceLocation.Inside;
                if (contact.Location != BrepPointLocation.Face || contact.Boundary?.Face is not { } mate ||
                    !relations.Contains(other ? (mate, source) : (source, mate)) ||
                    ownNormals[source.Index] is not { } own || opposingNormals[mate.Index] is not { } opposite)
                    return null;
                return own.Dot(opposite) > 0
                    ? BooleanFaceLocation.SameBoundary : BooleanFaceLocation.OpposedBoundary;
            }
        }

        static IEnumerable<(bool Other, BrepEdgeId Edge)> InteriorCuts(PlanarBooleanImprint imprint, int[] counts, bool other)
        {
            for (var i = 0; i < counts.Length; i++)
            {
                if (counts[i] != 2)
                    continue;
                var id = new BrepEdgeId(i);
                var uses = imprint.Body.GetRadialEdgeUses(id);
                if (uses.Length == 2 && imprint.Fragments[uses[0].Face.Index].Source == imprint.Fragments[uses[1].Face.Index].Source)
                    yield return (other, id);
            }
        }
    }

    private static int[] CountSelectedEdges(Brep body, ReadOnlySpan<BrepFaceUse> sides)
    {
        var counts = new int[body._edges.Length];
        foreach (var side in sides)
            foreach (var loop in body.GetFace(side.Face).Loops)
                foreach (var use in body.GetLoop(loop).Edges)
                    counts[use.Edge.Index]++;
        return counts;
    }

    private static BrepEdgeId[] OpenEdges(int[] counts) => Enumerable.Range(0, counts.Length).Where(i => counts[i] == 1)
        .Select(i => new BrepEdgeId(i)).ToArray();
}
