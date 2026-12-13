// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intersect_insert_relate in boolean/merge/p3.rs and shared fragment selection in p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static (Brep First, Brep Second, bool[] KeepSecond, (BrepVertexId First, BrepVertexId Second)[] PointPairs,
        (BrepFaceId[] First, BrepFaceId[] Second)? FaceSources) ImprintPiecewiseOperands(Brep first, Brep second,
        bool mergeAsSheets, double zone, CancellationToken cancellationToken, bool includeFaceSources)
    {
        if (BrepStitcher.ImprintPlanarBooleanPair(first, second, cancellationToken,
                imprintCoincidentContributors: mergeAsSheets) is { } planar)
            return (planar.First.Body, planar.Second.Body,
                BrepStitcher.SelectUniquePlanarFragments(planar.First.Body, planar.Second, cancellationToken,
                    includeEarlierContributors: mergeAsSheets), [], includeFaceSources
                    ? (planar.First.Fragments.Select(static fragment => fragment.Source).ToArray(),
                        planar.Second.Fragments.Select(static fragment => fragment.Source).ToArray())
                    : null);

        var contacts = ProtoTopologyManager.IntersectBodyFaces(first, second, zone, cancellationToken);
        var graph = contacts.Topology;
        var sections = contacts.Edges.AsSpan();
        var (left, right) = graph.ImprintFaceSections(contacts.First, contacts.Second, sections, cancellationToken);
        var keep = Enumerable.Repeat(true, right.Body._faces.Length).ToArray();
        foreach (var relation in contacts.CoincidentFaces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = graph.GetCoincidentFace(relation, first: true);
            var receiver = graph.GetCoincidentFace(relation, first: false);
            var surface = source.Body.GetFace(source.Face).Surface;
            var fragments = right.FaceDescendants.TryGetValue(receiver.Face, out var cut) ? cut : [receiver.Face];
            foreach (var fragment in fragments)
            {
                if (!keep[fragment.Index])
                    continue;
                if (!right.Body.TryGetFaceInteriorPoint(fragment, out var sample))
                    throw new InvalidOperationException("A potentially coincident fragment has no interior witness.");
                if (surface.TryDropPoint(sample.Point, out var drop, mode: SurfacePointDropMode.OnSurface, distanceTolerance: zone) &&
                    source.Body.ClassifyFaceUv(source.Face, drop.Parameters, zone).Location == BrepFacePointLocation.Interior)
                    keep[fragment.Index] = false;
            }
        }
        var isolated = contacts.IsolatedVertices.ToHashSet();
        var pointPairs = new HashSet<(BrepVertexId, BrepVertexId)>();
        foreach (var (key, vertex) in left.Vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!key.IsSecond && isolated.Contains(key.Vertex) &&
                right.Vertices.TryGetValue(key with { IsSecond = true }, out var mate))
                pointPairs.Add((vertex, mate));
        }
        return (left.Body, right.Body, keep, [.. pointPairs], includeFaceSources
            ? (ReadPiecewiseFaceSources(contacts.First, left), ReadPiecewiseFaceSources(contacts.Second, right))
            : null);
    }

    private static BrepFaceId[] ReadPiecewiseFaceSources(Brep input, ProtoFaceSectionImprint imprint)
    {
        var sources = new BrepFaceId[imprint.Body._faces.Length];
        for (var index = 0; index < sources.Length; index++)
            sources[index] = new(index < input._faces.Length ? index : -1);
        foreach (var (source, descendants) in imprint.FaceDescendants)
            foreach (var descendant in descendants)
                sources[descendant.Index] = source;
        if (sources.Any(source => (uint)source.Index >= (uint)input._faces.Length))
            throw new InvalidOperationException("An imprinted face has no source in its piecewise operand.");
        return sources;
    }
}
