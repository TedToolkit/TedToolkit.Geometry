using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    private static async Task CheckPartitionHistory(Brep source, BrepHistoryResult result, BrepFaceId[] selected, double[] native)
    {
        var history = result.History;
        history.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var selectedFaces = selected.Select(face => face.Index).ToHashSet();
        var merged = history.Faces.Where(face => face.Change == BrepHistoryChange.Merged).SelectMany(face => face.Origins).ToArray();
        var originalFaces = history.Faces.SelectMany(face => face.Origins).Order();
        await Assert.That(originalFaces.SequenceEqual(Enumerable.Range(0, source.Faces.Length)
            .Select(i => BrepHistoryFaceOrigin.Face(0, i)))).IsTrue();
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Kept) + merged.Count(origin => !selectedFaces.Contains(origin.Index)))
            .IsEqualTo((int)native[3]);
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Modified) + merged.Count(origin => selectedFaces.Contains(origin.Index)))
            .IsEqualTo((int)native[4]);
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated && face.Origins.IsEmpty)).IsEqualTo((int)native[7]);
        await Assert.That(history.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo((int)native[8]);
        await Assert.That((int)native[1] - history.Faces.Length)
            .IsEqualTo(history.Faces.Where(face => face.Change == BrepHistoryChange.Merged).Sum(face => face.Origins.Length - 1));

        var bySource = history.Edges.SelectMany(edge => edge.Origins.OfType<BrepHistoryEdgeOrigin.Edge>().Select(origin => (origin.EdgeIndex, Edge: edge)))
            .ToLookup(entry => entry.EdgeIndex, entry => entry.Edge);
        var sourceEdgeCount = source.Edges.Length;
        var omitted = (int)native[2] - history.Edges.Length;
        var normalized = native[9..].Select(value => (int)value).ToArray();
        // The native move can keep a coplanar partition until cleanup. That seam then disappears.
        await Assert.That(normalized.Count(count => count == 1)).IsGreaterThanOrEqualTo(omitted);
        Array.Clear(normalized, 0, omitted);
        await Assert.That(Enumerable.Range(0, sourceEdgeCount).Select(i => bySource[i].Count()).Order().SequenceEqual(normalized)).IsTrue();
        for (var i = 0; i < sourceEdgeCount; i++)
        {
            var rimPair = bySource[i].ToArray();
            if (rimPair.Length != 2)
                continue;
            var wall = rimPair[0].Faces.Intersect(rimPair[1].Faces).Single();
            await Assert.That(history.Faces[wall].Change).IsEqualTo(BrepHistoryChange.Generated);
            var capOrigins = rimPair.SelectMany(edge => edge.Faces.Where(face => face != wall))
                .SelectMany(face => history.Faces[face].Origins).Select(origin => origin.Index).ToHashSet();
            var adjacent = source.GetRadialEdgeUses(new(i)).ToArray().Select(use => use.Face.Index);
            await Assert.That(adjacent.All(capOrigins.Contains)).IsTrue();
        }
    }
}
