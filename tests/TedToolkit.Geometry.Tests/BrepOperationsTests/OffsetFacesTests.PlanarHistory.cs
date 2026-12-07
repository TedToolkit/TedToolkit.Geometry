using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    [Test]
    [Arguments("left-up", "left", 1d)]
    [Arguments("left-down", "left", -1d)]
    [Arguments("right-up", "right", 1d)]
    [Arguments("small-left-up", "left", 2d)]
    [Arguments("interior-up", "interior", 1.5)]
    [Arguments("interior-down", "interior", -1.5)]
    [Arguments("adjacent-up", "adjacent", 1d)]
    [Arguments("disjoint-down", "disjoint", -1d)]
    [Arguments("both-up", "both", 1d)]
    public async Task Should_match_each_planar_move_origin_after_native_cleanup(string scenario, string selection, double distance)
    {
        const string fixture = "coplanar_face_steps";
        const string variable = "TEDTOOLKIT_COPLANAR_FACE_STEPS_REFERENCE";
        var (input, native) = await SolidCoreReference.ReadRecord(fixture, variable, $"{scenario}-stock");
        var (output, _) = await SolidCoreReference.ReadRecord(fixture, variable, $"{scenario}-cleaned");
        var source = SolidCoreBrepReference.Read(input);
        var expected = BrepConverter.ToKernel(SolidCoreBrepReference.Read(output));
        var small = scenario == "small-left-up";
        var selected = SelectPlanarStep(BrepConverter.ToKernel(source), selection, small ? 10 : 20, small ? 40 : 60, small ? 20 : 30);
        await CheckLocalMoveOrigins(scenario, source, expected, selected, distance, native[scenario][5],
            native[$"normalized-origins-{scenario}"]);
    }

    private static async Task CheckLocalMoveOrigins(string scenario, BrepRecord source, Brep expected, BrepFaceId[] selected,
        double distance, double expectedVolume, double[] encoded)
    {
        var before = JsonSerializer.Serialize(source);
        var moved = BrepOperations.OffsetFacesWithHistory(source, selected, distance);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(moved.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.OffsetFaces(source, selected, distance)));
        moved.History.ValidateCounts(new(moved.Body.Faces.Length, moved.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var actual = BrepConverter.ToKernel(moved.Body);
        await Assert.That(actual.Faces.Length).IsEqualTo(expected.Faces.Length);
        await Assert.That(actual.Edges.Length).IsEqualTo(expected.Edges.Length);
        await Assert.That(actual.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-5);
        var cursor = 0;
        var selectedIds = selected.Select(id => id.Index).ToHashSet();
        var faceMap = new int[expected.Faces.Length];
        for (var i = 0; i < expected.Faces.Length; i++)
        {
            var vertices = FaceCorners(expected, i);
            var matches = Enumerable.Range(0, actual.Faces.Length).Where(j => SameCorners(vertices, FaceCorners(actual, j))).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"face {i} {FormatCorners(vertices)} among " +
                string.Join(" / ", Enumerable.Range(0, actual.Faces.Length).Select(j => FormatCorners(FaceCorners(actual, j)))));
            var match = matches[0];
            faceMap[i] = match;
            var tags = ReadTags();
            var entry = moved.History.Faces[match];
            var origins = entry.Origins.Select(origin => origin.Index).ToArray();
            await Assert.That(origins.SequenceEqual(tags)).IsTrue()
                .Because($"{scenario} face {i}: expected [{string.Join(", ", tags)}], found [{string.Join(", ", origins)}]");
            var change = tags.Length switch
            {
                0 => BrepHistoryChange.Generated,
                > 1 => BrepHistoryChange.Merged,
                _ => selectedIds.Contains(tags[0]) ? BrepHistoryChange.Modified : BrepHistoryChange.Kept,
            };
            await Assert.That(entry.Change).IsEqualTo(change);
        }
        for (var i = 0; i < expected.Edges.Length; i++)
        {
            var ends = EdgeCorners(expected, i);
            var matches = Enumerable.Range(0, actual.Edges.Length).Where(j => SameCorners(ends, EdgeCorners(actual, j))).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"{scenario} edge {i} {FormatCorners(ends)}");
            var expectedSides = expected.GetRadialEdgeUses(new(i)).ToArray().Select(use => faceMap[use.Face.Index]).Order();
            var actualSides = actual.GetRadialEdgeUses(new(matches[0])).ToArray().Select(use => use.Face.Index).Order();
            await Assert.That(actualSides.SequenceEqual(expectedSides)).IsTrue();
            var tags = ReadTags();
            var origins = moved.History.Edges[matches[0]].Origins.OfType<BrepHistoryEdgeOrigin.Edge>().Select(origin => origin.EdgeIndex).ToArray();
            await Assert.That(origins.SequenceEqual(tags)).IsTrue()
                .Because($"{scenario} edge {i}: expected [{string.Join(", ", tags)}], found [{string.Join(", ", origins)}]");
        }
        await Assert.That(cursor).IsEqualTo(encoded.Length);

        int[] ReadTags()
        {
            var count = (int)encoded[cursor++];
            var tags = encoded[cursor..(cursor + count)].Select(value => (int)value).Order().ToArray();
            cursor += count;
            return tags;
        }

        static Point3d[] FaceCorners(Brep body, int face) => body.Faces[face].Loops.ToArray()
            .SelectMany(loop => body.GetLoop(loop).Edges.ToArray()).SelectMany(use => EdgeCorners(body, use.Edge.Index)).Distinct().ToArray();

        static Point3d[] EdgeCorners(Brep body, int edge)
        {
            var geometry = body.Edges[edge];
            return [body.GetVertex(geometry.StartVertex!.Value).Point, body.GetVertex(geometry.EndVertex!.Value).Point];
        }

        static bool SameCorners(Point3d[] first, Point3d[] second) => first.Length == second.Length &&
            first.All(point => second.Any(other => point.OffsetFrom(other).Length < 1e-8)) &&
            second.All(point => first.Any(other => point.OffsetFrom(other).Length < 1e-8));

        static string FormatCorners(Point3d[] points) => string.Join(" ", points.Select(point => $"({point.X:G17},{point.Y:G17},{point.Z:G17})"));
    }
}
