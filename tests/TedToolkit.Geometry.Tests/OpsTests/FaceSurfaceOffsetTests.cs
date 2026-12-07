using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class FaceSurfaceOffsetTests
{
    [Test]
    [Arguments("offset-top", 5d)]
    [Arguments("offset-corner", 1d)]
    [Arguments("copy-corner", 0d)]
    [Arguments("offset-cylinder", 2d)]
    [Arguments("offset-sphere", 2d)]
    public async Task Should_match_native_offset_topology_and_measures(string name, double distance)
    {
        var (body, ids) = Input(name);
        var source = BrepConverter.ToRecord(body);
        var original = JsonSerializer.Serialize(source);
        var captured = BrepOperations.OffsetSurfacesWithHistory(source, ids, distance, .01);
        var result = captured.Sewn;
        var output = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        var kernel = BrepConverter.ToKernel(output, validateTopology: true);
        var reference = await ReadReference();
        var expected = reference[name];
        await CompareHistory(source, captured, reference[$"history-{name}"], copiedCorner: name == "copy-corner");
        var faceOrigins = captured.History.Faces.Select(face => face.Origins.Single()).ToArray();
        await Assert.That(faceOrigins.Select(origin => origin.Index).Order().SequenceEqual(ids.Select(id => id.Index).Order())).IsTrue();
        await Assert.That(faceOrigins.All(origin => origin.Kind == (distance == 0 ? BrepHistoryFaceOriginKind.Face : BrepHistoryFaceOriginKind.Offset))).IsTrue();
        if (name == "copy-corner")
        {
            var shared = captured.History.Edges.Single(edge => edge.Faces.Length == 2);
            var from = (BrepHistoryEdgeOrigin.Edge)shared.Origins.Single();
            var operand = BrepConverter.ToKernel(source);
            var sides = operand.GetRadialEdgeUses(new(from.EdgeIndex)).ToArray().Select(use => use.Face.Index).Order();
            await Assert.That(sides.SequenceEqual(ids.Select(id => id.Index).Order())).IsTrue();
        }

        await Assert.That(kernel.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(kernel.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.IsClosed).IsEqualTo(expected[3] == 1);
        await Assert.That(kernel.GetSurfaceArea(1e-8)).IsEqualTo(expected[4]).Within(2e-5);
        if (result.IsClosed)
            await Assert.That(kernel.GetVolume(1e-8)).IsEqualTo(expected[5]).Within(6e-5);
        if (name is "offset-cylinder" or "offset-sphere")
        {
            var surface = kernel.GetFace(new(0)).Surface;
            var bounds = surface.ActiveSurfaceBounds;
            var center = name == "offset-sphere" ? default : new Point3d(3, 2, 0);
            foreach (var u in new[] { .13, .5, .81 })
            {
                var point = surface.Evaluate(bounds.U.Evaluate(u), bounds.V.Evaluate(.71));
                var delta = point.OffsetFrom(center);
                var radius = name == "offset-sphere" ? delta.Length : double.Hypot(delta.X, delta.Y);
                await Assert.That(radius).IsEqualTo(12).Within(1e-10);
            }
        }
        else
        {
            var bounds = kernel.GetBounds(modelTolerance: 0);
            await Assert.That(bounds.Min.OffsetFrom(new(expected[6], expected[7], expected[8])).Length).IsLessThan(1e-9);
            await Assert.That(bounds.Max.OffsetFrom(new(expected[9], expected[10], expected[11])).Length).IsLessThan(1e-9);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    [Test]
    [Arguments("smooth-sphere", 2d)]
    [Arguments("inner-cylinder", 1d)]
    [Arguments("inner-cylinder-reversed", 1d)]
    public async Task Should_sew_smooth_offsets_and_follow_the_natural_chart(string name, double distance)
    {
        var smooth = name == "smooth-sphere";
        var body = smooth ? BrepPrimitives.CreateSphereWithoutPoles(Frame3d.Identity, 10, 1e-5) :
            BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 20, 5, 10, 0, 360);
        BrepFaceId[] faces = smooth ? [.. Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))] :
            [FindFace(body, new(5 / Math.Sqrt(2), 5 / Math.Sqrt(2), 10))];
        if (name == "inner-cylinder")
            body = BrepStitcher.FlipFaces(body, faces);
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(body), faces, distance, .01);
        var serialized = JsonSerializer.Serialize(result.Body);
        var output = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(serialized)!, validateTopology: true);
        var native = (await RoundBandRoomTests.Reference())[name];
        await Assert.That(output.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(output.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.IsClosed).IsEqualTo(native[3] == 1);
        const double areaAccuracy = 1e-8;
        var area = output.GetSurfaceArea(areaAccuracy);
        await Assert.That(area).IsEqualTo(native[4]).Within(smooth ? 3e-4 : 1e-5);
        if (smooth)
        {
            var exact = 4 * Math.PI * 144;
            await Assert.That(area).IsEqualTo(exact).Within(areaAccuracy * exact);
            await Assert.That(output.GetVolume(1e-8)).IsEqualTo(native[5]).Within(4e-5);
        }
        else
            await Assert.That(((CylinderFaceLabel)output.GetFace(new(0)).SurfaceLabel!).Radius)
                .IsEqualTo(name == "inner-cylinder" ? 6 : 4).Within(1e-10);
    }

    [Test]
    public async Task Should_refuse_invalid_selection_and_collapsed_radial_offsets()
    {
        var (box, faces) = Input("offset-top");
        var (cylinder, wall) = Input("offset-cylinder");
        var (sphere, all) = Input("offset-sphere");
        var refusals = (await ReadReference())["offset-refusals"];
        await Assert.That(refusals.All(value => value == 1)).IsTrue();
        await Assert.That(() => box.OffsetSurfaces([], 1, .01)).Throws<ArgumentException>();
        await Assert.That(() => box.OffsetSurfaces([faces[0], faces[0]], 1, .01)).Throws<ArgumentException>();
        await Assert.That(() => box.OffsetSurfaces([new(6)], 1, .01)).Throws<ArgumentException>();
        await Assert.That(() => box.OffsetSurfaces(faces, 1, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => cylinder.OffsetSurfaces(wall, -10.5, .01)).Throws<InvalidOperationException>();
        await Assert.That(() => sphere.OffsetSurfaces(all, -10, .01)).Throws<InvalidOperationException>();
    }

    [Test]
    public async Task Should_trace_both_sides_of_a_shared_edge_after_splitting_one_boundary()
    {
        var first = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 4));
        var second = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(4, 1, 0)), 4, 2));
        var source = BrepOperations.Gather([first, second]);
        var result = BrepOperations.StitchWithHistory(source, 1e-6);
        var reference = await ReadReference();
        await CompareHistory(source, result, reference["history-split-stitch"]);
        var expected = reference["split-stitch-measures"];
        await Assert.That(result.Sewn.IsClosed).IsFalse();
        await Assert.That(result.Sewn.OpenEdges.Length).IsEqualTo((int)expected[1]);
        var restored = BrepConverter.ToKernel(result.Sewn.Body, validateTopology: true);
        await Assert.That(restored.GetSurfaceArea(1e-8)).IsEqualTo(expected[0]).Within(1e-9);

        var longEdge = FindVertical(0, 4);
        var shortEdge = FindVertical(1, 3);
        var alongLong = new BrepHistoryEdgeOrigin.Edge(0, longEdge);
        var alongShort = new BrepHistoryEdgeOrigin.Edge(0, shortEdge);
        var pieces = result.History.Edges.Where(edge => edge.Origins.Contains(alongLong)).ToArray();
        await Assert.That(pieces.Length).IsEqualTo(3);
        var joined = pieces.Single(edge => edge.Origins.Length == 2);
        await Assert.That(joined.Origins.Contains(alongShort)).IsTrue();
        await Assert.That(joined.Faces.Length).IsEqualTo(2);
        await Assert.That(JsonSerializer.Serialize(result.Sewn.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Stitch(source, 1e-6).Body));

        int FindVertical(double lower, double upper) => Enumerable.Range(0, source.Edges.Length).Single(index =>
        {
            var edge = source.Edges[index];
            var a = source.Vertices[edge.StartVertex!.Value].Point;
            var b = source.Vertices[edge.EndVertex!.Value].Point;
            return a.X == 4 && b.X == 4 && Math.Min(a.Y, b.Y) == lower && Math.Max(a.Y, b.Y) == upper;
        });
    }

    private static async Task CompareHistory(BrepRecord source, BrepSewHistoryResult captured, double[] expected, bool copiedCorner = false)
    {
        var history = captured.History;
        var body = captured.Sewn.Body;
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var sources = new int[source.Edges.Length];
        foreach (var edge in history.Edges.SelectMany(edge => edge.Origins).OfType<BrepHistoryEdgeOrigin.Edge>())
            sources[edge.EdgeIndex]++;
        var fromFaces = history.Faces.SelectMany(face => face.Origins).ToArray();
        double[] actual = [history.Faces.Length, history.Edges.Length,
            history.Faces.Count(face => face.Change == BrepHistoryChange.Kept),
            history.Faces.Count(face => face.Change == BrepHistoryChange.Split),
            history.Faces.Count(face => face.Change == BrepHistoryChange.Merged),
            fromFaces.Count(origin => origin.Kind == BrepHistoryFaceOriginKind.Face),
            fromFaces.Count(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset), fromFaces.Distinct().Count(),
            history.Faces.Count(face => face.Origins.IsEmpty), history.Edges.Count(edge => edge.Origins.IsEmpty),
            history.Edges.Count(edge => edge.Origins.Length > 1), ..sources.Order().Select(count => (double)count)];
        var differences = new double[actual.Length];
        if (copiedCorner)
        {
            // The pinned zero-offset copy reports one source tag for both faces. The managed copy keeps each selected ID.
            differences[2] = 2;
            differences[3] = -2;
            differences[7] = 1;
        }
        await Assert.That(actual.Length == expected.Length && actual.Zip(expected, (managed, rust) => managed - rust).SequenceEqual(differences)).IsTrue()
            .Because($"expected [{string.Join(", ", expected)}], observed [{string.Join(", ", actual)}]");
    }

    private static (Brep Body, BrepFaceId[] Faces) Input(string name)
    {
        if (name == "offset-cylinder")
            return (BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(3, 2, -1)), 10, 20), [new(0)]);
        if (name == "offset-sphere")
            return (BrepPrimitives.CreateSphere(Frame3d.Identity, 10), [new(0)]);
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var top = FindFace(cube, new(5, 5, 10));
        var side = FindFace(cube, new(5, 0, 5));
        return (cube, name == "offset-top" ? [top] : [top, side]);
    }

    private static BrepFaceId FindFace(Brep body, Point3d point) => new(Enumerable.Range(0, body.Faces.Length)
        .Single(i => body.TryGetFaceParametersAtPoint(new(i), point, 1e-8, out _)));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() => SolidCoreReference.ReadObservations(
        "exact_round_and_face_offsets", "TEDTOOLKIT_EXACT_ROUND_AND_FACE_OFFSETS_REFERENCE");
}
