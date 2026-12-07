namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("unequal")]
    [Arguments("half-size")]
    [Arguments("room-limited")]
    [Arguments("same-station")]
    [Arguments("certifies-first")]
    [Arguments("blocked")]
    [Arguments("concave")]
    public async Task Should_find_the_same_certifying_setback_scale_as_solidcore(string name)
    {
        var native = await SolidCoreReference.ReadObservations("setback_scale", "TEDTOOLKIT_SETBACK_SCALE_REFERENCE");
        var (faces, edges) = ReadScaleCorner(name);
        var (setbacks, maximum, solveBudget) = name switch
        {
            "unequal" => (new[] { 4.5, 4.75, 6d }, null, 34),
            "half-size" or "concave" => (new[] { 2.25, 2.375, 3d }, null, 34),
            "room-limited" => (new[] { 4.5, 4.75, 4.5 }, new[] { 20d, 20d, 4.5 }, 38),
            "same-station" => (new[] { 4.25, 4.25, 4.25 }, null, 60),
            "certifies-first" => (new[] { 8d, 8d, 8d }, null, 3),
            "blocked" => (new[] { 4.5, 4.75, 6d }, new[] { 4.5, 4.75, 6d }, 9),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };

        var search = SetbackScale.Find(faces, edges, setbacks, maximum);
        var expected = native[name];
        await Assert.That(search.Scale).IsEqualTo(expected[0]);
        await Assert.That(search.Attempts).IsEqualTo((int)expected[1]);
        await Assert.That(search.Scale == 0).IsEqualTo(expected[6] != 0);
        await Assert.That(search.Work.Solves).IsGreaterThanOrEqualTo(search.Attempts);
        await Assert.That(search.Work.Solves).IsLessThanOrEqualTo(solveBudget);
        await Assert.That(search.Work.RowsBuilt).IsGreaterThan(0L);
        await Assert.That(search.Work.RowsBuilt).IsLessThanOrEqualTo(12_000_000L);
        await Assert.That(search.Work.PeakRowsHeld).IsLessThanOrEqualTo(16_000);
        await Assert.That(search.Work.Steps).IsGreaterThanOrEqualTo((long)search.Work.Solves);
        await Assert.That(search.Work.Steps).IsLessThanOrEqualTo(25_000L);
        if (name == "certifies-first")
        {
            await Assert.That(search.Work.RowsBuilt).IsLessThanOrEqualTo(10_000L);
            await Assert.That(search.Work.PeakRowsHeld).IsLessThanOrEqualTo(2_000);
            await Assert.That(search.Work.Steps).IsLessThanOrEqualTo(32L);
        }
        if (name == "room-limited")
        {
            var fitted = SetbackScale.At(setbacks, search.Scale, maximum);
            await Assert.That(fitted[0]).IsEqualTo(4.707).Within(1e-14);
            await Assert.That(fitted[1]).IsEqualTo(4.9685).Within(1e-14);
            await Assert.That(fitted[2]).IsEqualTo(4.5);
        }
    }

    [Test]
    public async Task Should_certify_the_selected_grid_point_and_reject_its_predecessor()
    {
        var native = await SolidCoreReference.ReadObservations("setback_scale", "TEDTOOLKIT_SETBACK_SCALE_REFERENCE");
        var (faces, edges) = ReadScaleCorner("unequal");
        double[] setbacks = [4.5, 4.75, 6];
        var scale = native["unequal"][0];
        var selected = SetbackScale.At(setbacks, scale, null);
        var previous = SetbackScale.At(setbacks, scale - .001, null);
        await Assert.That(SetbackScale.Find(faces, edges, selected, selected).Scale).IsEqualTo(1d);
        await Assert.That(SetbackScale.Find(faces, edges, previous, previous).Scale).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_insert_an_automatic_planar_setback_like_solidcore()
    {
        var native = await SolidCoreReference.ReadObservations("setback_scale", "TEDTOOLKIT_SETBACK_SCALE_REFERENCE");
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(body, [2, 3, 4], out var corner);
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(body, corner, selected, out var inserted)).IsTrue();
        await Assert.That(inserted!.IsManifoldSolid).IsTrue();
        var expected = native["executive"];
        await Assert.That(inserted.Vertices.Length).IsEqualTo((int)expected[3]);
        await Assert.That(inserted.Edges.Length).IsEqualTo((int)expected[4]);
        await Assert.That(inserted.Faces.Length).IsEqualTo((int)expected[5]);

        var label = (SetbackCornerFaceLabel)inserted.Faces[body.Faces.Length].SurfaceLabel!;
        var rounds = label.Fill.Rounds.ToArray();
        await Assert.That(rounds.Length).IsEqualTo(3);
        for (var i = 0; i < rounds.Length; i++)
        {
            var round = rounds[i];
            var (start, end) = round.Surface.DomainV;
            var point = round.Surface.Evaluate(round.End, double.Lerp(start, end, .5));
            await Assert.That(point.OffsetFrom(default).Dot(Axes[i])).IsEqualTo(expected[i]).Within(3e-8);
        }
    }

    private static (SetbackFace[] Faces, SetbackEdge[] Edges) ReadScaleCorner(string name)
    {
        Vector3d[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        double[] radii = name switch
        {
            "half-size" or "concave" => [1, 1.5, 2],
            "certifies-first" => [5, 5, 5],
            _ => [2, 3, 4],
        };
        var faces = new SetbackFace[3];
        var edges = new SetbackEdge[3];
        for (var i = 0; i < 3; i++)
        {
            var f = (i + 1) % 3;
            var g = (i + 2) % 3;
            faces[i] = new(new PlanarSurface3d(default, axes[f], axes[g]), axes[i].Scale(name == "concave" ? 1 : -1));
            edges[i] = new(axes[i], radii[i], f, g);
        }
        return (faces, edges);
    }
}
