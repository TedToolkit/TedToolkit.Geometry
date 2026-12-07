namespace TedToolkit.Geometry.Tests;

internal sealed class FaceSelectionTests
{
    [Test]
    [Arguments("box-top", .25, .70, 1, 0)]
    [Arguments("box-top-offset", .25, .70, 3, 2)]
    [Arguments("box-side", -.2, .4, .55, .2)]
    [Arguments("box-edge", 1.2, .4, 1.3, .3605551275463989)]
    [Arguments("box-corner", 1.2, 1.3, 1.4, .5385164807134504)]
    public async Task Should_select_a_nearest_face_from_the_native_boundary_distance_band(string name,
        double x, double y, double z, double distance)
    {
        var row = (await Native())[name];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var target = new Point3d(x, y, z);
        var face = box.FindFace(target);
        await Assert.That(face.HasValue).IsEqualTo(row[0] == 1);
        var hit = box.ClosestPointOnFace(face!.Value, target)!.Value;
        await Assert.That(hit.Distance).IsEqualTo(distance).Within(1e-12);
        if (name is "box-edge" or "box-corner")
        {
            // Tied face selection follows the snapshot's face order.
            var repeated = box.FindFace(target);
            await Assert.That(repeated).IsEqualTo(face);
            await Assert.That(hit.Point.OffsetFrom(new(1, Math.Min(1, y), 1)).Length).IsLessThan(1e-12);
        }
        else
            await AssertCenter(box, face.Value, row);
    }

    [Test]
    [Arguments("vertex-narrow", .001)]
    [Arguments("vertex-wide", .04)]
    public async Task Should_measure_the_face_band_from_a_closer_isolated_vertex(string name, double band)
    {
        var row = (await Native())[name];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var target = new Point3d(.4, .6, 1.03);
        var isolated = new BrepVertexId(box.Vertices.Length);
        var vertices = box.Vertices.ToArray().Append(new(target)).ToArray();
        var region = new BrepRegionId(0);
        var shells = box.Shells.ToArray().Append(new BrepShell(region, [], null, isolated)).ToArray();
        var body = new Brep(vertices, box.Edges.ToArray(), box.Loops.ToArray(), box.Faces.ToArray(), shells, box.Regions.ToArray());
        var face = body.FindFace(target, band);
        await Assert.That(face.HasValue).IsEqualTo(row[0] == 1);
        if (face is { } id)
            await AssertCenter(body, id, row);
    }

    [Test]
    [Arguments("holed-interior", .25, .3, .001)]
    [Arguments("holed-cutout", .5, .5, .001)]
    [Arguments("holed-wide-band", .5, .5, .2)]
    public async Task Should_classify_the_projected_witness_against_inner_trims(string name, double u, double v, double band)
    {
        var row = (await Native())[name];
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var target = body.Faces[0].Surface.Evaluate(u, v);
        var face = body.FindFace(target, band);
        await Assert.That(face.HasValue).IsEqualTo(row[0] == 1);
        if (face is { } id)
            await AssertCenter(body, id, row);
    }

    [Test]
    public async Task Should_handle_an_empty_snapshot_and_validate_the_query()
    {
        var row = (await Native())["empty"];
        var body = new Brep([], [], [], [], [], []);
        await Assert.That(body.FindFace(default).HasValue).IsEqualTo(row[0] == 1);
        await Assert.That(() => body.FindFace(new(0, double.NaN, 0))).Throws<ArgumentException>();
        await Assert.That(() => body.FindFace(default, -.1)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task AssertCenter(Brep body, BrepFaceId id, double[] row)
    {
        var surface = body.GetFace(id).Surface;
        var uv = surface.ActiveSurfaceBounds.Evaluate(.5, .5);
        await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(new(row[1], row[2], row[3])).Length).IsLessThan(1e-12);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("face_selection", "TEDTOOLKIT_FACE_SELECTION_REFERENCE");
}
