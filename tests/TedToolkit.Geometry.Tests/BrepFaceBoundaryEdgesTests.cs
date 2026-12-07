namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceBoundaryEdgesTests
{
    /// <summary>Compares distinct loop edges and lamina incidence on a holed sheet and a closed solid.</summary>
    [Test]
    [Arguments("holed-sheet")]
    [Arguments("closed-box")]
    public async Task Should_match_solidcore_boundary_and_lamina_counts(string fixture)
    {
        var body = fixture == "holed-sheet" ? TrimmedFaceSilhouetteTests.HoledBowl() : BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var native = (await CurvatureSampleReference.Read())[$"face-boundary-lamina-{fixture}"];
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var edges = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();

        await Assert.That(faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(faces.Sum(f => body.GetFaceEdgeIds(f).Length)).IsEqualTo((int)native[1]);
        await Assert.That(faces.Sum(f => body.GetFaceEdgeIds(f, outerLoopOnly: true).Length)).IsEqualTo((int)native[2]);
        await Assert.That(faces.Count(body.IsLaminaFace)).IsEqualTo((int)native[3]);
        await Assert.That(faces.Count(body.HasLaminaEdge)).IsEqualTo((int)native[4]);
        await Assert.That(faces.Count(body.HasConsecutiveLaminaEdges)).IsEqualTo((int)native[5]);
        await Assert.That(edges.Count(body.IsLaminaEdge)).IsEqualTo((int)native[6]);
    }

    /// <summary>Finds adjacent free edges across the end of an outer loop with two shared edges.</summary>
    [Test]
    public async Task Should_wrap_from_the_last_edge_to_the_first()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var face = new BrepFaceId(0);
        var loop = box.GetFaceEdgeIds(face, outerLoopOnly: true);
        var faces = new List<BrepFace> { box.GetFace(face) };
        for (var i = 1; i < box.Faces.Length; i++)
        {
            var edges = box.GetFaceEdgeIds(new(i));
            if (edges.Contains(loop[1]) || edges.Contains(loop[2]))
                faces.Add(box.GetFace(new(i)));
        }
        var uses = Enumerable.Range(0, faces.Count).SelectMany(i => new BrepFaceUse[] { new(new(i), false), new(new(i), true) });
        var sheet = new Brep(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), faces.ToArray(),
            [new(new(0), uses.ToArray())], [new(true, [new(0)])]);

        await Assert.That(loop.Select(sheet.IsLaminaEdge).SequenceEqual([true, false, false, true])).IsTrue();
        await Assert.That(sheet.IsLaminaFace(face)).IsFalse();
        await Assert.That(sheet.HasLaminaEdge(face)).IsTrue();
        await Assert.That(sheet.HasConsecutiveLaminaEdges(face)).IsTrue();
    }
}
