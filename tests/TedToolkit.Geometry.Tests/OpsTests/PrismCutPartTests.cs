using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PrismCutPartTests
{
    [Test]
    public async Task Should_match_cylindrical_edge_to_face_membership_and_reject_a_distant_section()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 12);
        var counts = Enumerable.Range(0, cylinder.Edges.Length).Select(i =>
            Enumerable.Range(0, cylinder.Faces.Length).Count(f =>
                cylinder.AreEdgesOnFace(new(f), cylinder, [new(i)], 1e-6))).Order().ToArray();
        var expected = await ReadSolidCore();
        await Assert.That(counts.Select(count => (double)count).SequenceEqual(expected["prism-cut-cylinder-incidence"])).IsTrue();
        await Assert.That(counts.Count(count => count == 2)).IsEqualTo(2);

        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var distant = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(100, 0, 0)), 5, 12);
        var edges = Enumerable.Range(0, distant.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var observed = Enumerable.Range(0, box.Faces.Length).Select(f =>
            box.AreEdgesOnFace(new(f), distant, edges, 1e-6) ? 1d : 0d).ToArray();
        await Assert.That(observed.SequenceEqual(expected["prism-cut-distant"])).IsTrue();
    }

    [Test]
    public async Task Should_classify_a_fragment_by_its_near_and_far_caps_and_section()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var record = BrepConverter.ToRecord(body);
        var section = new BrepEdgeId[] { new(0) };
        var on = Enumerable.Range(0, body.Faces.Length).First(i => body.AreEdgesOnFace(new(i), body, section, 1e-6));
        var off = Enumerable.Range(0, body.Faces.Length).First(i => !body.AreEdgesOnFace(new(i), body, section, 1e-6));
        var query = new PrismCutQuery(default, new(0, 0, 1), 0, 100, 1e-6, 1e-6);
        var expected = (await ReadSolidCore())["prism-cut-classification"];
        PrismCutPart[] results =
        [
            Classify(on, [Cap(0)], section),
            Classify(on, [Cap(5)], section),
            Classify(on, [Cap(0), Cap(100)], section),
            Classify(off, [Cap(0)], section),
            Classify(on, [Cap(0)], []),
            Classify(on, [new(new(1, 1, .5e-6), new(0, 0, -1))], section),
            Classify(on, [Cap(2e-6)], section),
            Classify(body.Faces.Length, [Cap(5)], section),
        ];
        await Assert.That(results.Select(value => (double)value).SequenceEqual(expected)).IsTrue();
        await Assert.That(results[0]).IsEqualTo(PrismCutPart.Kept);

        PrismCutPart Classify(int face, Plane3d[] planes, BrepEdgeId[] selection) =>
            BrepOperations.ClassifyPrismCutPart(record, new(face), record, planes, selection, query);
        static Plane3d Cap(double z) => new(new(1, 1, z), new(0, 0, 1));
    }

    [Test]
    public async Task Should_validate_the_complete_selection_before_classifying_any_edge()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var expected = (await ReadSolidCore())["prism-cut-validation"];
        await Assert.That(expected.AsSpan().SequenceEqual([1d, -1d, -1d, -1d])).IsTrue();
        await Assert.That(box.AreEdgesOnFace(new(0), box, [], 1e-6)).IsTrue();
        await Assert.That(() => box.AreEdgesOnFace(new(box.Faces.Length), box, [], 1e-6)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.AreEdgesOnFace(new(0), box, [new(box.Edges.Length)], 1e-6)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.AreEdgesOnFace(new(0), box, [new(0)], 0)).Throws<ArgumentOutOfRangeException>();
        var face = new BrepFaceId(0);
        var off = Enumerable.Range(0, box.Edges.Length).First(i => !box.AreEdgesOnFace(face, box, [new(i)], 1e-6));
        await Assert.That(() => box.AreEdgesOnFace(face, box, [new(off), new(-1)], 1e-6)).Throws<ArgumentOutOfRangeException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
