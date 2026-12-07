using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepPeriodicFaceSeamTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("centered", 0, 0, 0)]
    [Arguments("translated", 12, -8, 4)]
    public async Task Should_add_both_missing_seams_and_keep_the_native_vertex_loop(string fixture, int x, int y, int z)
    {
        var native = (await CurvatureSampleReference.Read())[$"periodic-face-seams-{fixture}"];
        var source = PointLoopTorus(new(x, y, z), atSeam: false);

        var added = source.TryAddDoublyPeriodicFaceSeams(Face, out var cut);

        await Assert.That(added).IsTrue();
        await Assert.That(cut.Faces.Length - source.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[3]);
        var face = cut.GetFace(Face);
        await Assert.That(face.Loops.Length).IsEqualTo((int)native[4]);
        await Assert.That(face.Loops[1]).IsEqualTo(source.GetFace(Face).Loops[0]);
        await Assert.That(cut.GetLoop(face.Loops[1]).Vertex).IsEqualTo(new BrepVertexId(0));
        await Assert.That(cut.GetVertex(new(0)).Point).IsEqualTo(source.GetVertex(new(0)).Point);
        await Assert.That(cut.GetFaceLoopUvOrientation(Face, face.Loops[0])).IsEqualTo(BrepLoopOrientation.Counterclockwise);
        await Assert.That(source.Edges.Length).IsEqualTo(0);

        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        for (var edgeIndex = 0; edgeIndex < restored.Edges.Length; edgeIndex++)
        {
            var edge = new BrepEdgeId(edgeIndex);
            var uses = restored.GetRadialEdgeUses(edge).ToArray();
            await Assert.That(uses.Length).IsEqualTo((int)native[5 + edgeIndex]);
            await Assert.That(uses.All(use => use.Face == Face && use.LoopIndex == 0)).IsTrue();
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        }
    }

    [Test]
    public async Task Should_add_seams_to_an_untrimmed_face_loaded_from_record()
    {
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 5, 1);
        var implicitPerimeter = new Brep([], [], [], [torus.GetFace(Face).WithLoops([])], torus.Shells.ToArray(),
            torus.Regions.ToArray());
        var body = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(implicitPerimeter));

        var added = body.TryAddDoublyPeriodicFaceSeams(Face, out var cut);

        await Assert.That(added).IsTrue();
        await Assert.That(cut.GetFace(Face).Loops.Length).IsEqualTo(1);
        await Assert.That(cut.IsManifoldSolid).IsTrue();
        BrepConverter.ToRecordWithRadialUses(cut).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_leave_existing_seams_and_unsupported_point_locations_untouched()
    {
        var alreadyCut = BrepPrimitives.CreateTorus(Frame3d.Identity, 5, 1);
        var onSeam = PointLoopTorus(default, atSeam: true);
        var plane = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new Bounds2d(0, 0, 1, 1));
        foreach (var source in new[] { alreadyCut, onSeam, plane })
        {
            var added = source.TryAddDoublyPeriodicFaceSeams(Face, out var result);

            await Assert.That(added).IsFalse();
            await Assert.That(ReferenceEquals(result, source)).IsTrue();
        }
    }

    internal static Brep PointLoopTorus(Vector3d translation, bool atSeam)
    {
        var model = BrepPrimitives.CreateTorus(Frame3d.Identity.Translate(translation), 5, 1);
        var face = model.GetFace(Face);
        var surface = face.Surface;
        var point = atSeam
            ? surface.Evaluate(surface.DomainU.Start, surface.DomainV.Start)
            : new Point3d(translation.X, translation.Y + 5, translation.Z + 1);
        return new([new(point)], [], [new(Array.Empty<BrepTrim>(), new BrepVertexId(0))], [face.WithLoops([new(0)])],
            model.Shells.ToArray(), model.Regions.ToArray());
    }
}
