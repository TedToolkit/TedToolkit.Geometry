using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class FaceSqueezeTests
{
    private const string Fixture = "face_squeeze";
    private const string Reference = "TEDTOOLKIT_FACE_SQUEEZE_REFERENCE";

    [Test]
    [Arguments("isolated-thin", .01, false)]
    [Arguments("isolated-split", .01, true)]
    [Arguments("isolated-wide", 1.0, false)]
    [Arguments("thin-box-base", .01, false)]
    [Arguments("ordinary-box-base", 1.0, false)]
    public async Task Should_match_the_native_face_squeeze_and_edit_lists(string name, double width, bool split)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        await Assert.That(native[0]).IsEqualTo(1);
        var box = name.EndsWith("-base", StringComparison.Ordinal);
        var source = box ? BrepPrimitives.CreateBox(Frame3d.Identity, 4, width, 2) :
            BrepPrimitives.CreatePlanarFaces(Profile(width, split));
        var selected = box
            ? Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            {
                var bounds = source.GetFaceBounds(id, modelTolerance: 0);
                return Math.Abs(bounds.Min.Z) < 1e-10 && Math.Abs(bounds.Max.Z) < 1e-10;
            })
            : new BrepFaceId(0);
        var result = source.SqueezeFace(selected, .05);
        var body = result.Body;
        await Assert.That(source.Faces.Length).IsEqualTo(box ? 6 : 1);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Shells.ToArray().Sum(shell => shell.WireEdges.Length)).IsEqualTo((int)native[4]);
        await Assert.That(result.DeletedVertices.Length).IsEqualTo((int)native[5]);
        await Assert.That(result.DeletedEdges.Length).IsEqualTo((int)native[6]);
        await Assert.That(result.NewEdges.Length).IsEqualTo((int)native[7]);
        var points = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        for (var i = 8; i < native.Length; i += 3)
        {
            Point3d target = new(native[i], native[i + 1], native[i + 2]);
            var match = points.FindIndex(point => point.OffsetFrom(target).Length < 1e-10);
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"native point {target}");
            points.RemoveAt(match);
        }
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.Edges.Length).IsEqualTo(body.Edges.Length);
        if (name == "ordinary-box-base")
        {
            var mesh = BrepTessellator.TessellateAll(record);
            await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(24).Within(1e-8);
        }
    }

    [Test]
    public async Task Should_keep_a_bounded_wire_for_the_native_short_curved_pair()
    {
        var (input, observations) = await SolidCoreReference.ReadRecord(Fixture, Reference, "two-short-arcs-input");
        var native = observations["two-short-arcs"];
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(input), validateTopology: true);
        var result = source.SqueezeFace(new(0), .05);
        var body = result.Body;
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Shells.ToArray().Sum(shell => shell.WireEdges.Length)).IsEqualTo((int)native[4]);
        await Assert.That(result.DeletedVertices.Length).IsEqualTo(source.Vertices.Length - body.Vertices.Length);
        await Assert.That(result.DeletedEdges.Length).IsEqualTo(source.Edges.Length - body.Edges.Length);
        var edge = body.Edges[0];
        await Assert.That(edge.StartVertex.HasValue && edge.EndVertex.HasValue).IsTrue();
        for (var i = 8; i < native.Length; i += 3)
        {
            Point3d point = new(native[i], native[i + 1], native[i + 2]);
            var drop = edge.Curve.DropPoint(point, new(InitialParameter: edge.Interval.Midpoint), edge.Interval).Solution;
            await Assert.That(drop.HasValue).IsTrue();
            await Assert.That(drop!.Value.Distance).IsLessThan(.05);
        }
        BrepConverter.ToRecordWithRadialUses(body).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_regularize_only_selected_degenerate_faces_and_keep_unrelated_radial_uses()
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))["regularized-selected"];
        var panels = Enumerable.Range(0, 4).Select(i => BrepPrimitives.CreatePlanarFaces(Profile(i == 3 ? 1 : .01, false))
            .Translate(new(i * 6, 0, 0))).ToArray();
        var source = BrepStitcher.Compose(panels).WithTolerance(.05);
        var authored = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(source), validateTopology: true);
        var regularized = authored.RegularizeTranslatedSweep([new(0), new(2), new(3), new(0)]);
        await Assert.That(authored.Faces.Length - regularized.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(regularized.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(regularized.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(regularized.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(regularized.Shells.ToArray().Sum(shell => shell.WireEdges.Length)).IsEqualTo((int)native[4]);

        var remaining = Enumerable.Range(0, regularized.Faces.Length)
            .Select(i => regularized.GetFaceBounds(new(i), modelTolerance: 0).Min.X).Order().ToArray();
        await Assert.That(remaining.SequenceEqual([6d, 18d])).IsTrue();
        var edge = regularized.GetLoop(regularized.GetFace(new(0)).Loops[0]).Edges[0].Edge;
        await Assert.That(regularized.GetAuthoredRadialUses(edge.Index)).IsNotNull();
        BrepConverter.ToRecordWithRadialUses(regularized).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_regularize_isolated_inner_slits_without_a_face_squeeze()
    {
        var source = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var cut = source.ProjectAndTrim(new LineSegment3d(new(.5, .25, 1), new(.5, .75, 1)),
            new(0, 0, 1), new(.2, .5, 0), ProjectedTrimMode.Split);
        var body = cut.RegularizeTranslatedSweep([]);
        await Assert.That(body.Faces.Length).IsEqualTo(1);
        await Assert.That(body.Edges.Length).IsEqualTo(4);
        await Assert.That(body.GetFace(new(0)).Loops.Length).IsEqualTo(3);
    }

    private static ICurve3d[] Profile(double width, bool split)
    {
        Point3d[] corners = split ? [default, new(1.5, 0, 0), new(4, 0, 0), new(4, width, 0), new(0, width, 0)]
            : [default, new(4, 0, 0), new(4, width, 0), new(0, width, 0)];
        return [.. corners.Select((point, i) => new LineSegment3d(point, corners[(i + 1) % corners.Length]))];
    }

}
