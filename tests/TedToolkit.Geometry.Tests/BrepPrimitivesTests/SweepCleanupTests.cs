using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SweepCleanupTests
{
    private const string Fixture = "sweep_cleanup";
    private const string Reference = "TEDTOOLKIT_SWEEP_CLEANUP_REFERENCE";
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("ordinary-face", 10.0, 1.0, .02, false)]
    [Arguments("thin-face-small-zone", 10.0, .01, .001, false)]
    [Arguments("thin-face-large-zone", 10.0, .01, .02, false)]
    [Arguments("thin-face-split-edge", 10.0, .01, .02, true)]
    [Arguments("point-sized-face", .01, .01, .02, false)]
    [Arguments("sphere-face", 0.0, 0.0, 1e-5, false)]
    public async Task Should_match_native_boundary_degeneracy(string name, double length, double width, double zone, bool split)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var body = name == "sphere-face" ? BrepPrimitives.CreateSphere(Frame3d.Identity, 2) :
            BrepPrimitives.CreatePlanarFaces(Rectangle(length, width, split));
        await Assert.That(body.IsFaceBoundaryDegenerate(new(0), zone, checkInterior: false)).IsEqualTo(native[0] == 1);
        await Assert.That(body.IsFaceBoundaryDegenerate(new(0), zone)).IsEqualTo(native[1] == 1);
    }

    [Test]
    public async Task Should_keep_a_closed_sphere_whose_only_loops_are_poles()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var support = sphere.GetFace(new(0)).WithLoops([new(0), new(1)]);
        var body = new Brep(sphere.Vertices.ToArray(), [], [new([], new BrepVertexId(0)), new([], new BrepVertexId(1))],
            [support], sphere.Shells.ToArray(), sphere.Regions.ToArray(), sphere.Tolerance);
        await Assert.That(body.IsFaceBoundaryDegenerate(new(0), checkInterior: false)).IsFalse();
    }

    [Test]
    [Arguments("detached-slit")]
    [Arguments("anchored-slit")]
    [Arguments("ordinary-hole")]
    public async Task Should_match_native_slit_deletion_and_retain_the_endpoint_loops(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var boundary = Rectangle(1, 1, split: false);
        var body = BrepPrimitives.CreatePlanarFaces(name == "ordinary-hole"
            ? [.. boundary, new Circle3d(Frame3d.Identity.Translate(new(.5, .5, 0)), .2)] : boundary);
        if (name != "ordinary-hole")
            body = ImprintSlit(body, .5, name == "anchored-slit" ? -1 : .25, name == "anchored-slit" ? .5 : .75);

        var input = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body), validateTopology: true);
        await CheckCounts(input, native, 0);
        var cleaned = input.RemoveIsolatedInnerSlits();
        await CheckCounts(cleaned, native, 4);
        if (name != "detached-slit")
        {
            await Assert.That(cleaned).IsSameReferenceAs(input);
            return;
        }
        await CheckCounts(input, native, 0);

        var pointLoops = cleaned.GetFace(new(0)).Loops.ToArray().Select(id => cleaned.GetLoop(id).Vertex)
            .OfType<BrepVertexId>().Select(id => cleaned.GetVertex(id).Point).OrderBy(point => point.Y).ToArray();
        await Assert.That(pointLoops.Length).IsEqualTo(2);
        await Assert.That(pointLoops[0].OffsetFrom(new(.5, .25, 0)).Length).IsLessThan(1e-10);
        await Assert.That(pointLoops[1].OffsetFrom(new(.5, .75, 0)).Length).IsLessThan(1e-10);
        var record = BrepConverter.ToRecordWithRadialUses(cleaned);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.TessellateAll(record);
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(1d).Within(1e-9);
        await Assert.That(cleaned.RemoveIsolatedInnerSlits()).IsSameReferenceAs(cleaned);
    }

    [Test]
    public async Task Should_preserve_the_radial_references_to_a_hole_after_compacting_a_preceding_slit()
    {
        var planar = BrepPrimitives.CreatePlanarFaces(
            [.. Rectangle(1, 1, split: false), new Circle3d(Frame3d.Identity.Translate(new(.6, .5, 0)), .15)]);
        var cut = ImprintSlit(planar, .2, .25, .75);
        var faces = cut.Faces.ToArray();
        var loops = faces[0].Loops.ToArray();
        await Assert.That(loops.Length).IsEqualTo(3);
        faces[0] = faces[0].WithLoops([loops[0], loops[2], loops[1]]);
        var reordered = new Brep(cut.Vertices.ToArray(), cut.Edges.ToArray(), cut.Loops.ToArray(), faces,
            cut.Shells.ToArray(), cut.Regions.ToArray(), cut.Tolerance);
        var authored = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(reordered), validateTopology: true);
        var cleaned = authored.RemoveIsolatedInnerSlits();
        var record = BrepConverter.ToRecordWithRadialUses(cleaned);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var inner = cleaned.GetFace(new(0)).Loops[1];
        var retained = cleaned.GetLoop(inner).Edges[0].Edge;
        await Assert.That(cleaned.GetRadialEdgeUses(retained).ToArray().Single().LoopIndex).IsEqualTo(1);
        await Assert.That(cleaned.GetSurfaceArea()).IsEqualTo(1 - Math.PI * .15 * .15).Within(1e-7);
    }

    private static async Task CheckCounts(Brep body, double[] native, int index)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[index]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[index + 1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[index + 2]);
        await Assert.That(body.Faces.ToArray().Sum(face => face.Loops.Length)).IsEqualTo((int)native[index + 3]);
    }

    private static Brep ImprintSlit(Brep body, double x, double first, double last) =>
        body.ProjectAndTrim(new LineSegment3d(new(x, first, 1), new(x, last, 1)), Z, new(.25, .5, 0), ProjectedTrimMode.Split);

    private static ICurve3d[] Rectangle(double length, double width, bool split)
    {
        Point3d[] corners = split ? [default, new(length * .4, 0, 0), new(length, 0, 0), new(length, width, 0), new(0, width, 0)]
            : [default, new(length, 0, 0), new(length, width, 0), new(0, width, 0)];
        return [.. corners.Select((point, i) => new LineSegment3d(point, corners[(i + 1) % corners.Length]))];
    }
}
