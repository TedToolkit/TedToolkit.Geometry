using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tests.BrepConverterTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class RemoveFacesTests
{
    /// <summary>Checks either side of a trimmed sheet can be retained with exactly its own trims.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_keep_the_other_region_of_a_trimmed_sheet(bool keepInner)
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20);
        var cutters = SplitFaceByCurvesTests.Square(0).Select(line => CurveConverter.ToRecord(line)).ToArray();
        var cut = BrepOperations.SplitFaceByCurves(BrepConverter.ToRecord(sheet), new(0), cutters)!.Value;
        var remove = cut.Regions.Single(region =>
            (region.Interior.X is > 5 and < 15 && region.Interior.Y is > 5 and < 15) != keepInner).Face;
        var body = BrepConverter.ToKernel(BrepOperations.RemoveFaces(cut.Body, [remove]), validateTopology: true);
        var native = (await CurvatureSampleReference.Read())[keepInner ? "trim-remove-inner" : "trim-remove-outer"];
        await CheckMeasures(body, native);
        await Assert.That(body.GetFace(new(0)).Loops.Length).IsEqualTo(keepInner ? 1 : 2);
        await Assert.That(cut.Body.Faces.Length).IsEqualTo(2);
    }

    /// <summary>Checks the open cube retains its adjacent face uses and leaves no material region.</summary>
    [Test]
    public async Task Should_open_the_removed_face_into_the_exterior_region()
    {
        var solid = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var source = BrepConverter.ToRecord(solid);
        var body = BrepConverter.ToKernel(BrepOperations.RemoveFaces(source, [new(0)]), validateTopology: true);
        var native = (await CurvatureSampleReference.Read())["trim-remove-box"];
        await CheckMeasures(body, native);
        await Assert.That(body.Regions.Length).IsEqualTo(1);
        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.Faces.Length).IsEqualTo(6);
    }

    /// <summary>Checks an untouched solid retains its material region when a disconnected solid is opened.</summary>
    [Test]
    public async Task Should_preserve_a_separate_closed_component()
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(8, 0, 0)), 2, 2, 2);
        var compound = Brep.Boolean(first, second, BrepBooleanOperation.Union);
        var id = compound.ClassifyPoint(new(1, 1, 2)).Boundary!.Value.Face!.Value;
        var opened = compound.RemoveFaces([id]);
        await CheckMeasures(opened, [11, 24, 16, 44]);
        await Assert.That(opened.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    /// <summary>Checks removal of the primary face use preserves the authored cyclic order of the remaining sheets.</summary>
    [Test]
    public async Task Should_reanchor_the_remaining_radial_cycle()
    {
        var sheet = RadialTopologyTests.JoinedSheets([new(1, 0), new(0, 1), new(-1, 0), new(0, 1), new(0, -1)]);
        var spine = sheet.Edges[0] with { Uses = [new(0, 0, 0, false), new(3, 0, 0, false), new(1, 0, 0, false),
            new(2, 0, 0, false), new(4, 0, 0, false)] };
        sheet = sheet with { Edges = sheet.Edges.SetItem(0, spine) };
        var result = BrepOperations.RemoveFaces(sheet, [new(0)]);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var native = (await CurvatureSampleReference.Read())["trim-remove-radial"];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        var faces = body.GetRadialEdgeUses(new(0)).ToArray().Select(use => (double)use.Face.Index + 1);
        await Assert.That(faces.SequenceEqual(native.Skip(3))).IsTrue();
        await Assert.That(sheet.Edges[0].Uses!.Value.Length).IsEqualTo(5);
    }

    /// <summary>Checks portable record face selection rejects the same invalid requests as Rust.</summary>
    [Test]
    public async Task Should_reject_invalid_removal_requests()
    {
        var body = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20));
        var native = (await CurvatureSampleReference.Read())["trim-remove-invalid"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        await Assert.That(() => BrepOperations.RemoveFaces(body, [])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.RemoveFaces(body, [new(0), new(0)])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.RemoveFaces(body, [new(1)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.RemoveFaces(body, [new(0)])).Throws<InvalidOperationException>();
    }

    internal static async Task CheckMeasures(Brep body, double[] expected)
    {
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(expected[3]).Within(1e-6);
    }
}
