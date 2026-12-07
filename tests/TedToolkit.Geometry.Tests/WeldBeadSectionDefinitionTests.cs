using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadSectionDefinitionTests
{
    [Test]
    public async Task Should_rebuild_and_certify_a_moved_rounded_end_through_its_portable_definition()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var leader = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var span = new ParameterInterval(-.3, .6);
        var madeFrame = Frame3d.TryCreate(new(2, 1, -4), new(0, 1, 0), new(-1, 0, 0), out var frame);
        await Assert.That(madeFrame).IsTrue();
        var definition = new WeldBeadSectionDefinition(leader, new(cylinder), new(plane), span, 2, 2, -.25, 1e-5,
            new WeldBeadEndRamp(span.Max, span.Min, WeldBeadEnd.Round), [frame, Frame3d.Identity.Translate(new(3, 0, 1))]);
        var built = definition.TryRebuild(out var original, out var failure);
        await Assert.That(built).IsTrue().Because(failure.ToString());
        var record = WeldBeadDefinitionConverter.ToRecord(definition);
        var json = JsonSerializer.Serialize(record);
        var read = WeldBeadDefinitionConverter.ToKernel(JsonSerializer.Deserialize<WeldBeadSectionDefinitionRecord>(json)!);
        await Assert.That(read.Placements.Length).IsEqualTo(2);
        await Assert.That(read.FirstSupport.Support is CylinderSurface3d).IsTrue();
        await Assert.That(read.Certifies(original!.SwapUV().ReverseU())).IsTrue();

        var movedControl = original.ControlPoints.ToArray();
        var middle = movedControl.Length / 2;
        movedControl[middle] = movedControl[middle].Along(new(0, 0, 1), .05);
        var changed = new BSplineSurface(original.DegreeU, original.DegreeV, movedControl, original.KnotsU,
            original.KnotsV, original.Weights);
        await Assert.That(read.Certifies(changed)).IsFalse();
    }

    [Test]
    public async Task Should_verify_a_flat_definition_on_the_plane_that_contains_the_whole_net()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        var leader = new LineSegment3d(new(0, 0, 0), new(10, 0, 0));
        var definition = new WeldBeadSectionDefinition(leader, new(first), new(second), new(.1, .7), 2, 2, 0, 1e-5);
        var correct = new PlanarSurface3d(new(0, 2, 0), new(1, 0, 0), new(0, -1, 1));
        var displaced = new PlanarSurface3d(new(0, 2, .01), new(1, 0, 0), new(0, -1, 1));
        await Assert.That(definition.Certifies(correct)).IsTrue();
        await Assert.That(definition.Certifies(displaced)).IsFalse();
    }

    [Test]
    public async Task Should_adopt_and_move_the_definition_attached_to_a_weld_face()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var leader = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(leader, new(cylinder), new(plane));
        var created = evaluator.TryBuildSquareEndedSolid(new(-.3, .6), 2, 2, 0, 1e-4, out var solid, out var failure);
        await Assert.That(created).IsTrue().Because(failure.ToString());
        var record = BrepConverter.ToRecord(solid!);
        var index = Array.FindIndex(record.Faces.ToArray(), face => face.SurfaceLabel is WeldBeadSectionDefinitionRecord);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var definition = (WeldBeadSectionDefinitionRecord)record.Faces[index].SurfaceLabel!;
        var json = JsonSerializer.Serialize(record);
        var read = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(read.GetFace(new(index)).SurfaceLabel is WeldBeadSectionDefinition).IsTrue();

        var invalidFace = record.Faces[index] with { SurfaceLabel = definition with { Sagitta = .15 } };
        var invalid = record with { Faces = record.Faces.SetItem(index, invalidFace) };
        await Assert.That(() => BrepConverter.ToKernel(invalid, validateTopology: true)).Throws<ArgumentException>();

        var rigid = Transform3d.FromFrame(Frame3d.Identity.Translate(new(3, -2, 1)));
        var moved = BrepConverter.ToKernel(BrepConverter.ToRecord(read.Transform(rigid)), validateTopology: true);
        var movedDefinition = (WeldBeadSectionDefinition)moved.GetFace(new(index)).SurfaceLabel!;
        await Assert.That(movedDefinition.Placements.Length).IsEqualTo(1);
        var stretched = read.Transform(Transform3d.CreateUniformScale(default, 2));
        await Assert.That(stretched.GetFace(new(index)).SurfaceLabel).IsNull();

        var bare = record with { Faces = record.Faces.SetItem(index, record.Faces[index] with { SurfaceLabel = null }) };
        await Assert.That(BrepOperations.GetWeldSectionDefinitions(bare)[index]).IsNull();
        var adopted = BrepOperations.AdoptWeldSectionDefinitions(bare, [(new(index), definition)]);
        await Assert.That(BrepOperations.GetWeldSectionDefinitions(adopted)[index]).IsEqualTo(definition);
        await Assert.That(() => BrepOperations.AdoptWeldSectionDefinitions(bare,
            [(new(index), definition with { Sagitta = .15 })])).Throws<ArgumentException>();
    }
}
