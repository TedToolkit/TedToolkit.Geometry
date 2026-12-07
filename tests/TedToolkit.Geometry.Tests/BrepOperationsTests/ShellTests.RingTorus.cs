using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    [Test]
    [Arguments("torus-expand", .75)]
    [Arguments("torus-contract", -1d)]
    public async Task Should_match_the_pinned_torus_offset_and_bound_the_wall_with_two_seams_per_face(string key, double distance)
    {
        var frame = Frame3d.Identity.Translate(new(2, -3, 4));
        var source = BrepPrimitives.CreateTorus(frame, 8, 2);
        var operand = BrepConverter.ToRecordWithRadialUses(source);
        var observations = await SolidCoreReference.ReadObservations("conical_apex_and_torus_offset",
            "TEDTOOLKIT_CONICAL_APEX_AND_TORUS_OFFSET_REFERENCE");
        var expected = observations[key];
        var displaced = BrepConverter.ToKernel(BrepOperations.OffsetSolid(operand, distance));
        await Assert.That(displaced.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(displaced.GetSurfaceArea(1e-8)).IsEqualTo(expected[4]).Within(1e-5);
        await Assert.That(displaced.GetVolume(1e-8)).IsEqualTo(expected[5]).Within(1e-5);

        var result = BrepOperations.ShellWithHistory(operand, distance);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = BrepConverter.ToKernel(exchanged);
        await Assert.That(wall.CheckTopology()).IsEmpty();
        await Assert.That(wall.IsManifoldSolid).IsTrue();
        await Assert.That(wall.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((wall.Faces.Length, wall.Edges.Length, wall.Vertices.Length)).IsEqualTo((2, 4, 2));
        await Assert.That(wall.GetVolume(1e-8)).IsEqualTo(Math.Abs(expected[5] - 64 * Math.PI * Math.PI)).Within(1e-5);
        result.History.ValidateCounts(new(2, 4), [new(1, 2)]);
        for (var i = 0; i < wall.Faces.Length; i++)
        {
            var offset = (i == 0) == (distance > 0);
            var label = (TorusFaceLabel)wall.GetFace(new(i)).SurfaceLabel!;
            await Assert.That(label.MajorRadius).IsEqualTo(8);
            await Assert.That(label.MinorRadius).IsEqualTo(offset ? 2 + distance : 2);
            await Assert.That(label.Frame).IsEqualTo(frame);
            await Assert.That(result.History.Faces[i].Origins.Single()).IsEqualTo(
                offset ? BrepHistoryFaceOrigin.Offset(0, 0) : BrepHistoryFaceOrigin.Face(0, 0));
        }
        var seamOrigins = result.History.Edges.Select(edge => ((BrepHistoryEdgeOrigin.Edge)edge.Origins.Single()).EdgeIndex);
        await Assert.That(seamOrigins.ToArray()).IsEquivalentTo([0, 0, 1, 1]);
    }

    [Test]
    public async Task Should_refuse_a_consumed_torus_wall_and_an_offset_that_reaches_the_axis()
    {
        var source = BrepPrimitives.CreateTorus(Frame3d.Identity, 4, 2);
        await Assert.That(() => source.Shell(-2)).Throws<InvalidOperationException>();
        await Assert.That(source.OffsetSolid(-2).Faces.Length).IsEqualTo(0);
        await Assert.That(() => source.Shell(2)).Throws<NotSupportedException>();
        await Assert.That(() => source.OffsetSolid(2)).Throws<NotSupportedException>();
        await Assert.That(() => source.Shell(.5, [new(0)])).Throws<InvalidOperationException>();
    }
}
