// The archived cylinder uses the native length clock; the fresh cylinder uses its ordinary managed clock.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BareCylinderUseTests
{
    /// <summary>Verifies both chart copies of a single seam, including each use's direction and original clock.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_both_cylindrical_seam_uses_in_their_original_chart(bool archived)
    {
        var source = await ReadCylinder(archived);
        var (input, edgeId, loopId, uses) = WithBareSeam(source);
        var original = source.Edges[edgeId];
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses.Select(use => use.IsUpper).Distinct().Count()).IsEqualTo(2);
        await Assert.That(original.Start).IsEqualTo(0d);
        await Assert.That(original.End).IsEqualTo(archived ? 3d : 1d);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var planar)).IsFalse();
        await Assert.That(planar).IsNull();
        await Assert.That(BrepConverter.TryRecoverBareUses(input, uses, out var result)).IsTrue();
        var recovered = result!;
        recovered.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(recovered.Edges).IsEqualTo(input.Edges);
        await Assert.That(recovered.Vertices).IsEqualTo(input.Vertices);
        await Assert.That(recovered.Faces).IsEqualTo(input.Faces);
        await Assert.That(recovered.Shells).IsEqualTo(input.Shells);
        await Assert.That(recovered.Regions).IsEqualTo(input.Regions);

        var body = BrepConverter.ToKernel(recovered, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var spatial = body.GetEdge(new(edgeId));
        var selectedFace = body.GetFace(new(uses[0].Face));
        var firstParameters = new double[uses.Length];
        for (var index = 0; index < uses.Length; index++)
        {
            var occurrence = uses[index];
            var trim = recovered.Loops[loopId].Trims[occurrence.TrimIndex];
            await Assert.That(trim.IsReversed).IsEqualTo(occurrence.IsUpper);
            await Assert.That(trim.ParameterInterval).IsNull();
            var storedUv = (SplineCurve2dRecord)trim.ParameterCurve;
            firstParameters[index] = storedUv.Controls[0].X;
            await Assert.That(storedUv.Controls[1].X).IsEqualTo(firstParameters[index]);
            var uv = UvCurveConverter.ToKernel(storedUv);
            await Assert.That(uv.DomainStart).IsEqualTo(original.Start);
            await Assert.That(uv.DomainEnd).IsEqualTo(original.End);
            for (var sample = 0; sample <= 8; sample++)
            {
                var parameter = spatial.Interval.Evaluate(sample / 8d);
                var uvPoint = uv.Evaluate(parameter);
                var lifted = selectedFace.NurbsForm.Evaluate(uvPoint.X, uvPoint.Y);
                await Assert.That(lifted.OffsetFrom(spatial.Curve.Evaluate(parameter)).Length).IsLessThanOrEqualTo(1e-11);
                await Assert.That(uvPoint.X).IsEqualTo(firstParameters[index]).Within(1e-13);
            }
        }
        Array.Sort(firstParameters);
        await Assert.That(firstParameters[0]).IsEqualTo(selectedFace.NurbsForm.DomainU.Start);
        await Assert.That(firstParameters[1]).IsEqualTo(selectedFace.NurbsForm.DomainU.End);
        for (var index = 0; index < input.Loops[loopId].Trims.Length; index++)
            if (uses.All(use => use.TrimIndex != index))
                await Assert.That(recovered.Loops[loopId].Trims[index]).IsSameReferenceAs(input.Loops[loopId].Trims[index]);
    }

    /// <summary>Verifies that a straight carrier separated from the selected rail does not publish a trim.</summary>
    [Test]
    public async Task Should_refuse_a_displaced_ruling_without_replacing_the_placeholders()
    {
        var source = await ReadCylinder(archived: false);
        var (input, edgeId, loopId, uses) = WithBareSeam(source);
        var old = source.Edges[edgeId];
        var edge = BrepConverter.ToKernel(source, validateTopology: true).GetEdge(new(edgeId));
        Coordinate3 Shifted(double parameter)
        {
            var point = edge.Curve.Evaluate(parameter);
            return new(point.X + .125, point.Y, point.Z);
        }
        var displaced = new SplineCurveRecord(1, [Shifted(old.Start), Shifted(old.End)], [old.Start, old.Start, old.End, old.End], []);
        var wrong = input with { Edges = input.Edges.SetItem(edgeId, old with { Curve = displaced }) };
        var placeholders = wrong.Loops[loopId].Trims;

        await Assert.That(BrepConverter.TryRecoverBareUses(wrong, uses, out var recovered)).IsFalse();
        await Assert.That(recovered).IsNull();
        await Assert.That(wrong.Loops[loopId].Trims).IsEqualTo(placeholders);
    }

    private static async Task<BrepRecord> ReadCylinder(bool archived)
    {
        if (!archived)
            return BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3));
        var (wire, _) = await SolidCoreReference.ReadRecord("native_binary_brep", "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE", "cylinder-wire");
        return BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(wire.GetString()!)));
    }

    private static (BrepRecord Input, int Edge, int Loop, EdgeUseReferenceRecord[] Uses) WithBareSeam(BrepRecord source)
    {
        var (id, edge) = source.Edges.Index().Single(pair => pair.Item.StartVertex != pair.Item.EndVertex);
        var uses = edge.Uses.GetValueOrDefault().OrderBy(use => use.TrimIndex).ToArray();
        var loopId = uses.Select(use => source.Faces[use.Face].Loops[use.LoopIndex]).Distinct().Single();
        var loop = source.Loops[loopId];
        var placeholder = new SplineCurve2dRecord(1, [new(0, 0), new(1, 0)], [edge.Start, edge.Start, edge.End, edge.End]);
        var trims = loop.Trims.ToBuilder();
        foreach (var use in uses)
            trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = placeholder, ParameterInterval = null };
        var input = source with { Loops = source.Loops.SetItem(loopId, loop with { Trims = trims.ToImmutable() }) };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        return (input, id, loopId, uses);
    }
}
