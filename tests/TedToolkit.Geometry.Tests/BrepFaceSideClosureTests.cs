using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceSideClosureTests
{
    [Test]
    [Arguments("closed-box")]
    [Arguments("open-box")]
    [Arguments("disk")]
    [Arguments("cylinder")]
    [Arguments("edge-touching-boxes")]
    public async Task Should_match_both_sides_of_each_radial_face_walk(string model)
    {
        var native = await SolidCoreReference.ReadObservations("topology_copy_and_closure", "TEDTOOLKIT_TOPOLOGY_COPY_AND_CLOSURE_REFERENCE");
        var expected = native[model];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var body = model switch
        {
            "closed-box" => box,
            "open-box" => box.RemoveFaces([new(0)]),
            "disk" => BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2),
            "cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3),
            _ => BrepStitcher.StitchAdvanced([
                BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1),
                BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, 0)), 1, 1, 1),
            ], 1e-4, new(SplitEdgesAtVertices: false, ManifoldOnly: false)).Body,
        };
        // The four-use edge joins the exterior shell of two solids. Strict Record validation rejects that shell pattern.
        var reconstructed = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body),
            validateTopology: model != "edge-touching-boxes");
        var free = 0;
        var closed = 0;
        for (var face = 0; face < body.Faces.Length; face++)
        {
            BrepFaceId id = new(face);
            if (body.HasLaminaEdge(id))
                free++;
            var forward = body.IsFaceSideClosed(new(id, false));
            var reverse = body.IsFaceSideClosed(new(id, true));
            await Assert.That(forward).IsEqualTo(reverse);
            await Assert.That(reconstructed.IsFaceSideClosed(new(id, false))).IsEqualTo(forward);
            closed += (forward ? 1 : 0) + (reverse ? 1 : 0);
        }
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(free).IsEqualTo((int)expected[1]);
        await Assert.That(closed).IsEqualTo((int)expected[2]);
        if (model == "open-box")
        {
            await Assert.That(free).IsLessThan(body.Faces.Length);
            await Assert.That(closed).IsEqualTo(0);
        }
        if (model == "edge-touching-boxes")
        {
            var hasFourSectors = Enumerable.Range(0, body.Edges.Length).Any(i => body.GetRadialEdgeUses(new(i)).Length == 4);
            await Assert.That(hasFourSectors).IsTrue();
        }
    }

    [Test]
    public async Task Should_check_face_ids_and_observe_cancellation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(() => body.IsFaceSideClosed(new(new(-1), false))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.IsFaceSideClosed(new(new(0), false), new(canceled: true))).Throws<OperationCanceledException>();
    }
}
