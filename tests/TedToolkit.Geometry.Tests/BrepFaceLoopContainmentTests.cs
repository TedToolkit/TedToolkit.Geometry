namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceLoopContainmentTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(7)]
    [Arguments(9)]
    [Arguments(12)]
    [Arguments(19)]
    [Arguments(20)]
    public async Task Should_match_solidcore_area_loop_roles_winding_and_available_parent_links(int scenario)
    {
        var expected = (await ReadNative())[$"loops-{scenario}"];
        var body = BrepFaceLoopValidationTests.MakeFace(scenario);
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var actual)).IsTrue();
        await Assert.That(actual.Length).IsEqualTo((expected.Length - 1) / 3);
        for (var i = 0; i < actual.Length; i++)
        {
            var offset = 1 + i * 3;
            await Assert.That(actual[i].Loop.Index).IsEqualTo(i);
            await Assert.That((int)actual[i].Role).IsEqualTo((int)expected[offset]);
            var direction = actual[i].Orientation switch
            {
                BrepLoopOrientation.Counterclockwise => 1d,
                BrepLoopOrientation.Clockwise => -1d,
                _ => 0d,
            };
            await Assert.That(direction).IsEqualTo(expected[offset + 1]);
            if (expected[offset + 2] >= 0)
                await Assert.That(actual[i].Parent?.Index).IsEqualTo((int)expected[offset + 2]);
            else if (actual[i].Role is BrepFaceLoopRole.Outer or BrepFaceLoopRole.Point)
                await Assert.That(actual[i].Parent).IsNull();
        }

        if (scenario is 0 or 20)
            await Assert.That(actual[1].Parent).IsEqualTo(new BrepLoopId(0));
    }

    [Test]
    [Arguments(2, false)]
    [Arguments(4, true)]
    [Arguments(5, true)]
    [Arguments(6, true)]
    [Arguments(8, true)]
    public async Task Should_refuse_touching_or_intersecting_area_loops_without_a_partial_result(int scenario, bool nativeReportsRoles)
    {
        var expected = (await ReadNative())[$"loops-{scenario}"];
        await Assert.That(expected[0] == 1).IsEqualTo(nativeReportsRoles);
        var body = BrepFaceLoopValidationTests.MakeFace(scenario);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var loops)).IsFalse();
        await Assert.That(loops).IsEmpty();
    }

    [Test]
    public async Task Should_keep_geometric_containment_when_a_nested_contour_has_inconsistent_winding()
    {
        var body = BrepFaceLoopValidationTests.MakeFace(3);
        var expected = (await ReadNative())["loops-3"];
        await Assert.That(expected[7]).IsEqualTo(2d);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var loops)).IsTrue();
        await Assert.That(loops[2].Role).IsEqualTo(BrepFaceLoopRole.NestedEven);
        await Assert.That(loops[2].Orientation).IsEqualTo(BrepLoopOrientation.Clockwise);
        await Assert.That(loops[2].Parent).IsEqualTo(new BrepLoopId(1));
        await Assert.That(() => body.TryClassifyFaceLoops(new(0), out _, new(true))).Throws<OperationCanceledException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("face_loop_containment", "TEDTOOLKIT_FACE_LOOP_CONTAINMENT_REFERENCE");
}
