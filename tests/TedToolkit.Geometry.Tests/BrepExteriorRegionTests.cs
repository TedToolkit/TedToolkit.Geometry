namespace TedToolkit.Geometry.Tests;

internal sealed class BrepExteriorRegionTests
{
    [Test]
    [Arguments("exterior-sheet")]
    [Arguments("exterior-box")]
    [Arguments("exterior-reversed")]
    [Arguments("exterior-cylinder")]
    public async Task Should_infer_the_exterior_from_pinned_outside_rays(string model)
    {
        var expected = (await SolidCoreReference.ReadObservations("spine_region_split", "TEDTOOLKIT_SPINE_REGION_SPLIT_REFERENCE"))[model];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var body = model switch
        {
            "exterior-sheet" => BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2),
            "exterior-cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4),
            "exterior-reversed" => ReverseShellSides(box),
            _ => box,
        };
        var inferred = body.InferExteriorRegion();
        await Assert.That(inferred.HasValue).IsTrue();
        if (inferred is not { } region)
            return;
        await Assert.That(body.GetRegion(region).IsExterior).IsEqualTo(expected[0] == 1);
        await Assert.That(body.GetRegion(region).Shells.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Regions[0].IsExterior).IsTrue();
    }

    [Test]
    public async Task Should_observe_cancellation_before_reading_the_exterior()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3);
        await Assert.That(() => sheet.InferExteriorRegion(new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static Brep ReverseShellSides(Brep source)
    {
        var shells = source.Shells.ToArray().Select(shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Select(side => side with { IsReversed = !side.IsReversed }).ToArray())).ToArray();
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            shells, source.Regions.ToArray(), source.Tolerance);
    }
}
