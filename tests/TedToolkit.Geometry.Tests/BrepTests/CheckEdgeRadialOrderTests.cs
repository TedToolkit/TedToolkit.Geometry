namespace TedToolkit.Geometry.Tests;

internal sealed class CheckEdgeRadialOrderTests
{
    /// <summary>Compares valid, reversed, tangent and two-face cycles with the native radial order check.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_match_native_radial_order(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-radial-order-{scenario}"];
        Vector3d[] rays = scenario switch
        {
            2 => [new(0, 1, 0), new(0, 1, 0), new(0, 0, 1)],
            3 => [new(0, 1, 0), new(0, 0, 1)],
            _ => [new(0, 1, 0), new(0, 0, 1), new(0, -1, 0)],
        };
        var sheets = BrepRadialSectorTests.JoinedSheets(rays);
        var uses = sheets.GetRadialEdgeUses(new(0)).ToArray();
        int[] order = scenario switch { 1 => [0, 2, 1], 3 => [0, 1], _ => [0, 1, 2] };
        var authored = new BrepEdgeUseReference[]?[sheets.Edges.Length];
        authored[0] = Array.ConvertAll(order, face => uses.Single(use => use.Face.Index == face));
        var edges = sheets.Edges.ToArray();
        edges[0] = edges[0] with { Tolerance = 5e-8 };
        var body = new Brep(sheets.Vertices.ToArray(), edges, sheets.Loops.ToArray(), sheets.Faces.ToArray(),
            sheets.Shells.ToArray(), sheets.Regions.ToArray(), authored);

        var result = body.CheckEdgeRadialOrder(new(0));

        await Assert.That(result.Status).IsEqualTo(native[0] != 0 ? BrepEdgeRadialOrderStatus.OutOfOrder : BrepEdgeRadialOrderStatus.Ordered);
        await Assert.That(result.UsesStepOff).IsEqualTo(scenario == 2);
        if (native[0] != 0)
        {
            await Assert.That(result.OccurrenceIndex).IsNotNull();
            await Assert.That(result.AngleDecrease!.Value).IsEqualTo(native[1]).Within(1e-12);
        }
    }

    /// <summary>Checks that a one-sided sheet boundary has no radial order to validate.</summary>
    [Test]
    public async Task Should_skip_a_single_face_occurrence()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        await Assert.That(sheet.CheckEdgeRadialOrder(new(0)).Status).IsEqualTo(BrepEdgeRadialOrderStatus.NotApplicable);
    }
}
