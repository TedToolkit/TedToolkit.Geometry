namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanSolidResultValidationTests
{
    /// <summary>Checks the native Boolean result rule that distinguishes an empty body from faces without material.</summary>
    [Test]
    public async Task Should_allow_an_empty_body_and_refuse_faces_without_material()
    {
        var solid = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var empty = Brep.Boolean(solid, solid, BrepBooleanOperation.Difference);
        empty.EnsureBooleanSolidResult(default);

        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        Action validate = () => sheet.EnsureBooleanSolidResult(default);

        await Assert.That(validate).Throws<InvalidOperationException>()
            .WithMessageMatching("*retained faces that bound no material*");
    }

    /// <summary>Checks the stored radial face order at the shared edge of two solid regions.</summary>
    [Test]
    public async Task Should_refuse_the_reversed_radial_order_of_the_merged_edge()
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, 0)), 1, 1, 1);
        var joined = BrepStitcher.StitchAdvanced([first, second], 1e-4,
            new(SplitEdgesAtVertices: false, ManifoldOnly: false)).Body;
        var edge = Enumerable.Range(0, joined.Edges.Length)
            .Single(i => joined.GetRadialEdgeUses(new(i)).Length == 4);
        var uses = joined.GetRadialEdgeUses(new(edge)).ToArray();
        var authored = new BrepEdgeUseReference[]?[joined.Edges.Length];
        authored[edge] = [uses[0], uses[3], uses[2], uses[1]];
        var reversed = new Brep(joined.Vertices.ToArray(), joined.Edges.ToArray(), joined.Loops.ToArray(),
            joined.Faces.ToArray(), joined.Shells.ToArray(), joined.Regions.ToArray(), authored, tolerance: joined.Tolerance);

        joined.EnsureBooleanSolidResult(default);
        Action validate = () => reversed.EnsureBooleanSolidResult(default);
        await Assert.That(validate).Throws<InvalidOperationException>()
            .WithMessageMatching("*placed a face in the wrong radial sector*");
    }
}
