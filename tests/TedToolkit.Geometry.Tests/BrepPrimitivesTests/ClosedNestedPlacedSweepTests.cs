namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ClosedNestedPlacedSweepTests
{
    /// <summary>Publishes a Full-valid material tube and enclosed void from either order of the two closed profiles.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_both_walls_of_a_closed_nested_follow_sweep(bool holeFirst)
    {
        // solidcore-ops/src/sweep.rs::curve_sweep, the closed 60 by 40 rounded rectangle example.
        var outer = Rectangle(2, 1);
        var hole = Rectangle(1, .5);
        ICurve3d[] profiles = holeFirst ? [.. hole, .. outer] : [.. outer, .. hole];

        var result = BrepPrimitives.CreatePlacedSweep(profiles, RoundedRectangle());
        var body = result.Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(6 * (136 + 16 * Math.PI)).Within(1e-7);

        await Assert.That(result.Route).IsEqualTo(SweepRoute.Segmented);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((72, 144, 72));
        Point3d start = new(0, -20, 0);
        Point3d midpoint = new(0, 20, 0);
        await Assert.That(result.Placements.Start.Transform(start).OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(result.Placements.Middle.Transform(start).OffsetFrom(midpoint).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(result.Placements.End.Transform(start).OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-9);
    }

    /// <summary>Preserves the existing independent material regions when the second profile lies outside the first.</summary>
    [Test]
    public async Task Should_keep_disjoint_closed_follow_sections_as_two_material_regions()
    {
        ICurve3d[] profiles = [.. Rectangle(2, 1), .. Rectangle(1, .5, heightOffset: 4)];

        var result = BrepPrimitives.CreatePlacedSweep(profiles, RoundedRectangle());

        await Assert.That(result.Body.IsManifoldSolid).IsTrue();
        await Assert.That(result.Body.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(result.Route).IsEqualTo(SweepRoute.Curve);
        await Assert.That(result.Body.GetVolume(1e-8)).IsEqualTo(10 * (136 + 16 * Math.PI)).Within(1e-7);
    }

    private static ICurve3d[] RoundedRectangle() =>
        [Line(0, -20, 22, -20), Corner(22, -12, new(0, -1, 0)),
        Line(30, -12, 30, 12), Corner(22, 12, new(1, 0, 0)),
        Line(22, 20, -22, 20), Corner(-22, 12, new(0, 1, 0)),
        Line(-30, 12, -30, -12), Corner(-22, -12, new(-1, 0, 0)), Line(-22, -20, 0, -20)];

    private static LineSegment3d Line(double x0, double y0, double x1, double y1) => new(new(x0, y0, 0), new(x1, y1, 0));

    private static CircularArc3d Corner(double x, double y, Vector3d reference)
    {
        if (!Frame3d.TryCreateFromStep(new(x, y, 0), new(0, 0, 1), reference, out var frame))
            throw new InvalidOperationException("The authored turn requires an oriented frame.");
        return new(new Circle3d(frame, 8), 0, Math.PI / 2);
    }

    private static ICurve3d[] Rectangle(double width, double height, double heightOffset = 0)
    {
        Point3d a = new(0, -20 - width, heightOffset - height), b = new(0, -20 + width, heightOffset - height);
        Point3d c = new(0, -20 + width, heightOffset + height), d = new(0, -20 - width, heightOffset + height);
        return [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)];
    }
}
