using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolygonBrepCompositeTests
{
    [Test]
    public async Task Should_match_composite_membership_edge_order_and_bounds_before_and_after_removal()
    {
        var rows = await CurvatureSampleReference.Read();
        var source = Body();
        await Compare(BoundsRow(source.GetVertexBounds(0)), rows["polygon-vertex-bound"]);
        await Assert.That(source.TryGetFaceNormal(0, out var normal)).IsTrue();
        await Assert.That(source.TryGetFaceSphereBound(0, out var sphere)).IsTrue();
        await Compare(GeometryRow(source.GetFaceBounds(0), normal, sphere), rows["polygon-bound-single"]);

        var body = source.WithCompositeFace(0, out var first)
            .WithCompositeMember(first, 2)
            .WithCompositeMember(first, 3)
            .WithCompositeMember(first, 2)
            .WithCompositeMember(first, 0, allowDuplicates: true)
            .WithCompositeFace(2, out var second);
        await Compare(MembershipRow(body, first), rows["polygon-composite-initial"]);
        await Assert.That(body.GetCompositeMembers(first).SequenceEqual([0, 2, 3, 0])).IsTrue();
        await CompareCompositeGeometry(body, first, rows["polygon-bound-initial"]);

        await Assert.That(ReferenceEquals(body, body.WithoutCompositeMember(first, 1))).IsTrue();
        var removed = body.WithoutCompositeMember(first, 0).WithoutCompositeMember(second, 2);
        await Compare(MembershipRow(removed, first), rows["polygon-composite-removed"]);
        await Compare(MembershipRow(removed, second), rows["polygon-composite-empty"]);
        await CompareCompositeGeometry(removed, first, rows["polygon-bound-removed"]);
        await Assert.That(removed.GetCompositeBounds(second).IsValid).IsFalse();
        await Assert.That(removed.TryGetCompositeNormal(second, out _)).IsFalse();
        await Assert.That(removed.TryGetCompositeSphereBound(second, out _)).IsFalse();

        var reflected = removed.Copy().Transform(Transform3d.Identity.Scale(new(-2, 3, 4)));
        await Compare(MembershipRow(reflected, first), rows["polygon-composite-removed"]);
        await CompareCompositeGeometry(reflected, first, rows["polygon-bound-transformed"]);
        await Assert.That(reflected.VertexTolerances[0]).IsEqualTo(.0005);
        await Assert.That(body.GetCompositeMembers(second).SequenceEqual([2])).IsTrue();
        await Assert.That(source.CompositeFaceCount).IsEqualTo(0);
        await Assert.That(body.EdgeUses == source.EdgeUses && body.Faces == source.Faces).IsTrue();
        await Assert.That(body.ToTriangleMesh().Triangles.SequenceEqual(source.ToTriangleMesh().Triangles)).IsTrue();
    }

    [Test]
    public async Task Should_remove_composites_and_preserve_surviving_ids_and_topology()
    {
        var source = Body();
        var active = source.WithCompositeFace(0, out var first).WithCompositeMember(first, 2).WithCompositeMember(first, 3)
            .WithCompositeFace(2, out var second).WithCompositeFace(1, out var third).WithoutCompositeMember(third, 1);
        var deleted = active.WithoutCompositeFace(first).WithoutCompositeFace(third);
        var updated = deleted.WithCompositeFace(3, out var fourth);
        var row = (await CurvatureSampleReference.Read())["polygon-composite-delete"];
        double[] actual =
        [
            .. updated.CompositeFaceIds.Select(static id => (double)id.Index),
            .. Enumerable.Range(0, updated.Faces.Length).Select(index => (double)(updated.GetAssignedCompositeFace(index)?.Index ?? -1)),
            .. updated.GetCompositeMembers(second).Select(static face => (double)face),
        ];
        await Assert.That(actual.SequenceEqual(row)).IsTrue();
        await Assert.That(updated.CompositeFaceCount).IsEqualTo(2);
        await Assert.That(fourth.Index).IsGreaterThan(third.Index);
        await Assert.That(active.GetAssignedCompositeFace(2)).IsEqualTo((PolygonBrepCompositeFaceId?)second);
        await Assert.That(active.CompositeFaceCount).IsEqualTo(3);
        await Assert.That(updated.Faces == source.Faces && updated.EdgeUses == source.EdgeUses).IsTrue();
        var transformed = updated.Copy().Transform(Transform3d.Identity.Translate(new(1, 2, 3)));
        await Assert.That(transformed.CompositeFaceIds.SequenceEqual([second, fourth])).IsTrue();
        Action deletedFace = () => transformed.GetCompositeMembers(first);
        Action deleteAgain = () => updated.WithoutCompositeFace(third);
        await Assert.That(deletedFace).Throws<ArgumentOutOfRangeException>();
        await Assert.That(deleteAgain).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_enclose_large_coordinates_without_squaring_them_in_double_precision()
    {
        var body = new PolygonBrep([new(0, 0, 0), new(1e200, 0, 0), new(0, 1e200, 0)], [new([[0, 1, 2]])]);
        await Assert.That(body.TryGetFaceSphereBound(0, out var bound)).IsTrue();
        await Assert.That(bound.Center.X / 1e200).IsEqualTo(1d / 3).Within(1e-14);
        await Assert.That(bound.Center.Y / 1e200).IsEqualTo(1d / 3).Within(1e-14);
        await Assert.That(bound.Radius / 1e200).IsEqualTo(Math.Sqrt(5) / 3).Within(1e-14);

        var outsideRange = new PolygonBrep([new(-double.MaxValue, 0, 0), new(double.MaxValue, 0, 0), new(double.MaxValue, 1, 0)],
            [new([[0, 1, 2]])]);
        await Assert.That(outsideRange.TryGetFaceSphereBound(0, out _)).IsFalse();
    }

    [Test]
    public async Task Should_enclose_hole_vertices_and_validate_indices_and_tolerances()
    {
        var body = new PolygonBrep([new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0),
                new(1, 1, 0), new(1, 2, 0), new(2, 1, 0), new(500, 500, 500)],
            [new([[0, 1, 2, 3], [4, 5, 6]])]).WithVertexTolerances([0, 0, 0, 0, 0, 2, 0, 50]);
        body = body.WithCompositeFace(0, out var face);
        await Assert.That(body.GetCompositeEdgeUseIndices(face).SequenceEqual([0, 1, 2, 3, 4, 5, 6])).IsTrue();
        await Assert.That(body.GetCompositeBounds(face)).IsEqualTo(new Bounds3d(-1, 0, -2, 4, 4, 2));
        await Assert.That(body.TryGetCompositeSphereBound(face, out var sphere)).IsTrue();
        await Assert.That(sphere.Center.X).IsEqualTo(12d / 7).Within(1e-14);
        await Assert.That(sphere.Center.Y).IsEqualTo(12d / 7).Within(1e-14);
        await Assert.That(sphere.Radius).IsEqualTo(2 + Math.Sqrt(2) * 16d / 7).Within(1e-14);
        Action invalidToleranceCount = () => body.WithVertexTolerances([0]);
        Action invalidToleranceValue = () => body.WithVertexTolerances([0, 0, 0, 0, 0, double.NaN, 0, 0]);
        Action invalidComposite = () => body.GetCompositeBounds(new(2));
        Action invalidFace = () => body.WithCompositeMember(face, -1);
        await Assert.That(invalidToleranceCount).Throws<ArgumentException>();
        await Assert.That(invalidToleranceValue).Throws<ArgumentException>();
        await Assert.That(invalidComposite).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidFace).Throws<ArgumentOutOfRangeException>();
    }

    private static PolygonBrep Body() => new PolygonBrep(
        [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0), new(.5, .5, 1),
            new(8, 8, 2), new(9, 8, 2), new(8, 9, 2), new(10, 10, 3)],
        [new([[0, 1, 2]]), new([[1, 3, 2]]), new([[1, 2, 4]], Shell: 1), new([[5, 6, 7]], Shell: 2)],
        regionCount: 3, shellRegions: [0, 0, 2], radialOrders: [[1, 6, 5]])
        .WithVertexTolerances([.000125, .00025, .000375, .0005, .000625, .00075, .000875, .001, .001125]);

    private static double[] MembershipRow(PolygonBrep body, PolygonBrepCompositeFaceId face)
    {
        var members = body.GetCompositeMembers(face);
        var uses = body.GetCompositeEdgeUseIndices(face);
        return [body.CompositeFaceCount, members.Length, uses.Length,
            .. members.Select(static index => (double)index), .. uses.Select(static index => (double)index),
            .. Enumerable.Range(0, body.Faces.Length).Select(index => (double)(body.GetAssignedCompositeFace(index)?.Index ?? -1))];
    }

    private static async Task CompareCompositeGeometry(PolygonBrep body, PolygonBrepCompositeFaceId face, double[] row)
    {
        await Assert.That(body.TryGetCompositeNormal(face, out var normal)).IsTrue();
        await Assert.That(body.TryGetCompositeSphereBound(face, out var bound)).IsTrue();
        await Compare(GeometryRow(body.GetCompositeBounds(face), normal, bound), row);
    }

    private static double[] BoundsRow(Bounds3d bounds) => [bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z];

    private static double[] GeometryRow(Bounds3d bounds, PolygonBrepFaceNormal normal, Sphere3d sphere) =>
        [.. BoundsRow(bounds), normal.Direction.X, normal.Direction.Y, normal.Direction.Z, normal.IsDegenerate ? 1 : 0,
            sphere.Center.X, sphere.Center.Y, sphere.Center.Z, sphere.Radius];

    private static async Task Compare(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-12);
    }
}
