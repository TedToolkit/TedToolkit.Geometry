namespace TedToolkit.Geometry.Tests.PlanarGeometryTests;

internal sealed class TriangleMetricsTests
{
    [Test]
    public async Task Should_match_the_apex_from_leg_lengths_and_refuse_invalid_triangles()
    {
        var row = (await CurvatureSampleReference.Read())["triangle-decomposition"];
        var shortLeg = Math.Sqrt(5);
        var longLeg = Math.Sqrt(20);
        (double Base, double Left, double Right)[] cases =
        [
            (2, shortLeg, shortLeg), (3, 4, 5), (3, 5, 4), (3, shortLeg, longLeg), (3, longLeg, shortLeg),
            (0, 1, 1), (4, 1, 1), (2, 1, 1), (1, 4, 1),
        ];
        for (var i = 0; i < cases.Length; i++)
        {
            var (baseLength, left, right) = cases[i];
            var found = PlanarGeometry.TryGetTriangleApex(baseLength, left, right, out var apex);
            await Assert.That(found).IsEqualTo(row[3 * i] == 1);
            if (found)
            {
                await Assert.That(apex.X).IsEqualTo(row[3 * i + 1]).Within(1e-12);
                await Assert.That(apex.Y).IsEqualTo(row[3 * i + 2]).Within(1e-12);
                await Assert.That(double.Hypot(apex.X, apex.Y)).IsEqualTo(left).Within(1e-12);
                await Assert.That(double.Hypot(apex.X - baseLength, apex.Y)).IsEqualTo(right).Within(1e-12);
            }
        }

        await Assert.That(PlanarGeometry.TryGetTriangleApex(3e200, 4e200, 5e200, out var scaled)).IsTrue();
        await Assert.That(scaled.X / 1e200).IsEqualTo(0d).Within(1e-14);
        await Assert.That(scaled.Y / 1e200).IsEqualTo(4d).Within(1e-14);
        await Assert.That(PlanarGeometry.TryGetTriangleApex(3, -4, 5, out _)).IsFalse();
        await Assert.That(PlanarGeometry.TryGetTriangleApex(double.NaN, 4, 5, out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_squared_area_in_space_and_handle_large_extents()
    {
        var row = (await CurvatureSampleReference.Read())["triangle-area-squared"];
        (Point3d First, Point3d Second, Point3d Third)[] cases =
        [
            (default, new(2, 0, 0), new(0, 2, 0)), (new(7, 3, -5), new(8, 3, -4), new(7, 5, -4)),
            (new(6, 0, 0), new(2, 0, 0), new(3, 0, 0)), (new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)),
        ];
        for (var i = 0; i < cases.Length; i++)
        {
            var (first, second, third) = cases[i];
            await Assert.That(PlanarGeometry.TriangleAreaSquared(first, second, third)).IsEqualTo(row[i]).Within(1e-13);
            await Assert.That(PlanarGeometry.TriangleAreaSquared(first, third, second)).IsEqualTo(row[i]).Within(1e-13);
        }
        await Assert.That(PlanarGeometry.TriangleAreaSquared(new(-1e200, 0, 0), new(1e200, 0, 0), new(0, 1e-200, 0)))
            .IsEqualTo(1d).Within(1e-14);
        await Assert.That(PlanarGeometry.TriangleAreaSquared(default, new(1e200, 0, 0), new(0, 1e200, 0)))
            .IsEqualTo(double.PositiveInfinity);
    }
}
