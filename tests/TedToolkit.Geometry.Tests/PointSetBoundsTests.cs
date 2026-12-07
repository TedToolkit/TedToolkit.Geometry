using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PointSetBoundsTests
{
    [Test]
    [Arguments("horizontal")]
    [Arguments("elevated")]
    [Arguments("oblique")]
    [Arguments("fitted")]
    [Arguments("far")]
    public async Task Should_match_the_refined_box_for_planar_and_off_plane_footprints(string name)
    {
        var input = new Vector3d(1, 2, 3);
        await Assert.That(Frame3d.TryCreateAxes(input, null, out var z, out var x, out var y)).IsTrue();
        var (points, normal, fixedAxis) = name switch
        {
            "horizontal" => (Footprint(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), [0, 0, 0, 0, 0, 0], .06), (Vector3d?)null, (Vector3d?)null),
            "elevated" => (Footprint(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), [3.5, 3.5, 3.5, 3.5, 3.5, 3.5], .06), new Vector3d(0, 0, 2), null),
            "oblique" => (Footprint(x, y, z, [7.5, 7.5, 7.5, 7.5, 7.5, 7.5], .06), input, null),
            "fitted" => (Footprint(x, y, z, [7.5, 7.5, 7.5, 7.5, 7.5, 7.5], .06), null, null),
            _ => (Footprint(x, y, z, [2e5, -2e5, -3e5, 4e5, 3e5, -4e5], .08), input, input),
        };
        await Assert.That(PointSetFitting.TryGetOrientedBounds(points, 1e-9, out var actual, fixedAxis, normal)).IsTrue();
        await Compare(actual, (await CurvatureSampleReference.Read())[$"point-box-{name}"], name == "far" ? 1e-6 : 1e-9);
        await Assert.That(points.All(point => actual.Oriented.Contains(point, 1e-7))).IsTrue();
        if (name == "far")
        {
            await Assert.That(Math.Abs(actual.Oriented.Basis.First.Dot(x))).IsEqualTo(Math.Cos(.08)).Within(1e-9);
            await Assert.That(actual.Oriented.BaseArea).IsLessThan(53);
        }
    }

    [Test]
    [Arguments("line")]
    [Arguments("line-constrained")]
    [Arguments("scattered")]
    [Arguments("point")]
    public async Task Should_match_line_point_and_scattered_enclosures(string name)
    {
        Point3d[] points = name switch
        {
            "point" => [new(-7, 3, 6), new(-7, 3, 6), new(-7, 3, 6)],
            "scattered" => [new(-3, -2, 0), new(3, -2, 1), new(2, 2, -1), new(-3, 2, 1), new(-.7, .5, 3.5), new(0, 0, -2.5)],
            _ => new[] { -3d, -2, 0, 1, 4, 8 }.Select(static t => new Point3d(12 + 2 * t, -5 + t, 2 + 3 * t)).ToArray(),
        };
        var fixedAxis = name == "line-constrained" ? new Vector3d(0, 0, 2) : (Vector3d?)null;
        var tolerance = name is "line" or "line-constrained" ? 1e-6 : 1e-9;
        await Assert.That(PointSetFitting.TryGetOrientedBounds(points, tolerance, out var actual, fixedAxis)).IsTrue();
        await Compare(actual, (await CurvatureSampleReference.Read())[$"point-box-{name}"], 1e-9);
        await Assert.That(points.All(point => actual.Oriented.Contains(point, 1e-9))).IsTrue();
    }

    [Test]
    [Arguments(50)]
    [Arguments(100)]
    [Arguments(103)]
    [Arguments(150)]
    public async Task Should_include_every_point_in_the_box_centroid(int count)
    {
        var center = new Point3d(37, -11, 29);
        var points = new Point3d[count];
        for (var i = 0; i < count / 2; i++)
        {
            var delta = new Vector3d(i + 1, i % 7, 0);
            points[2 * i] = center.Along(delta, 1);
            points[2 * i + 1] = center.Along(delta, -1);
        }
        if (count % 2 == 1)
            points[^1] = center;
        var row = (await CurvatureSampleReference.Read())[$"point-box-centroid-{count}"];
        await Assert.That(PointSetFitting.TryGetOrientedBounds(points, 1e-9, out var bounds)).IsTrue();
        await Assert.That(bounds.Centroid).IsEqualTo(center);
        await CompareCoordinates([bounds.Centroid.X, bounds.Centroid.Y, bounds.Centroid.Z,
            bounds.Centroid.X, bounds.Centroid.Y, bounds.Centroid.Z], row, 1e-12);
    }

    [Test]
    public async Task Should_match_both_polygon_bound_paths_and_keep_vertex_tolerances_out_of_the_point_set()
    {
        var body = new PolygonBrep([new(0, 0, 2), new(4, 0, 2), new(3, 3, 2), new(-1, 1, 2)], [new([[0, 1, 2]])])
            .WithVertexTolerances([.125, .25, .0625, .5]);
        var rows = await CurvatureSampleReference.Read();
        var bounds = body.GetBoundsWithVertexTolerances();
        await Assert.That(body.TryGetVertexCentroid(out var center)).IsTrue();
        await CompareCoordinates([.. BoundsRow(bounds), center.X, center.Y, center.Z], rows["polygon-body-vertex-bounds"], 1e-12);
        await Assert.That(body.TryGetOrientedBounds(out var result, new(0, 0, 3))).IsTrue();
        await Compare(result, rows["polygon-body-point-bounds"], 1e-10);
        await Assert.That(result.AxisAligned).IsEqualTo(body.GetBounds());
        await Assert.That(result.Centroid).IsEqualTo(new Point3d(1.5, 1, 2));
        await Assert.That(bounds.Min.X).IsEqualTo(-1.5);
    }

    [Test]
    public async Task Should_return_empty_bounds_and_reject_nonfinite_input_or_invalid_axes()
    {
        var row = (await CurvatureSampleReference.Read())["point-box-empty"];
        await Assert.That(PointSetFitting.TryGetOrientedBounds([], 0, out var empty)).IsTrue();
        await Assert.That(empty.AxisAligned.IsValid).IsFalse();
        await Assert.That(empty.Oriented.IsInitial).IsTrue();
        await CompareCoordinates([empty.Centroid.X, empty.Centroid.Y, empty.Centroid.Z], row, 1e-12);
        await Assert.That(new PolygonBrep([], []).TryGetVertexCentroid(out _)).IsFalse();
        await Assert.That(PointSetFitting.TryGetOrientedBounds([new(double.NaN, 0, 0)], 0, out _)).IsFalse();
        await Assert.That(PointSetFitting.TryGetOrientedBounds([default], -1, out _)).IsFalse();
        await Assert.That(PointSetFitting.TryGetOrientedBounds([default], 0, out _, thirdAxis: default(Vector3d))).IsFalse();
        await Assert.That(PointSetFitting.TryGetOrientedBounds([default], 0, out _, planeNormal: new(0, double.PositiveInfinity, 0))).IsFalse();
    }

    private static Point3d[] Footprint(Vector3d x, Vector3d y, Vector3d z, double[] heights, double chamfer)
    {
        var (sine, cosine) = Math.SinCos(.08);
        (double U, double V)[] coordinates =
            [Rotate(-10, 1), Rotate(10, -1), Rotate(-10, -1), (5, 2), Rotate(0, -1), (5 + Math.Cos(chamfer), 2 - Math.Sin(chamfer))];
        return coordinates.Select((pair, index) => x.Scale(pair.U).Add(y.Scale(pair.V)).Add(z.Scale(heights[index])).AsPoint()).ToArray();

        (double U, double V) Rotate(double u, double v) => (u * cosine - v * sine, u * sine + v * cosine);
    }

    private static async Task Compare(PointSetBounds3d actual, double[] row, double tolerance)
    {
        var size = actual.Oriented.Size;
        var center = actual.Centroid;
        await CompareCoordinates([.. BoundsRow(actual.AxisAligned), center.X, center.Y, center.Z,
            Math.Min(size.X, size.Y), Math.Max(size.X, size.Y), size.Z, actual.Oriented.BaseArea], row[..13], tolerance);
        var expectedAxis = new Vector3d(row[13], row[14], row[15]);
        await Assert.That(Math.Abs(actual.Oriented.Basis.Third.Dot(expectedAxis))).IsEqualTo(1d).Within(1e-10);
    }

    private static double[] BoundsRow(Bounds3d bounds) => [bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z];

    private static async Task CompareCoordinates(double[] actual, double[] expected, double tolerance)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance);
    }
}
