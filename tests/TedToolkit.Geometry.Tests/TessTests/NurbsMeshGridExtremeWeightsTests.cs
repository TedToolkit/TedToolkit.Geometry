using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsMeshGridExtremeWeightsTests
{
    [Test]
    [Arguments("subnormal")]
    [Arguments("large")]
    [Arguments("mixed")]
    [Arguments("overflow")]
    [Arguments("min-subnormal")]
    [Arguments("subnormal-refinement")]
    public async Task Should_match_pinned_homogeneous_grid_vertices_at_extreme_weights(string name)
    {
        Point3d[] controls =
        [
            new(1.1, 2.25, 3.3), new(1.4, 4.25, 4.6), new(3.2, 2.75, 4.1), new(3.5, 4.75, 6.9),
        ];
        double[] weights = name switch
        {
            "subnormal" => [1e-310, 2e-310, 3e-310, 4e-310],
            "large" => [1e300, 2e300, 3e300, 4e300],
            "mixed" => [1e-280, 2e-280, 1e280, 1e280],
            "overflow" => [1e308, 1e308, 1e308, 1e308],
            "min-subnormal" or "subnormal-refinement" => [double.Epsilon, double.Epsilon, double.Epsilon, double.Epsilon],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        if (name == "min-subnormal")
            controls = Array.ConvertAll(controls, point => new Point3d(point.X * .0625, point.Y * .0625, point.Z * .0625));

        var surface = new BSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1], weights);
        NurbsTrimVertex[] boundary =
        [
            new(new(0, 0), controls[0]), new(new(1, 0), controls[2]),
            new(new(1, 1), controls[3]), new(new(0, 1), controls[1]),
        ];
        var mesh = NurbsSurfaceTessellator.Tessellate(surface, [boundary], 100, minimumCells: 4,
            maximumDivisionsPerSpan: 4);

        // The pinned mesh_trimmed fixture records interior vertices evaluated by trim.rs::eval_rows.
        var observations = await SolidCoreReference.ReadObservations("nurbs_mesh_extreme_weights",
            "TEDTOOLKIT_NURBS_MESH_EXTREME_WEIGHTS_REFERENCE");
        var topology = observations[$"{name}-mesh"];
        await Assert.That(mesh.GridSize).IsEqualTo(((int)topology[0], (int)topology[1]));
        await Assert.That(mesh.Triangles.Length).IsEqualTo((int)topology[2]);
        await Assert.That(mesh.RefinedLines).IsEqualTo((int)topology[3]);

        var expected = observations[$"{name}-vertices"];
        var kinds = observations[$"{name}-vertex-kinds"];
        // Trim loops are nudged off the grid, so only exact interior stations are row samples.
        var interior = mesh.Vertices.Where(vertex =>
            (vertex.Parameters.X is .25 or .5 or .75) && (vertex.Parameters.Y is .25 or .5 or .75)).ToArray();
        await Assert.That(expected.Length).IsEqualTo(9 * 5);
        await Assert.That(kinds.Length).IsEqualTo(expected.Length);
        await Assert.That(interior.Length).IsEqualTo(9);
        for (var i = 0; i < expected.Length; i += 5)
        {
            var uv = new Point2d(expected[i], expected[i + 1]);
            await Assert.That(new Point2d(kinds[i], kinds[i + 1])).IsEqualTo(uv);
            var position = interior.Single(vertex => vertex.Parameters == uv).Position;
            var actualBits = (Bits(position.X), Bits(position.Y), Bits(position.Z));
            var expectedBits = (ExpectedBits(i + 2), ExpectedBits(i + 3), ExpectedBits(i + 4));
            await Assert.That(actualBits).IsEqualTo(expectedBits).Because($"grid position at ({uv.X:R}, {uv.Y:R})");
        }

        // JSON stores nonfinite classes separately, and NaN payloads vary by runtime.
        long ExpectedBits(int index) => Bits(kinds[index] switch
        {
            0 => expected[index],
            1 => double.NaN,
            2 => double.PositiveInfinity,
            3 => double.NegativeInfinity,
            _ => throw new InvalidDataException($"Unknown native coordinate classification {kinds[index]}."),
        });
        static long Bits(double value) => BitConverter.DoubleToInt64Bits(double.IsNaN(value) ? double.NaN : value);
    }
}
