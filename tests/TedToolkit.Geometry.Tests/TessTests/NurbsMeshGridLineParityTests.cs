using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsMeshGridLineParityTests
{
    // Expectations follow the pinned nurbs-grid-mesh/src/grid.rs::grid_lines.
    [Test]
    public async Task Should_cap_the_curvature_estimate_when_the_squared_length_overflows()
    {
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1e155), new(1, 1, 1e155)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var lines = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.U, 1e155, maximumDivisionsPerSpan: 4);

        await AssertLines(lines, 1, [0, .25, .5, .75, 1]);
    }

    [Test]
    public async Task Should_multiply_the_span_width_by_the_station_before_dividing()
    {
        var surface = FlatSpan(0, .9);
        var lines = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.U, 1, .1875, 8);

        await AssertLines(lines, 0, [0, .18, .36, .54, .72, .9]);
    }

    [Test]
    public async Task Should_keep_subdivisions_that_round_to_the_same_parameter()
    {
        const double start = 1e16;
        const double end = start + 2;
        var surface = FlatSpan(start, end);
        var lines = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.U, 1, .5, 8);

        await AssertLines(lines, 0, [start, start, start, end, end]);
    }

    [Test]
    public async Task Should_clip_equal_rounding_stations_to_the_inner_window_lines()
    {
        const double start = 1e16;
        const double end = start + 2;
        var grid = NurbsMeshGrid.Create(FlatSpan(start, end), 1, minimumCells: 8);

        await Assert.That(grid.ParametersU.Length).IsEqualTo(2);
        await Assert.That(grid.ParametersU[0]).IsEqualTo(start);
        await Assert.That(grid.ParametersU[1]).IsEqualTo(end);
    }

    private static BSplineSurface FlatSpan(double start, double end) =>
        new(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [start, start, end, end], [0, 0, 1, 1]);

    private static async Task AssertLines(NurbsMeshGridLines lines, int cappedSpans, double[] expected)
    {
        await Assert.That(lines.CappedSpans).IsEqualTo(cappedSpans);
        await Assert.That(lines.Parameters.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(BitConverter.DoubleToInt64Bits(lines.Parameters[i]))
                .IsEqualTo(BitConverter.DoubleToInt64Bits(expected[i])).Because($"station {i}");
    }
}
