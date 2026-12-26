// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-nurbs/src/tspline/tests.rs::analysis_suitability_follows_t_junction_extensions.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineSuitabilityParityTests
{
    [Test]
    public async Task Should_accept_a_regular_cage_and_an_isolated_horizontal_junction()
    {
        var flat = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        await Assert.That(flat.IsAnalysisSuitable).IsTrue();
        // Native t_mesh() is 7 by 7 with row 3 ending at column 3.
        // Its sole horizontal extension includes indices 2 through 5.
        var shortRow = Grid(7, 3, 3, 3, 3);
        await Assert.That(shortRow.IsRegular).IsFalse();
        await Assert.That(shortRow.IsAnalysisSuitable).IsTrue();
        var junction = shortRow.GetLocalKnots(24).U;
        await Assert.That((junction[1], junction[4])).IsEqualTo((2d, 5d));
    }

    [Test]
    public async Task Should_detect_the_crossing_even_where_neither_authored_run_reaches_it()
    {
        // The ray along row 4 misses column 5. The one up column 5
        // misses row 4. Their closed extensions cross at (5,4).
        var crossing = Grid(9, 3, 3, 4, 4, 5, 0, 3);
        await Assert.That(crossing.IsRegular).IsFalse();
        var row = crossing.GetLocalKnots(40).U;
        var column = crossing.GetLocalKnots(32).V;
        await Assert.That((row[1], row[4])).IsEqualTo((3d, 7d));
        await Assert.That((column[1], column[4])).IsEqualTo((2d, 6d));
        await Assert.That(crossing.IsAnalysisSuitable).IsFalse();
        await Assert.That(crossing.Evaluate(5, 4).IsFinite).IsTrue();
    }

    [Test]
    public async Task Should_count_an_endpoint_shared_by_two_extensions_using_the_degree_of_each_direction()
    {
        // Row 4 ends at column 4. Column 3 starts directly on that row.
        // Its downward extension ends at that start with linear V. A cubic
        // U extension reaches back to column 3 while a linear U one stops at 4.
        var touching = Grid(9, 3, 1, 4, 4, 3, 4, 8);
        var clear = Grid(9, 1, 1, 4, 4, 3, 4, 8);
        await Assert.That(touching.IsAnalysisSuitable).IsFalse();
        await Assert.That(clear.IsAnalysisSuitable).IsTrue();
        await Assert.That(Grid(9, 1, 3, 4, 4, 3, 4, 8).IsAnalysisSuitable).IsTrue();
    }

    [Test]
    public async Task Should_recheck_the_edited_mesh_and_allow_tensor_completion_of_an_unsuitable_cross()
    {
        var cage = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var split = cage.SplitCells([new(1.5, 1.5)]);
        // The two inward edge extensions terminate at the inserted centre.
        await Assert.That(split.IsAnalysisSuitable).IsFalse();
        var completed = split.AsOneTensor();
        await Assert.That(completed.IsRegular).IsTrue();
        await Assert.That(completed.IsAnalysisSuitable).IsTrue();
        await Assert.That(completed.Evaluate(1.25, 1.25).OffsetFrom(split.Evaluate(1.25, 1.25)).Length).IsLessThan(1e-10);
        var merged = split.MergeCells([new(1.25, 1.25), new(1.75, 1.25), new(1.25, 1.75), new(1.75, 1.75)]);
        await Assert.That(merged.IsAnalysisSuitable).IsTrue();
        await Assert.That(split.IsAnalysisSuitable).IsFalse();
    }

    [Test]
    public async Task Should_reach_the_last_index_at_both_mesh_limits_without_turning_short_runs_into_full_lines()
    {
        // Both mesh limits are inclusive. Every short column reaches row 1,
        // every short row reaches column 1. Each ray skips the whole central void.
        const int width = 4096;
        const int height = 256;
        var runs = new TSplineRun[width + height];
        for (var i = 0; i < width; i++)
            runs[i] = new(true, i, 0, i < 2 || i == width - 1 ? height - 1 : 1);
        for (var j = 0; j < height; j++)
            runs[width + j] = new(false, j, 0, j < 2 || j == height - 1 ? width - 1 : 1);
        var vertical = Sequence(height);
        var count = 2 * width + 2 * (height - 3) + 3;
        var points = new Point3d[count];
        var weights = Enumerable.Repeat(1d, count).ToArray();
        var cage = new TSplineSurface3d(1, 1, Sequence(width), vertical, runs, points, weights);
        await Assert.That(cage.IsAnalysisSuitable).IsFalse();
        await Assert.That(cage.GetLocalKnots(width + 2).V[^1]).IsEqualTo(255d);
        await Assert.That(cage.GetLocalKnots(2 * width + 1).U[^1]).IsEqualTo(4095d);
        await Assert.That(() => new TSplineSurface3d(1, 1, Sequence(width), Sequence(height + 1),
            runs, points, weights)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_identify_frame_controls_and_closed_extensions_in_the_authored_index_space()
    {
        var shortRow = Grid(7, 3, 3, 3, 3);
        await Assert.That(shortRow.GetVertexIndex(3, 3)).IsEqualTo(24);
        await Assert.That(shortRow.GetVertexIndex(4, 3)).IsNull();
        await Assert.That(shortRow.GetVertexIndex(0, 0)).IsEqualTo(0);
        await Assert.That(shortRow.GetVertexIndex(7, 0)).IsNull();
        await Assert.That(shortRow.GetVertexIndex(-1, 0)).IsNull();
        await Assert.That(shortRow.GetVertexIndex(1, int.MaxValue)).IsNull();
        var junction = shortRow.GetJunctionExtensions().Single();
        await Assert.That(junction.Vertex).IsEqualTo(24);
        await Assert.That(junction.Extension).IsEqualTo(new TSplineRun(false, 3, 2, 5));

        var crossing = Grid(9, 3, 3, 4, 4, 5, 0, 3);
        var rays = crossing.GetJunctionExtensions();
        await Assert.That(rays.Length).IsEqualTo(2);
        await Assert.That(rays[0]).IsEqualTo((32, new TSplineRun(true, 5, 2, 6)));
        await Assert.That(rays[1]).IsEqualTo((40, new TSplineRun(false, 4, 3, 7)));
        await Assert.That(crossing.GetVertexIndex(5, 4)).IsNull();
        await Assert.That(crossing.AsOneTensor().GetJunctionExtensions().Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_separate_crossings_from_segments_and_trace_the_local_knot_line_indices()
    {
        var surface = Grid(7, 3, 3, 3, 3);
        await Assert.That(surface.HasMeshEdge(3, 3, true)).IsFalse();
        await Assert.That(surface.HasMeshEdge(4, 3, false)).IsTrue();
        await Assert.That(surface.HasMeshEdge(6, 3, true)).IsFalse();
        await Assert.That(surface.HasMeshEdge(3, 6, false)).IsFalse();
        await Assert.That(surface.HasMeshEdge(7, 2, true)).IsFalse();
        await Assert.That(surface.HasMeshEdge(int.MaxValue, -1, false)).IsFalse();
        await Assert.That(surface.GetVertexParameter(24)).IsEqualTo(new Point2d(3, 3));
        await Assert.That(surface.GetVertexParameter(0)).IsEqualTo(default(Point2d));
        await Assert.That(surface.GetVertexParameter(surface.ControlPoints.Length)).IsNull();
        await Assert.That(surface.GetVertexParameter(-1)).IsNull();
        var rays = surface.GetLocalKnotIndices(29);
        await Assert.That(rays.V.SequenceEqual(new[] { 1, 2, 4, 5, 6 })).IsTrue();
        rays.V[0] = 37;
        await Assert.That(surface.GetLocalKnotIndices(29).V[0]).IsEqualTo(1);
    }

    private static TSplineSurface3d Grid(int n, int degreeU, int degreeV, int shortRow, int lastColumn,
        int shortColumn = -1, int start = 0, int end = 0)
    {
        var runs = new TSplineRun[2 * n];
        for (var k = 0; k < n; k++)
        {
            runs[k] = k == shortColumn ? new(true, k, start, end) : new(true, k, 0, n - 1);
            runs[n + k] = new(false, k, 0, k == shortRow ? lastColumn : n - 1);
        }
        var points = new List<Point3d>();
        for (var j = 0; j < n; j++)
            for (var i = 0; i < n; i++)
                if ((j != shortRow || i <= lastColumn) && (i != shortColumn || start <= j && j <= end))
                    points.Add(new(i, j, 0));
        var grid = Sequence(n);
        return new(degreeU, degreeV, grid, grid, runs, points.ToArray(), Enumerable.Repeat(1d, points.Count).ToArray());
    }

    private static double[] Sequence(int count) => Enumerable.Range(0, count).Select(i => (double)i).ToArray();
}
