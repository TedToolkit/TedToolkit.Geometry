// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rational strip, row-order tie and independent cache tests in surface/surface_point_solve/p1.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class ControlNetCellIndexTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(1d)]
    public async Task Should_prune_control_cells_without_dropping_collapsed_rational_triangles(double width)
    {
        var surface = CreateStrip(256, (i, j) => new(i, width * j, 0), rational: true);
        var seed = surface.ReadControlNetPointSeed(new(250.25, 0, 1), surface.ActiveSurfaceBounds);

        await Assert.That((seed.IndexU, seed.IndexV)).IsEqualTo((250, 0));
        await Assert.That(seed.Parameters.X).IsEqualTo(250.25).Within(1e-12);
        await Assert.That(seed.Parameters.Y).IsEqualTo(0d).Within(1e-12);
        await Assert.That(seed.Distance).IsEqualTo(1d).Within(1e-12);
        await Assert.That(seed.AverageSpacing).IsEqualTo((512d + 257 * width) / 769).Within(1e-12);
        await Assert.That(seed.IsSuspicious).IsTrue();
        await Assert.That(seed.CellsExamined).IsEqualTo(16);
    }

    [Test]
    public async Task Should_keep_the_first_row_order_seed_when_the_later_block_is_closer()
    {
        // Both strips contain the same nearest point. The later block's raised tip encloses the query height.
        var surface = CreateStrip(128, (i, j) => new(i <= 16 ? i : 32 - i, j, i >= 32 ? 2 : 0));
        var seed = surface.ReadControlNetPointSeed(new(15.75, .25, 1), surface.ActiveSurfaceBounds);

        await Assert.That((seed.IndexU, seed.IndexV)).IsEqualTo((15, 0));
        await Assert.That(seed.Parameters.X).IsEqualTo(15.75).Within(1e-12);
        await Assert.That(seed.Parameters.Y).IsEqualTo(.25).Within(1e-12);
        await Assert.That(seed.Distance).IsEqualTo(1d).Within(1e-12);
        await Assert.That(seed.CellsExamined).IsEqualTo(32);
    }

    [Test]
    public async Task Should_use_the_exhaustive_seed_when_the_controls_exceed_the_index_range()
    {
        const double translation = 2e12;
        var surface = CreateStrip(256, (i, j) => new(i == 0 ? translation : i, j, 0), rational: true);
        var seed = surface.ReadControlNetPointSeed(new(250.25, 0, 1), surface.ActiveSurfaceBounds);

        await Assert.That(seed.CellsExamined).IsEqualTo(256);
    }

    [Test]
    public async Task Should_keep_the_public_projection_and_build_independent_blocks_for_transformed_surfaces()
    {
        var surface = CreateStrip(256, (i, j) => new(i, j, 0), rational: true);
        var target = new Point3d(250.25, .25, 1);
        // The control cell has affine fraction .25. The rational spline with weights 1 and 2 reaches it at 1/7.
        await Assert.That(surface.TryDropPoint(target, out var drop, mode: SurfacePointDropMode.Normal)).IsTrue();
        await Assert.That(drop.Parameters.X).IsEqualTo(250 + 1d / 7).Within(1e-9);
        await Assert.That(drop.Parameters.Y).IsEqualTo(.25).Within(1e-9);
        await Assert.That(drop.Point.OffsetFrom(new(250.25, .25, 0)).Length).IsLessThan(1e-9);
        await Assert.That(drop.Distance).IsEqualTo(1d).Within(1e-10);

        var before = surface.ReadControlNetPointSeed(target, surface.ActiveSurfaceBounds);
        var moved = surface.Transform(Transform3d.FromFrame(Frame3d.Identity.Translate(new(0, 0, 3))));
        var translated = moved.ReadControlNetPointSeed(target, moved.ActiveSurfaceBounds);
        var after = surface.ReadControlNetPointSeed(target, surface.ActiveSurfaceBounds);
        await Assert.That(translated.Distance).IsEqualTo(2d).Within(1e-12);
        await Assert.That(translated.CellsExamined).IsEqualTo(16);
        await Assert.That(after).IsEqualTo(before);
    }

    private static BSplineSurface CreateStrip(int cells, Func<int, int, Point3d> point, bool rational = false)
    {
        var controls = new Point3d[2 * (cells + 1)];
        var weights = rational ? new double[controls.Length] : [];
        var knots = new double[cells + 3];
        for (var i = 0; i <= cells; i++)
        {
            knots[i + 1] = i;
            for (var j = 0; j < 2; j++)
            {
                var index = 2 * i + j;
                controls[index] = point(i, j);
                if (rational)
                    weights[index] = 1 + i % 2;
            }
        }
        knots[^1] = cells;
        return new(1, 1, controls, knots, [0, 0, 1, 1], weights);
    }
}
