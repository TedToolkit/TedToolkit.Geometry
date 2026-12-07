// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts block pruning in solidcore/src/surface/surface_point_solve/cell_index.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int ControlCellsPerBlock = 16;
    private const int MinimumIndexedControlCount = 256;
    private const double MaximumIndexedControlCoordinate = 1e12;
    private Bounds3d[]? _controlCellBlocks;

    private Bounds3d[] ReadControlCellBlocks(Point3d target)
    {
        if (_controlPoints.Length < MinimumIndexedControlCount || !(target.MaximumMagnitude <= MaximumIndexedControlCoordinate))
            return [];
        return Volatile.Read(ref _controlCellBlocks) ?? LazyInitializer.EnsureInitialized(ref _controlCellBlocks, BuildControlCellBlocks);
    }

    private Bounds3d[] BuildControlCellBlocks()
    {
        foreach (var point in _controlPoints)
            if (!(point.MaximumMagnitude <= MaximumIndexedControlCoordinate))
                return [];

        var columns = ControlPointCountV - 1;
        var cells = (ControlPointCountU - 1) * columns;
        var blocks = new Bounds3d[(cells - 1) / ControlCellsPerBlock + 1];
        for (var block = 0; block < blocks.Length; block++)
        {
            var first = block * ControlCellsPerBlock;
            var end = first + Math.Min(ControlCellsPerBlock, cells - first);
            var bounds = Bounds3d.Empty;
            for (var cell = first; cell < end; cell++)
            {
                var corner = cell / columns * _countV + cell % columns;
                bounds = bounds.Include(_controlPoints[corner]).Include(_controlPoints[corner + 1])
                    .Include(_controlPoints[corner + _countV]).Include(_controlPoints[corner + _countV + 1]);
            }
            blocks[block] = bounds;
        }
        return blocks;
    }

    private static double ControlCellLowerDistance(Bounds3d bounds, Point3d target, double scale)
    {
        // Monotonic subtraction and division put each relative control between these endpoints.
        var low = bounds.Min.OffsetFrom(target).Divide(scale);
        var high = bounds.Max.OffsetFrom(target).Divide(scale);
        var separation = Math.Max(Math.Max(low.X, -high.X), Math.Max(Math.Max(low.Y, -high.Y), Math.Max(low.Z, -high.Z)));
        // The triangle or leg reconstructs a convex combination with up to two rounded coefficients.
        // Leave room for its differences, products, sums and distance rounding in relative coordinates.
        var pad = (128 * DropRoundoff) * Math.Max(low.MaximumMagnitude, high.MaximumMagnitude) + 32 * double.Epsilon;
        return Math.Max(0, separation - pad);
    }
}
