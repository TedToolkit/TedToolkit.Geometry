// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapted from form_cage/smooth.rs::a_lifted_point_steps_toward_the_average_of_its_neighbours
// through solidcore-ops/src/form_cage.rs::smooth_points.

using System.Collections.Immutable;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCageSmoothingTests
{
    [Test]
    public async Task Should_return_only_the_moved_indices_without_renumbering_the_cage()
    {
        Coordinate3[] grid =
        [
            new(0, 0, 0), new(10, 0, 0), new(20, 0, 0),
            new(0, 10, 0), new(10, 10, 6), new(20, 10, 0),
            new(0, 20, 0), new(10, 20, 0), new(20, 20, 0),
        ];
        ImmutableArray<ImmutableArray<int>> faces = [[0, 1, 4, 3], [1, 2, 5, 4], [3, 4, 7, 6], [4, 5, 8, 7]];
        var level = new FormCageSmoothLevel(faces, [], [new(4, .5), new(0, 1), new(1, 1)]);
        await Assert.That(FormCageOperations.TrySmoothControls(grid, [level], FormCageSmoothing.Smooth, 1, 1,
            out var moved)).IsTrue();
        await Assert.That(moved.Length).IsEqualTo(1);
        await Assert.That(moved[0]).IsEqualTo(new FormControlMoveRecord(4, new(10, 10, 3)));
        await Assert.That(grid[4].Z).IsEqualTo(6d);

        var held = new FormCageSmoothLevel(faces, [], [new(4, 0)]);
        await Assert.That(FormCageOperations.TrySmoothControls(grid, [held], FormCageSmoothing.Smooth, 1, 1,
            out var unchanged)).IsTrue();
        await Assert.That(unchanged.IsEmpty).IsTrue();
        await Assert.That(FormCageOperations.TrySmoothControls(grid, [level, held], FormCageSmoothing.Smooth, 1, 1,
            out var refused)).IsFalse();
        await Assert.That(refused.IsEmpty).IsTrue();
    }
}
