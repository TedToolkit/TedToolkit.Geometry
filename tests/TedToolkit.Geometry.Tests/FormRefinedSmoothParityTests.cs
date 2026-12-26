// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-forms/src/smooth.rs::tests with explicit evaluator and level faces.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedSmoothParityTests
{
    [Test]
    public async Task Should_follow_the_coarser_cage_using_the_evaluated_coordinates_of_its_neighbours()
    {
        var (points, coarse, skin) = RefinedSheet();
        await Assert.That(points[12].Z).IsEqualTo(1.8).Within(1e-12);
        await Assert.That(points[13].Z).IsEqualTo(.3).Within(1e-12);
        var near = coarse.FirstSteps![new(12, 13)];
        await Assert.That(points[near].Z).IsEqualTo(1.2).Within(1e-12);
        var moved = Step(points, skin, coarse);
        await Assert.That(moved.Single().Index).IsEqualTo(12);
        await Assert.That(moved.Single().Position.Z).IsEqualTo(.3).Within(1e-12);
    }

    [Test]
    public async Task Should_hold_a_vertex_pinned_at_either_depth_or_on_a_collapsed_rim()
    {
        var (points, coarse, skin) = RefinedSheet();
        await Assert.That(Step(points, skin with { Pinned = [12] }, coarse).Length).IsEqualTo(0);
        await Assert.That(Step(points, skin, coarse with { Pinned = [12] }).Length).IsEqualTo(0);
        await Assert.That(Step(points, skin, coarse, [12]).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_compare_directed_first_steps_and_allow_a_faded_crease_to_guide_its_parent()
    {
        var (points, coarse, skin) = RefinedSheet();
        var left = coarse.FirstSteps![new(12, 11)];
        var right = coarse.FirstSteps![new(12, 13)];
        var shown = skin with { Creases = [new(new(left, 12), 10), new(new(12, right), 10)] };
        await Assert.That(Step(points, shown, coarse).Length).IsEqualTo(0);
        var sharp = coarse with { Creases = [new(new(11, 12), 10), new(new(12, 13), 10)] };
        var off = sharp with { FirstSteps = sharp.FirstSteps!.SetItem(new(12, 13), 13) };
        await Assert.That(Step(points, shown, off).Length).IsEqualTo(0);
        await Assert.That(Step(points, skin, sharp).Length).IsEqualTo(0);

        // A bump moving horizontally along the original sharp run slides back
        // between the two level-zero neighbours, even when its sharpness decays.
        var row = points.ToArray();
        row[11] = new(-10, 0, 0);
        row[12] = new(2, 0, 0);
        row[13] = new(10, 0, 0);
        var faded = coarse with { Creases = [new(new(11, 12), .5), new(new(12, 13), 1)] };
        await Assert.That(Step(row, skin, faded).Single().Position).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(Step(row, shown, sharp).Single().Position).IsEqualTo(new Point3d(0, 0, 0));
    }

    [Test]
    public async Task Should_reject_an_invalid_step_or_an_ambiguous_level_without_publishing_moves()
    {
        var (points, coarse, skin) = RefinedSheet();
        var level = new FormCageSmoothSelection(coarse, [new(12, 1)]);
        var invalid = coarse with { FirstSteps = coarse.FirstSteps!.SetItem(new(12, 13), points.Length) };
        await Assert.That(FormControlCage3d.TrySmoothRefinedControls(points, skin, [level, level],
            FormCageSmoothing.Smooth, 1, 1, out var duplicate)).IsFalse();
        await Assert.That(duplicate.Length).IsEqualTo(0);
        await Assert.That(FormControlCage3d.TrySmoothRefinedControls(points, skin, [new(invalid, level.Moving), new(skin, [])],
            FormCageSmoothing.Smooth, 1, 1, out var bad)).IsFalse();
        await Assert.That(bad.Length).IsEqualTo(0);
    }

    private static FormControlMove[] Step(Point3d[] points, FormCageSmoothNet skin, FormCageSmoothNet parent,
        int[]? fixedRim = null)
    {
        if (!FormControlCage3d.TrySmoothRefinedControls(points, skin, [new(parent, [new(12, 1)]), new(skin, [])],
                FormCageSmoothing.Smooth, 1, 1, out var moved, fixedRim ?? []))
            throw new InvalidOperationException("The authored two-level cage must be accepted.");
        return moved;
    }

    private static (Point3d[] Points, FormCageSmoothNet Base, FormCageSmoothNet Skin) RefinedSheet()
    {
        var points = new Point3d[25];
        var faces = ImmutableArray.CreateBuilder<ImmutableArray<int>>();
        for (var j = 0; j <= 4; j++)
            for (var i = 0; i <= 4; i++)
            {
                var k = 5 * j + i;
                points[k] = new(10 * i - 20, 10 * j - 20, k == 12 ? 3.2 : 0);
                if (i < 4 && j < 4)
                    faces.Add([k, k + 1, k + 6, k + 5]);
            }
        var baseFaces = faces.ToImmutable();
        if (!CatmullClarkSubdivision3d.TryRefine(points, baseFaces.AsSpan(), out var child))
            throw new InvalidOperationException("Expected the regular one-step evaluator.");
        // Each child starts at its inherited vertex and walks to the
        // outgoing midpoint, the face centre and the incoming midpoint.
        var first = ImmutableDictionary.CreateBuilder<CageEdge, int>();
        for (var f = 0; f < baseFaces.Length; f++)
            for (var i = 0; i < 4; i++)
            {
                var cycle = baseFaces[f];
                var edge = new CageEdge(cycle[i], cycle[(i + 1) % 4]);
                var midpoint = child.Faces[4 * f + i][1];
                first[edge] = midpoint;
                first[new(edge.End, edge.Start)] = midpoint;
            }
        return (child.Controls.ToArray(), new(baseFaces, FirstSteps: first.ToImmutable()), new(child.Faces));
    }
}
