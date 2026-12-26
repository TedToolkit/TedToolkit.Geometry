// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::tests::{smooth_steps_points_toward_their_neighbours_in_one_undo_step,
// smooth_moves_the_mirror_side_alike_and_scales_by_weight,smooth_keeps_the_rim_of_a_form_surface}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormSmoothSelectionParityTests
{
    private const int Left = 11;
    private const int Centre = 12;
    private const int Right = 13;

    /// <summary>Exercises the default half step, the all-visible selection, and the tangent-only edit.</summary>
    [Test]
    public async Task Should_pick_visible_face_corners_when_the_request_has_no_indices()
    {
        var cage = Sheet(5, [new(Centre, new(0, 0, 6))]);
        await Assert.That(cage.TrySmoothSelection([Centre], out var half)).IsTrue();
        await Check(half, new FormControlMove(Centre, new(0, 0, 3)));
        await Assert.That(cage.TrySmoothSelection([], out var all, strength: 1)).IsTrue();
        await Check(all, new(7, new(0, -10, 1.5)), new(Left, new(-10, 0, 1.5)),
            new(Centre, default), new(Right, new(10, 0, 1.5)), new(17, new(0, 10, 1.5)));

        var selectable = Enumerable.Repeat(true, 25).ToArray();
        selectable[Centre] = false;
        await Assert.That(cage.TrySmoothSelection([], out var limited, weights: [], strength: 1, selectable: selectable)).IsTrue();
        await Check(limited, new(7, new(0, -10, 1.5)), new(Left, new(-10, 0, 1.5)),
            new(Right, new(10, 0, 1.5)), new(17, new(0, 10, 1.5)));
        await Reject(cage, [Centre], selectable: selectable);
        await Assert.That(cage.Controls[Centre]).IsEqualTo(new Point3d(0, 0, 6));

        var shifted = Sheet(5, [new(Centre, new(4, 0, 6))]);
        await Assert.That(shifted.TrySmoothSelection([Centre], out var even, mode: FormCageSmoothing.EvenOut, strength: 1)).IsTrue();
        await Check(even, new FormControlMove(Centre, new(0, 0, 6)));
    }

    /// <summary>Checks that both mirror images see the same step before their centre moves again.</summary>
    [Test]
    public async Task Should_expand_the_partner_set_before_smoothing_and_share_the_larger_weight_in_either_order()
    {
        var cage = Sheet(5, [new(Left, new(-10, 0, 6)), new(Right, new(10, 0, 6))]);
        var partners = Enumerable.Range(0, 25).Select(i => i / 5 * 5 + 4 - i % 5).ToArray();
        await Assert.That(cage.TrySmoothSelection([Left, Centre], out var twice, strength: 1, iterations: 2,
            mirrorPartners: partners)).IsTrue();
        await Check(twice, new(Left, new(-10, 0, .75)), new(Right, new(10, 0, .75)));
        await Assert.That(cage.TrySmoothSelection([Left], out var half, weights: [.5], strength: 1,
            mirrorPartners: partners)).IsTrue();
        await Check(half, new(Left, new(-10, 0, 3)), new(Right, new(10, 0, 3)));
        foreach (var weights in new ImmutableArray<double>[] { [.5, 1], [1, .5] })
        {
            await Assert.That(cage.TrySmoothSelection([Left, Right], out var shared, weights, strength: 1,
                mirrorPartners: partners)).IsTrue();
            await Check(shared, new(Left, new(-10, 0, 0)), new(Right, new(10, 0, 0)));
        }

        // Sharing also precedes the profile's boundary hold. The retained
        // guide supplies its full weight but cannot move with its free copy.
        await Assert.That(cage.TrySmoothSelection([Right, Left], out var free, [0, 1], strength: 1,
            mirrorPartners: partners, fixedBoundary: [Left])).IsTrue();
        await Check(free, new FormControlMove(Right, new(10, 0, 0)));
        await Reject(cage, [Left, Right], [-1, 1], partners: partners);
        await Reject(cage, [Left, Right], [.5, 2], partners: partners);
    }

    /// <summary>Removes the profile boundary after selection while retaining its points in the stencil.</summary>
    [Test]
    public async Task Should_hold_the_form_surface_rim_even_where_an_ordinary_edge_can_slide()
    {
        var sheet = Sheet(3, [new(1, new(1, -10, 0)), new(4, new(1, 0, 1))]);
        int[] rim = [0, 1, 2, 3, 5, 6, 7, 8];
        await Assert.That(sheet.TrySmoothSelection([1], out var free, strength: 1)).IsTrue();
        await Check(free, new FormControlMove(1, new(0, -10, 0)));
        await Assert.That(sheet.TrySmoothSelection([1], out var held, fixedBoundary: rim)).IsFalse();
        await Assert.That(held.Length).IsEqualTo(0);
        await Assert.That(sheet.TrySmoothSelection([], out var inner, strength: 1, fixedBoundary: rim)).IsTrue();
        await Check(inner, new FormControlMove(4, new(.25, 0, 0)));
        await Assert.That(sheet.Controls[1]).IsEqualTo(new Point3d(1, -10, 0));
    }

    /// <summary>Checks invalid picks and weights before copying partners or discarding fixed controls.</summary>
    [Test]
    public async Task Should_refuse_bad_requests_and_no_change_without_publishing_moves()
    {
        var cage = Sheet(5, [new(Centre, new(0, 0, 6))]);
        await Reject(cage, [Centre], []);
        await Reject(cage, [Centre], [1, 1]);
        await Reject(cage, [], [1]);
        await Reject(cage, [Centre], [double.NaN]);
        await Reject(cage, [Centre], [double.PositiveInfinity]);
        await Reject(cage, [Centre], [0]);
        await Reject(cage, [Centre, Centre], [0, 1]);
        await Reject(cage, [999_999]);
        await Reject(cage, [-1]);
        await Reject(cage, [0]);
        await Reject(cage, [14], iterations: 3);
        await Reject(cage, [Centre], mode: FormCageSmoothing.EvenOut);
        await Reject(cage, [Centre], iterations: 0);
        await Reject(cage, [Centre], iterations: 101);
        await Reject(cage, [Centre], strength: 0);
        await Reject(cage, [Centre], strength: 1.5);
        await Reject(cage, [Centre], selectable: [true]);
        await Reject(cage, [Centre], partners: [1, 1]);
        await Reject(cage, [Centre], partners: [25]);
        await Assert.That(cage.Controls[Centre]).IsEqualTo(new Point3d(0, 0, 6));
    }

    private static FormControlCage3d Sheet(int count, FormControlMove[] edits)
    {
        var points = new Point3d[count * count];
        var faces = new List<CageQuad>();
        for (var j = 0; j < count; j++)
            for (var i = 0; i < count; i++)
            {
                var id = j * count + i;
                points[id] = new(10 * (i - count / 2), 10 * (j - count / 2), 0);
                if (i + 1 < count && j + 1 < count)
                    faces.Add(new(id, id + 1, id + count + 1, id + count));
            }
        foreach (var move in edits)
            points[move.Index] = move.Position;
        return new(points, faces.ToArray());
    }

    private static async Task Check(FormControlMove[] actual, params FormControlMove[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var k = 0; k < expected.Length; k++)
        {
            await Assert.That(actual[k].Index).IsEqualTo(expected[k].Index);
            await Assert.That(actual[k].Position.OffsetFrom(expected[k].Position).Length).IsLessThan(1e-10);
        }
    }

    private static async Task Reject(FormControlCage3d cage, int[] vertices, ImmutableArray<double> weights = default,
        int iterations = 1, double strength = 1, FormCageSmoothing mode = FormCageSmoothing.Smooth,
        bool[]? selectable = null, int[]? partners = null)
    {
        var ok = cage.TrySmoothSelection(vertices, out var moves, weights, mode, strength, iterations,
            selectable ?? [], partners ?? []);
        await Assert.That(ok).IsFalse();
        await Assert.That(moves.Length).IsEqualTo(0);
    }
}
