// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises nurbs/offset_field.rs::{on_net, moved_points, apply, moved_sides}
// and the single descending pass in nurbs/srf_tool/p1.rs::insert_knots.

namespace TedToolkit.Geometry.Tests;

internal sealed class AuthoredOffsetFieldParityTests
{
    private static readonly double[] Open = [0, 1, 2, 3, 4, 5, 6, 7, 8];
    private static readonly double[] Broken = [0, 1, 2, 2, 2, 3, 4, 4, 4, 5, 6, 6, 6, 7, 8];
    private static readonly double[] Linear = [0, 0, 1, 1];

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_replay_cartesian_vectors_on_new_weights_at_both_active_ends_and_each_lip(bool transpose)
    {
        var source = Net(Broken, transpose, Enumerable.Repeat(2d, 24).ToArray());
        var authored = source.CreateOffsetField([Move(2, 0, 3), Move(5, 0, 4), Move(6, 1, 6), Move(9, 1, 5)]);
        var field = new SplineOffsetField(authored.DegreeU, authored.DegreeV,
            authored.KnotsU, authored.KnotsV, authored.Vectors);
        double[] chart = [.. Broken.Select(k => 2 * k - 8)];
        double[] height = [-3, -3, 5, 5];
        var weights = Enumerable.Repeat(1d, 24).ToArray();
        weights[10] = 3;
        weights[13] = 5;
        var target = Net(chart, transpose, weights, height);
        await Assert.That(field.IsOnNet(target)).IsTrue();
        var edit = field.Apply(target);
        var result = transpose ? edit.SwapUV() : edit;
        await Assert.That(result.Weights.SequenceEqual(weights)).IsTrue();
        await Assert.That(result.KnotsU.SequenceEqual(chart)).IsTrue();
        await Assert.That(result.KnotsV.SequenceEqual(height)).IsTrue();
        await Assert.That(result.Evaluate(-4, -3).Z).IsEqualTo(3d);
        await Assert.That(result.Evaluate(4, 5).Z).IsEqualTo(5d);
        // At the break the two rows have independent projective denominators.
        // The left row moves 4*3/(3+1) and the right row moves 6*5/(1+5).
        var left = result.EvaluateWithDerivatives(0, 1, SplineKnotSide.Left, SplineKnotSide.Right).Point;
        var right = result.EvaluateWithDerivatives(0, 1, SplineKnotSide.Right, SplineKnotSide.Right).Point;
        await Assert.That(left.Z).IsEqualTo(3d).Within(1e-12);
        await Assert.That(right.Z).IsEqualTo(5d).Within(1e-12);
        await Assert.That(target.GetMovedSides(edit)).IsEqualTo(SurfaceBoundarySides.All);
        await Assert.That(target.ControlPoints.ToArray().All(point => point.Z == 0)).IsTrue();

        // Exterior rows still own offsets, but their supports end at the
        // active interval. Neither clamped end reads a hidden row.
        var outside = source.CreateOffsetField([Move(1, 0, 7), Move(11, 1, 9)]).Apply(target);
        await Assert.That(target.GetMovedSides(outside)).IsEqualTo(SurfaceBoundarySides.None);
        var hidden = transpose ? outside.SwapUV() : outside;
        await Assert.That(hidden.ControlPoints[2].Z).IsEqualTo(7d);
        await Assert.That(hidden.ControlPoints[23].Z).IsEqualTo(9d);

        SurfaceControlPointOffset Move(int row, int column, double z) =>
            new(transpose ? new(column, row) : new(row, column), new(0, 0, z));
    }

    [Test]
    public async Task Should_match_the_authored_normalized_chart_before_snapping_or_inserting_any_weighted_knot()
    {
        var source = Net(Broken, false);
        var field = source.CreateOffsetField([new(new(6, 0), new(0, 0, 2))]);
        var weights = Enumerable.Repeat(1d, 24).ToArray();
        // Exactly 2^-40 on the normalized chart lies inside 1e-12. The
        // authored value is a larger move in model parameter units.
        var chart = (double[])Broken.Clone();
        chart[8] += Math.ScaleB(1, -37);
        var nearby = Net(chart, false, weights);
        await Assert.That(field.IsOnNet(nearby)).IsTrue();
        var edit = field.Apply(nearby);
        await Assert.That(edit.KnotsU.SequenceEqual(chart)).IsTrue();
        await Assert.That(edit.Weights.SequenceEqual(weights)).IsTrue();
        await Assert.That(edit.ControlPoints[12].Z).IsEqualTo(2d);

        chart[8] += Math.ScaleB(1, -37);
        var changed = Net(chart, false, weights);
        await Assert.That(field.IsOnNet(changed)).IsFalse();
        await Assert.That(() => field.Apply(changed)).Throws<ArgumentException>();

        // Explicit all-one weights still select the rational on-net rule.
        // The same degree and control count cannot excuse a relocated copy
        // at an active end, even on a field whose vectors are all zero.
        var altered = (double[])Broken.Clone();
        altered[4] = 3;
        var different = Net(altered, false, weights);
        var still = source.CreateOffsetField([]);
        await Assert.That(still.IsZero).IsTrue();
        await Assert.That(() => still.Apply(different)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_merge_both_open_ends_and_both_lips_in_one_batch(bool transpose, bool refineField)
    {
        var sparse = Net(Open, transpose);
        var split = Net(Broken, transpose);
        // For P_i = i on [0..8], the quadratic is u - 1.5. The descending
        // merge retains both exterior controls, duplicates the active end
        // stations and places an independent control on each side of 4.
        double[] refined = [0, .5, .5, 1, 2, 2.5, 2.5, 3, 4, 4.5, 4.5, 5];
        var edits = new List<SurfaceControlPointOffset>();
        for (var i = 0; i < (refineField ? 6 : 12); i++)
        {
            var z = refineField ? i : i < 6 ? 0 : 3;
            edits.Add(new(transpose ? new(0, i) : new(i, 0), new(0, 0, z)));
        }
        var field = (refineField ? sparse : split).CreateOffsetField(edits.ToArray());
        var target = refineField ? split : sparse;
        var replay = field.Apply(target);
        var result = transpose ? replay.SwapUV() : replay;
        await Assert.That(result.KnotsU.SequenceEqual(Broken)).IsTrue();
        await Assert.That(result.ActiveSurfaceBounds).IsEqualTo((transpose ? target.SwapUV() : target).ActiveSurfaceBounds);
        var net = result.ControlPoints.ToArray();
        for (var i = 0; i < refined.Length; i++)
        {
            var x = refineField ? i : refined[i];
            var z = refineField ? refined[i] : i < 6 ? 0 : 3;
            await Assert.That(net[2 * i]).IsEqualTo(new Point3d(x, 0, z));
            await Assert.That(net[2 * i + 1]).IsEqualTo(new Point3d(x, 1, 0));
        }
        var left = result.EvaluateWithDerivatives(4, .25, SplineKnotSide.Left, SplineKnotSide.Right).Point;
        var right = result.EvaluateWithDerivatives(4, .25, SplineKnotSide.Right, SplineKnotSide.Right).Point;
        await Assert.That(left.Z).IsEqualTo(refineField ? 1.875 : 0);
        await Assert.That(right.Z).IsEqualTo(refineField ? 1.875 : 2.25);
        await Assert.That(() => transpose ? sparse.InsertKnotsV([4, 4, 4]) : sparse.InsertKnotsU([4, 4, 4]))
            .Throws<ArgumentException>();
        foreach (var end in new[] { 2d, 6d })
            await Assert.That(() => transpose ? sparse.InsertKnotsV([end]) : sparse.InsertKnotsU([end]))
                .Throws<ArgumentException>();
    }

    private static BSplineSurface Net(double[] knots, bool transpose, double[]? weights = null, double[]? cross = null)
    {
        var points = new Point3d[2 * (knots.Length - 3)];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(i / 2, i % 2, 0);
        var surface = BSplineSurface.FromControlNet(2, 1, points, knots, cross ?? Linear, weights ?? []);
        return transpose ? surface.SwapUV() : surface;
    }
}
