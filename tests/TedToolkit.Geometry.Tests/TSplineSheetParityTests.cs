// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays kernel-solidcore/src/{tspline.rs::regular_tspline_becomes_one_nurbs_face,
// backend/tsplines.rs::the_sheet_is_solidcores_own} and the lifted as_one_tensor cage.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineSheetParityTests
{
    [Test]
    public async Task Should_retain_the_authored_rational_chart_and_all_four_exact_rim_curves()
    {
        var cage = WeightedBicubic();
        var sheet = BrepPrimitives.CreateTSplineSheet(cage, oneFace: false);
        await CheckChart(cage, sheet);
        var surface = sheet.Faces[0].Surface;
        await Assert.That(surface.Weights.Length).IsEqualTo(48);
        await Assert.That(surface.KnotsU.SequenceEqual(
            new double[] { 0, 0, 0, 0, .2, .45, .5, .8, 1, 1, 1, 1 })).IsTrue();
        await Assert.That(surface.KnotsV.SequenceEqual(
            new double[] { 0, 0, 0, 0, .3, .6, 1, 1, 1, 1 })).IsTrue();
    }

    [Test]
    public async Task Should_clamp_the_hidden_frame_and_preserve_the_control_lift_by_completing_the_cross()
    {
        var flat = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var sheet = BrepPrimitives.CreateTSplineSheet(flat);
        await CheckChart(flat, sheet);
        await Assert.That(sheet.Tolerance).IsEqualTo(Math.Sqrt(100 * 100 + 60 * 60) * 1e-6).Within(1e-16);
        await Assert.That(sheet.Faces[0].Plane).IsNull();
        await Assert.That(sheet.Faces[0].Surface.Evaluate(1.5, 2.5).OffsetFrom(new(37.5, 37.5, 0)).Length).IsLessThan(1e-12);

        var split = flat.SplitCells([new(1.5, 1.5)]);
        var lifted = split.MoveControlPoints([new(30, new(0, 0, 7))]);
        var direct = BrepPrimitives.CreateTSplineSheet(lifted, tolerance: 1e-6);
        var throughTensor = BrepPrimitives.CreateTSplineSheet(lifted.AsOneTensor(), oneFace: false, tolerance: 1e-6);
        await Assert.That(direct.Tolerance).IsEqualTo(1e-6);
        await Assert.That(direct.Faces[0].Surface.ControlPoints.SequenceEqual(throughTensor.Faces[0].Surface.ControlPoints)).IsTrue();
        await Assert.That(direct.Faces[0].Surface.Evaluate(2.5, 2).Z).IsGreaterThan(0d);
        await Assert.That(lifted.IsRegular).IsFalse();
        await CheckChart(lifted, direct);
    }

    [Test]
    public async Task Should_validate_the_model_tolerance_and_cancel_before_refinement()
    {
        var cage = TSplineSurface3d.CreateFlat(10, 8, 4, 4).SplitCells([new(1.5, 1.5)]);
        await Assert.That(() => BrepPrimitives.CreateTSplineSheet(null!)).Throws<ArgumentNullException>();
        foreach (var value in new[] { -1d, double.NaN, double.PositiveInfinity })
            await Assert.That(() => BrepPrimitives.CreateTSplineSheet(cage, tolerance: value)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepPrimitives.CreateTSplineSheet(cage, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static async Task CheckChart(TSplineSurface3d cage, Brep sheet)
    {
        await Assert.That(sheet.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(sheet.IsManifoldSolid).IsFalse();
        await Assert.That(sheet.Shells.Length).IsEqualTo(1);
        await Assert.That(sheet.Shells[0].Faces.Length).IsEqualTo(2);
        await Assert.That((sheet.Faces.Length, sheet.Edges.Length, sheet.Vertices.Length)).IsEqualTo((1, 4, 4));
        var face = sheet.Faces[0];
        await Assert.That(face.FirstSideIsReversed).IsFalse();
        var patch = face.Surface;
        var bounds = cage.ActiveSurfaceBounds;
        await Assert.That(patch.ActiveSurfaceBounds).IsEqualTo(bounds);
        await Assert.That(patch.KnotsU[0]).IsEqualTo(bounds.Min.X);
        await Assert.That(patch.KnotsU[^1]).IsEqualTo(bounds.Max.X);
        await Assert.That(patch.KnotsV[0]).IsEqualTo(bounds.Min.Y);
        await Assert.That(patch.KnotsV[^1]).IsEqualTo(bounds.Max.Y);
        var worst = 0d;
        for (var i = 0; i <= 20; i++)
            for (var j = 0; j <= 20; j++)
            {
                var u = bounds.U.Evaluate(i / 20d);
                var v = bounds.V.Evaluate(j / 20d);
                worst = Math.Max(worst, patch.Evaluate(u, v).OffsetFrom(cage.Evaluate(u, v)).Length);
            }

        var uses = sheet.Loops[0].Edges.ToArray();
        await Assert.That(uses.Select(use => use.IsReversed).SequenceEqual([false, false, true, true])).IsTrue();
        foreach (var use in uses)
        {
            var edge = sheet.GetEdge(use.Edge);
            for (var i = 0; i <= 32; i++)
            {
                var t = edge.Interval.Evaluate(i / 32d);
                var uv = use.ParameterCurve.Evaluate(t);
                var lift = cage.Evaluate(uv.X, uv.Y);
                worst = Math.Max(worst, edge.Curve.Evaluate(t).OffsetFrom(lift).Length);
            }
        }
        await Assert.That(worst).IsLessThan(1e-10);
    }

    // kernel-solidcore/src/tspline.rs::surface(1) uses cad-geom/random_shapes.rs
    // in mesh order. The managed spline control array varies V first.
    private static TSplineSurface3d WeightedBicubic()
    {
        var state = 1UL + 0x9E3779B97F4A7C15UL;
        state = unchecked((state ^ (state >> 30)) * 0xBF58476D1CE4E5B9UL);
        state = unchecked((state ^ (state >> 27)) * 0x94D049BB133111EBUL);
        state = (state ^ (state >> 31)) | 1;
        var points = new Point3d[48];
        var weights = new double[48];
        for (var j = 0; j < 6; j++)
            for (var i = 0; i < 8; i++)
                points[i * 6 + j] = new(10d * i / 7, 8d * j / 5, 3 * Unit());
        for (var j = 0; j < 6; j++)
            for (var i = 0; i < 8; i++)
                weights[i * 6 + j] = .7 + .6 * Unit();
        return TSplineSurface3d.FromTensor(new BSplineSurface(3, 3, points,
            [0, 0, 0, 0, .2, .45, .5, .8, 1, 1, 1, 1], [0, 0, 0, 0, .3, .6, 1, 1, 1, 1], weights));

        double Unit()
        {
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            return (unchecked(state * 0x2545F4914F6CDD1DUL) >> 11) / 9007199254740992d;
        }
    }
}
