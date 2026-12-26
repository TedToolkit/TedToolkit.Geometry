// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays kernel-solidcore/src/tspline.rs::check_sheet on an authored
// short line, an interrupted side and a lifted split square.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplinePatchBodyParityTests
{
    [Test]
    public async Task Should_split_the_long_side_at_the_end_of_the_blending_extension_and_certify_each_lift()
    {
        var cage = ShortRow(false);
        var sheet = BrepPrimitives.CreateTSplineSheet(cage, oneFace: false);
        // The authored row ends at U=1. The tent centred there carries
        // its knot to U=2, where one long side meets two neighbours.
        await Assert.That(sheet.Faces.Length).IsEqualTo(6);
        await Assert.That(sheet.Loops[2].Edges.Length).IsEqualTo(5);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(13);
        await Assert.That(sheet.Edges.Length).IsEqualTo(18);
        await VerifyPatchShell(sheet);
        var lower = sheet.Loops[1].Edges[1];
        var upper = sheet.Loops[5].Edges[1];
        var longSide = sheet.Loops[2].Edges.ToArray();
        await Assert.That(longSide[3].Edge).IsEqualTo(upper.Edge);
        await Assert.That(longSide[4].Edge).IsEqualTo(lower.Edge);
        await Assert.That(longSide[3].IsReversed && longSide[4].IsReversed).IsTrue();
        await Assert.That(longSide[3].ParameterCurve.Evaluate(0)).IsEqualTo(new Point3d(0, .5, 0));
        await Assert.That(longSide[4].ParameterCurve.Evaluate(1)).IsEqualTo(new Point3d(0, .5, 0));
        await Assert.That(sheet.GetEdge(upper.Edge).StartVertex).IsEqualTo(sheet.GetEdge(lower.Edge).EndVertex);
        for (var index = 0; index < sheet.Faces.Length; index++)
        {
            var patch = sheet.Faces[index].Surface;
            await Assert.That(patch.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, 1, 1));
            var (x, y) = index < 4 ? (index, 0) : (index - 4, 1);
            var height = x >= 2 ? 2 : 1;
            var worst = 0d;
            for (var i = 0; i <= 8; i++)
                for (var j = 0; j <= 8; j++)
                {
                    var u = i / 8d;
                    var v = j / 8d;
                    var expected = cage.Evaluate(x + u, y + v * height);
                    worst = Math.Max(worst, patch.Evaluate(u, v).OffsetFrom(expected).Length);
                }
            await Assert.That(worst).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_the_moved_bicubic_cross_on_its_local_rational_charts()
    {
        var flat = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var lifted = flat.SplitCells([new(1.5, 1.5)]).MoveControlPoints([new(23, new(0, 0, 10))]);
        var sheet = BrepPrimitives.CreateTSplineSheet(lifted, oneFace: false, tolerance: 1e-6);
        await VerifyPatchShell(sheet);
        await Assert.That(sheet.Tolerance).IsEqualTo(1e-6);
        // The local supports reach both ends on this small cage. Both
        // interior half-lines run across all four active cells in extraction.
        await Assert.That(sheet.Faces.Length).IsEqualTo(25);
        var middle = sheet.Faces[6].Surface;
        await Assert.That(middle.Evaluate(1, 1).Z).IsEqualTo(3240d / 577).Within(1e-11);
        await Assert.That(middle.Evaluate(.5, .5).OffsetFrom(lifted.Evaluate(1.25, 1.25)).Length).IsLessThan(1e-11);
    }

    [Test]
    public async Task Should_decline_a_spatial_jump_at_a_repeated_authored_knot_even_when_completion_is_requested()
    {
        var broken = ShortRow(true);
        await Assert.That(broken.IsRegular).IsFalse();
        await Assert.That(broken.AsOneTensor().IsRegular).IsFalse();
        await Assert.That(() => BrepPrimitives.CreateTSplineSheet(broken, oneFace: false)).Throws<NotSupportedException>();
        await Assert.That(() => BrepPrimitives.CreateTSplineSheet(broken)).Throws<NotSupportedException>();
    }

    private static TSplineSurface3d ShortRow(bool jump)
    {
        double[] v = jump ? [0, 1, 1, 2] : [0, 1, 2];
        var runs = new List<TSplineRun>();
        for (var i = 0; i <= 4; i++)
            runs.Add(new(true, i, 0, v.Length - 1));
        var points = new List<Point3d>();
        var weights = new List<double>();
        for (var j = 0; j < v.Length; j++)
        {
            var last = j == 0 || j == v.Length - 1 ? 4 : 1;
            runs.Add(new(false, j, 0, last));
            for (var i = 0; i <= last; i++)
            {
                points.Add(new(i * 5, v[j] * 3, (i == 1 && j == 1 ? 2 : 0) + (jump && j == 2 ? 9 : 0)));
                weights.Add(1 + .25 * i + .125 * v[j]);
            }
        }
        return new(1, 1, [0, 1, 2, 3, 4], v, runs.ToArray(), points.ToArray(), weights.ToArray());
    }

    private static async Task VerifyPatchShell(Brep sheet)
    {
        await Assert.That(sheet.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(sheet.IsManifoldSolid).IsFalse();
        await Assert.That(sheet.Shells.Length).IsEqualTo(1);
        await Assert.That(sheet.Shells[0].Faces.Length).IsEqualTo(2 * sheet.Faces.Length);
        await Assert.That(sheet.Vertices.Length - sheet.Edges.Length + sheet.Faces.Length).IsEqualTo(1);
        var owners = new List<bool>[sheet.Edges.Length];
        for (var i = 0; i < owners.Length; i++)
            owners[i] = [];
        for (var i = 0; i < sheet.Faces.Length; i++)
        {
            await Assert.That(sheet.Faces[i].FirstSideIsReversed).IsFalse();
            foreach (var trim in sheet.Loops[i].Edges.ToArray())
            {
                var edge = sheet.GetEdge(trim.Edge);
                var id = trim.Edge;
                owners[id.Index].Add(trim.IsReversed);
                var proved = edge.Curve.TryBoundLiftGap(trim.ParameterCurve, sheet.Faces[i].Surface,
                    out var gap, edge.Interval, resolution: sheet.Tolerance, sufficientBound: sheet.Tolerance);
                await Assert.That(proved).IsTrue();
                await Assert.That(gap).IsLessThanOrEqualTo(sheet.Tolerance);
            }
        }
        foreach (var signs in owners)
            await Assert.That(signs.Count == 1 || signs.Count == 2 && signs[0] != signs[1]).IsTrue();
    }
}
