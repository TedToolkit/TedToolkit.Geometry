// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the control-polygon sign witnesses in mass/loop_area.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class BezierLoopOrientationParityTests
{
    /// <summary>Checks translated squares in both directions through the public UV and connected loop queries.</summary>
    [Test]
    [Arguments(0d, false)]
    [Arguments(0d, true)]
    [Arguments(1e6, false)]
    [Arguments(1e6, true)]
    public async Task Should_read_a_translated_square_even_when_the_squared_weight_range_underflows(double shift, bool reverse)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new Bounds2d(shift, shift, shift + 4, shift + 4));
        var edges = body.Edges.ToArray();
        var uses = body.GetLoop(new(0)).Edges.ToArray();
        var segments = new (BSplineCurve Curve, bool Reversed)[uses.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            var line = (LineSegment3d)uses[i].ParameterCurve;
            var mid = new Point3d((line.Start.X + line.End.X) / 2, (line.Start.Y + line.End.Y) / 2, 0);
            var side = new BSplineCurve(2, [line.Start, mid, line.End], [0, 0, 0, 1, 1, 1], [1e-200, 1, 1e-200]);
            edges[i] = edges[i] with { Curve = side };
            uses[i] = uses[i] with { ParameterCurve = side, IsReversed = reverse };
            segments[i] = (side, reverse);
        }
        if (reverse)
        {
            Array.Reverse(uses);
            Array.Reverse(segments);
        }
        var plate = new Brep(body.Vertices.ToArray(), edges, [new(uses)], body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray());
        var expected = reverse ? BrepLoopOrientation.Clockwise : BrepLoopOrientation.Counterclockwise;
        await Assert.That(UvLoopArea.TryEnclose(segments, out _)).IsFalse();
        await Assert.That(Brep.ReadBezierHullOrientation(segments)).IsEqualTo(expected);
        await Assert.That(plate.GetFaceLoopUvOrientation(new(0), new(0))).IsEqualTo(expected);
        var connected = plate.GetFaceLoopOrientation(new(0), new(0), out var box);
        await Assert.That(connected).IsEqualTo(expected);
        await Assert.That(box).IsEqualTo(new Bounds2d(shift, shift, shift + 4, shift + 4));
        await Assert.That(() => plate.GetFaceLoopUvOrientation(new(0), new(0), new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => Brep.ReadBezierHullOrientation(segments, new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Replays the pinned eight-arc sign and four-arc refusal, including reverse span order.</summary>
    [Test]
    public async Task Should_defer_wide_hulls_smooth_or_broken_knots_and_unclamped_ends()
    {
        var round = Circle(8);
        var coarse = Circle(4);
        await Assert.That(Brep.ReadBezierHullOrientation([(round, false)])).IsEqualTo(BrepLoopOrientation.Counterclockwise);
        await Assert.That(Brep.ReadBezierHullOrientation([(round, true)])).IsEqualTo(BrepLoopOrientation.Clockwise);
        await Assert.That(Brep.ReadBezierHullOrientation([(coarse, false)])).IsEqualTo(BrepLoopOrientation.Undetermined);
        await Assert.That(UvLoopArea.TryEnclose([(coarse, false)], out var certified)).IsTrue();
        await Assert.That(certified.Low).IsGreaterThan(0);

        var smooth = new BSplineCurve(2, coarse.ControlPoints, [0, 0, 0, 1, 1.5, 2, 2, 3, 3, 4, 4, 4], coarse.Weights);
        var broken = BSplineCurve.FromControlNet(2, coarse.ControlPoints, [0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3], coarse.Weights);
        var open = BSplineCurve.CreateUnclamped(2, coarse.ControlPoints, [-1, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5], coarse.Weights);
        foreach (var curve in new[] { smooth, broken, open })
            await Assert.That(Brep.ReadBezierHullOrientation([(curve, false)])).IsEqualTo(BrepLoopOrientation.Undetermined);
        await Assert.That(Brep.ReadBezierHullOrientation([(round, false), (round, true)])).IsEqualTo(BrepLoopOrientation.Undetermined);
    }

    /// <summary>Defers a thin quarter annulus to integration, then queries the same fallback on a closed circle.</summary>
    [Test]
    public async Task Should_keep_the_area_enclosure_for_thin_rings_and_the_public_disk()
    {
        const double inner = 1e4;
        const double outer = inner + .001;
        (BSplineCurve, bool)[] thin =
        [
            (new(1, [new(inner, 0, 0), new(outer, 0, 0)], [0, 0, 1, 1]), false),
            (Quarter(outer), false),
            (new(1, [new(0, outer, 0), new(0, inner, 0)], [0, 0, 1, 1]), false),
            (Quarter(inner), true),
        ];
        await Assert.That(Brep.ReadBezierHullOrientation(thin)).IsEqualTo(BrepLoopOrientation.Undetermined);
        await Assert.That(UvLoopArea.TryEnclose(thin, out var area)).IsTrue();
        await Assert.That(area.Low).IsGreaterThan(0);
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 3);
        var face = disk.GetFace(new(0));
        var loop = face.Loops[0];
        await Assert.That(disk.GetFaceLoopUvOrientation(new(0), loop)).IsEqualTo(BrepLoopOrientation.Counterclockwise);

        static BSplineCurve Quarter(double radius) => new(2, [new(radius, 0, 0), new(radius, radius, 0), new(0, radius, 0)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
    }

    /// <summary>Compares every decided sign to the existing signed-area enclosure for rational sides, including crossings.</summary>
    [Test]
    public async Task Should_agree_with_the_certified_sign_for_each_decided_bulge()
    {
        Point3d[] corners = [default, new(5, .5, 0), new(4.5, 4, 0), new(-.5, 3.5, 0)];
        var decided = 0;
        foreach (var bulge in new[] { -3d, -2, -1.2, -.6, -.1, 0, .3, .9, 1.6, 2.5, 4 })
        foreach (var weight in new[] { .2, .7, 1, 2, 5 })
        foreach (var reverse in new[] { false, true })
        {
            var sides = new (BSplineCurve Curve, bool Reversed)[4];
            for (var i = 0; i < 4; i++)
            {
                var a = corners[i];
                var b = corners[(i + 1) % 4];
                var mid = new Point3d(.5 * (a.X + b.X) + bulge * (b.Y - a.Y), .5 * (a.Y + b.Y) - bulge * (b.X - a.X), 0);
                sides[reverse ? 3 - i : i] = (new(2, [a, mid, b], [0, 0, 0, 1, 1, 1], [1, weight, 1]), reverse);
            }
            var sign = Brep.ReadBezierHullOrientation(sides);
            if (sign == BrepLoopOrientation.Undetermined)
                continue;
            decided++;
            await Assert.That(UvLoopArea.TryEnclose(sides, out var area)).IsTrue();
            await Assert.That(sign == BrepLoopOrientation.Counterclockwise ? area.Low > 0 : area.High < 0).IsTrue();
        }
        await Assert.That(decided).IsGreaterThan(0);
        await Assert.That(decided).IsLessThan(110);
    }

    private static BSplineCurve Circle(int count)
    {
        var poles = new Point3d[2 * count + 1];
        var weights = new double[poles.Length];
        var knots = new double[poles.Length + 3];
        var half = Math.PI / count;
        for (var i = 0; i < poles.Length; i++)
        {
            var angle = i == poles.Length - 1 ? 0 : i * half;
            var weight = i % 2 == 0 ? 1 : Math.Cos(half);
            weights[i] = weight;
            poles[i] = new(3 * Math.Cos(angle) / weight, 3 * Math.Sin(angle) / weight, 0);
            knots[i + 2] = (i + 1) / 2;
        }
        knots[^1] = count;
        return new(2, poles, knots, weights);
    }
}
