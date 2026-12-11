// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cap_gap's ordered UV guard and join_verts_by_capping on two boundary trims of a quarter cylinder.

namespace TedToolkit.Geometry.Tests;

internal sealed class FilletBoundaryGapTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task The_oriented_boundary_ends_select_the_cap_path_on_the_round_surface(bool reverse)
    {
        var w = Math.Sqrt(.5);
        var surface = new BSplineSurface(1, 2,
            [new(0, 2, 0), new(0, 2, 2), new(0, 0, 2), new(10, 2, 0), new(10, 2, 2), new(10, 0, 2)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, w, 1, 1, w, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface, new Bounds2d(.2, .15, .7, .85));
        var loop = sheet.GetFace(new(0)).Loops[0];
        var side = new BrepFaceUse(new(0), reverse);
        var rails = Enumerable.Range(0, sheet.GetLoop(loop).TrimCount).Select(i => sheet.GetLoopTrim(side, loop, i))
            .Where(trim =>
            {
                var curve = trim.ParameterCurve;
                return Math.Abs(curve.Evaluate(curve.DomainStart).Y - curve.Evaluate(curve.DomainEnd).Y) < 1e-10;
            }).OrderBy(trim => trim.ParameterCurve.Evaluate(trim.ParameterCurve.DomainStart).Y).ToArray();
        await Assert.That(rails.Length).IsEqualTo(2);
        await Assert.That(ExactRoundBuilder.TryCreateRoundEndCap(surface, rails[0], rails[1], out var caps, out var missing)).IsTrue();
        await Assert.That(missing).IsNull();
        await Assert.That(caps.Length).IsEqualTo(3);
        double boundary = reverse ? 0 : 1;
        Point2d[] expected = [new(reverse ? .2 : .7, .15), new(boundary, .15), new(boundary, .85), new(reverse ? .7 : .2, .85)];
        for (var i = 0; i < caps.Length; ++i)
        {
            var a = caps[i].Parameters.Evaluate(0);
            var b = caps[i].Parameters.Evaluate(1);
            await Assert.That(a.OffsetFrom(new(expected[i].X, expected[i].Y, 0)).Length).IsLessThan(1e-10);
            await Assert.That(b.OffsetFrom(new(expected[i+1].X, expected[i+1].Y, 0)).Length).IsLessThan(1e-10);
            foreach (var t in new[] { 0d, .5, 1d })
            {
                var uv = caps[i].Parameters.Evaluate(t);
                await Assert.That(caps[i].Curve.Evaluate(t).OffsetFrom(surface.Evaluate(uv.X, uv.Y)).Length).IsLessThan(1e-10);
            }
        }
        foreach (var (a, b, absent) in new[]
                 {
                     (rails[0] with { ParameterCurve = null! }, rails[1], 0),
                     (rails[0], rails[1] with { ParameterCurve = null! }, 1),
                     (rails[0] with { ParameterCurve = null! }, rails[1] with { ParameterCurve = null! }, 0),
                 })
        {
            await Assert.That(ExactRoundBuilder.TryCreateRoundEndCap(surface, a, b, out var none, out missing)).IsFalse();
            await Assert.That(none.Length).IsEqualTo(0);
            await Assert.That(missing!.BoundaryIndex).IsEqualTo(absent);
        }
    }
}
