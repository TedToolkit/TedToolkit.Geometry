// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs::a_cut_whose_wall_the_round_rolls_on_gets_no_crease.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class CrossBoreRimRoundTests
{
    [Test]
    public async Task The_centered_construction_requires_representable_frame_alignment()
    {
        var stock = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 60);
        var bore = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 5)), 5, 50)
            .Rotate(new(0, 0, 30), new(1, 0, 0), Math.PI / 2);
        CrossBoreFilletSurface? Fit(Brep a, Brep b) =>
            CrossBoreFilletSurface.Create(a.GetFace(new(0)), b.GetFace(new(0)), 2, 1e-5, default);
        var translated = new Vector3d(1000, -400, 50);
        await Assert.That(Fit(stock.Translate(translated), bore.Translate(translated)) is not null).IsTrue();
        await Assert.That(Fit(stock, bore.Translate(new(Math.ScaleB(1, -25), 0, 0)))).IsNull();
        var distant = new Vector3d(1e9, 0, 0);
        await Assert.That(Fit(stock.Translate(distant), bore.Translate(distant))).IsNull();
    }

    [Test]
    public async Task A_round_on_the_near_cross_bore_rim_keeps_the_far_rim_and_the_entire_bore_wall()
    {
        var stock = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 60);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 5)), 5, 50)
            .Rotate(new(0, 0, 30), new(1, 0, 0), Math.PI / 2);
        var blank = Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
        var c = 5 * Math.Sqrt(.5);
        var edge = blank.ClosestEdgeTo(new(c, Math.Sqrt(400 - c * c), 30 + c))!.Value.Edge!.Value;
        var original = BrepConverter.ToRecordWithRadialUses(blank);
        var before = JsonSerializer.Serialize(original);
        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(original, [new(edge, 2)], out var output, out var added,
            out var refusal);
        await Assert.That(success && output is not null && added.Length == 1).IsTrue();
        await Assert.That(refusal).IsNull();
        output!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, true);
        await Assert.That(body.Faces.Length).IsEqualTo(5);
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid &&
            body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(72235.52478404697).Within(1e-6 * 72235.52478404697);
        var skin = body.GetFace(added[0]);
        var rails = body.GetLoop(skin.Loops[0]).Edges.ToArray().Select(use => use.Edge).Distinct().ToArray();
        var neighbors = rails.SelectMany(id => body.GetRadialEdgeUses(id).ToArray()).Select(u => u.Face)
            .Where(id => id != added[0]).Distinct().ToArray();
        await Assert.That(rails.Length).IsEqualTo(3);
        await Assert.That(neighbors.Length).IsEqualTo(2);
        foreach (var support in neighbors)
            await Assert.That(JsonSerializer.Serialize(output.Faces[support.Index].Surface))
                .IsEqualTo(JsonSerializer.Serialize(original.Faces[support.Index].Surface));
        var host = neighbors.Single(id => body.GetFace(id).Loops.Length == 3);
        var opposite = blank.GetFace(host).Loops[1..].ToArray().Single(id => !blank.GetLoop(id).Edges.ToArray().Any(u => u.Edge == edge));
        foreach (var use in blank.GetLoop(opposite).Edges.ToArray())
        {
            await Assert.That(JsonSerializer.Serialize(output.Edges[use.Edge.Index]))
                .IsEqualTo(JsonSerializer.Serialize(original.Edges[use.Edge.Index]));
        }
        // Compare the inner section and both contact normals to the independently
        // known R18/R7 intersection, including stations between interpolation sites.
        double maxRadialError = 0, maxNormalError = 0;
        for (var i = 0; i <= 11; i++)
        {
            var angle = Math.Tau * i / 11;
            var x = 7 * Math.Cos(angle);
            var center = new Point3d(x, Math.Sqrt(324 - x * x), 30 + 7 * Math.Sin(angle));
            for (var j = 0; j <= 4; j++)
            {
                var jet = skin.Surface.EvaluateJet(skin.Surface.DomainU.End * i / 11, j / 4d);
                var radius = jet.Position.OffsetFrom(center);
                var normal = jet.DerivativeU.Cross(jet.DerivativeV);
                maxRadialError = Math.Max(maxRadialError, Math.Abs(radius.Length - 2));
                maxNormalError = Math.Max(maxNormalError, 1 - Math.Abs(normal.Dot(radius) / (normal.Length * radius.Length)));
            }
        }
        await Assert.That(maxRadialError <= 1e-7 && maxNormalError <= 1e-8).IsTrue();
        await Assert.That(JsonSerializer.Serialize(original)).IsEqualTo(before);
        await Assert.That(CrossBoreRimRound.TryCreate(blank, new(edge, 16), default)).IsNull();
    }
}
