// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRoundedBoxBallShellTests
{
    /// <summary>Preserves the ball centers and the native #2484 shell volume after offsetting all twelve rounds.</summary>
    [Test]
    [Arguments(-2d, false)]
    [Arguments(1d, true)]
    public async Task Should_keep_the_eight_concentric_ball_patches_on_both_sides_of_a_rounded_box_shell(
        double thickness, bool placed)
    {
        const double sourceRadius = 3;
        var frame = Frame3d.Identity;
        if (placed)
        {
            if (!Frame3d.TryCreateOrthonormal(new(-7, 15, 27), new(3, 4, 0), new(-4, 3, 5), out frame))
                throw new InvalidOperationException("The test frame must be representable.");
        }

        var box = BrepPrimitives.CreateBox(frame, 30, 20, 10);
        var rounds = Enumerable.Range(0, box.Edges.Length).Select(i => new BrepEdgeRound(new(i), sourceRadius)).ToArray();
        var accepted = BrepOperations.TryRoundSelectedEdges(BrepConverter.ToRecordWithRadialUses(box), rounds,
            out var stock, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(20);
        var sourceRecord = stock ?? throw new InvalidOperationException("The all-edge round must return a solid.");
        sourceRecord.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(sourceRecord, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var snapshot = JsonSerializer.Serialize(sourceRecord);

        var portable = BrepOperations.Shell(sourceRecord, thickness);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(portable, validateTopology: true);
        var validation = shell.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(shell.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((52, 96, 48));
        var corners = shell.Faces.ToArray().Where(face => face.SurfaceLabel is BallPatchLabel).ToArray();
        await Assert.That(corners.Length).IsEqualTo(16);
        await Assert.That(corners.All(face => face.TryGetBallPatch(out _))).IsTrue();

        var radius = sourceRadius + thickness;
        for (var mask = 0; mask < 8; mask++)
        {
            var center = frame.ToWorld(new Point3d(
                (mask & 1) == 0 ? 3 : 27, (mask & 2) == 0 ? 3 : 17, (mask & 4) == 0 ? 3 : 7));
            var pair = corners.Select(face => (BallPatchLabel)face.SurfaceLabel!)
                .Where(ball => ball.Center.OffsetFrom(center).Length <= 1e-9).ToArray();
            await Assert.That(pair.Length).IsEqualTo(2);
            await Assert.That(pair.Count(ball => Math.Abs(ball.Radius - sourceRadius) <= 1e-9)).IsEqualTo(1);
            await Assert.That(pair.Count(ball => Math.Abs(ball.Radius - radius) <= 1e-9)).IsEqualTo(1);
        }

        var volume = Math.Abs(Volume(radius) - Volume(sourceRadius));
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-8 * volume);

        var tracked = BrepOperations.ShellWithHistory(sourceRecord, thickness);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(portable));
        tracked.History.ValidateCounts(new(portable.Faces.Length, portable.Edges.Length),
            [new(sourceRecord.Faces.Length, sourceRecord.Edges.Length)]);
        for (var i = 0; i < portable.Faces.Length; i++)
        {
            var original = i % sourceRecord.Faces.Length;
            var offset = (i < sourceRecord.Faces.Length) == (thickness > 0);
            BrepHistoryFaceOrigin expected = offset ? BrepHistoryFaceOrigin.Offset(0, original) :
                BrepHistoryFaceOrigin.Face(0, original);
            await Assert.That(tracked.History.Faces[i].Origins.Single()).IsEqualTo(expected);
        }
        for (var i = 0; i < portable.Edges.Length; i++)
        {
            var original = i % sourceRecord.Edges.Length;
            await Assert.That((portable.Edges[i].Start, portable.Edges[i].End))
                .IsEqualTo((sourceRecord.Edges[original].Start, sourceRecord.Edges[original].End));
            await Assert.That(tracked.History.Edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, original));
        }
        await Assert.That(JsonSerializer.Serialize(sourceRecord)).IsEqualTo(snapshot);
    }

    private static double Volume(double radius)
    {
        const double a = 24, b = 14, c = 4;
        return a * b * c + 2 * radius * (a * b + b * c + c * a) +
            Math.PI * radius * radius * (a + b + c) + (4d / 3d) * Math.PI * radius * radius * radius;
    }
}
