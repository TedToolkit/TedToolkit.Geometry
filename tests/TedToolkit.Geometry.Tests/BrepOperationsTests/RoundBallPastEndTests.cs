// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays solidcore-ops/tests/tangent_rollover.rs::a_round_whose_every_ball_lies_past_an_end_names_the_radius_that_has_a_section.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RoundBallPastEndTests
{
    private const string ArchiveName = "atomic_seed2_b27.bodies.json.gz";
    private static double OpenRadius => (2415 - Math.Sqrt(4_131_729)) / 196;
    private static Point3d End => new(0, 50 - Math.Sqrt(73.5), 4.5);

    /// <summary>Reports the near end and the closed-form retry size, including the collapsed offset at radius three.</summary>
    [Test]
    [Arguments(1.97, false)]
    [Arguments(2.0, false)]
    [Arguments(2.5, false)]
    [Arguments(2.99, false)]
    [Arguments(3.0, true)]
    public async Task Should_report_the_retry_radius_when_the_ball_lies_past_the_end(double requested, bool collapses)
    {
        var stock = await ReadStock();
        var snapshot = JsonSerializer.Serialize(stock);
        await CheckRefusal(stock, requested, End, collapses);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }

    /// <summary>Uses the same limit and maps the end to the stock's actual frame after a rigid motion.</summary>
    [Test]
    public async Task Should_report_the_same_fit_radius_on_rigidly_placed_stock()
    {
        var stock = await ReadStock();
        var transform = Transform3d.Identity.Rotate(new(1, .5, .25), .63).Translate(new(10, -13, 23));
        var moved = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(stock, validateTopology: true).Transform(transform));
        await CheckRefusal(moved, 2.5, transform.Transform(End), collapses: false);
    }

    /// <summary>Requires a resolved overrun before reporting a past-end refusal near the open limit.</summary>
    [Test]
    public async Task Should_not_report_past_end_at_or_below_the_open_limit()
    {
        var stock = await ReadStock();
        foreach (var radius in new[] { OpenRadius + 1e-7, OpenRadius, OpenRadius - .01 })
        {
            _ = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(new(28), radius)], out _, out _, out var refusal);
            await Assert.That(refusal is BrepSelectedRoundRefusal.BallPastEnd).IsFalse();
        }
    }

    private static async Task CheckRefusal(BrepRecord stock, double requested, Point3d end, bool collapses)
    {
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(new(28), requested)],
            out var output, out var faces, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(output is null).IsTrue();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(refusal is BrepSelectedRoundRefusal.BallPastEnd).IsTrue();
        var past = (BrepSelectedRoundRefusal.BallPastEnd)refusal!;
        await Assert.That(past.Edge).IsEqualTo(new BrepEdgeId(28));
        var point = new Point3d(past.End.X, past.End.Y, past.End.Z);
        await Assert.That(point.OffsetFrom(end).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(past.FitRadius).IsEqualTo(OpenRadius - .01).Within(1e-9);
        await Assert.That(past.FitRadius).IsLessThan(OpenRadius);
        await Assert.That(past.OffsetCollapses).IsEqualTo(collapses);
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", ArchiveName));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9FE37A98C25DC56A4BEEF9DA0952286526E8AE5645C3B547D7D0CC32682CF486");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(compressed);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b27"));
    }
}
