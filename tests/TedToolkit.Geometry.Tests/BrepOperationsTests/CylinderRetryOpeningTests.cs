// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the retained opening for the two successful b27 radii in solidcore-ops/tests/tangent_rollover.rs.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CylinderRetryOpeningTests
{
    private const double Budget = 1e-6;

    /// <summary>Opens the three original support faces while holding the original corners, adjacent trims and ruling clock.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_remove_only_the_guide_side_of_the_three_supports(bool namedRetry)
    {
        var stock = await ReadStock();
        var radius = namedRetry ? (2415 - Math.Sqrt(4_131_729)) / 196 - .01 : 1.94;
        var prepared = ExactRoundBuilder.TryPrepareCylinderRetry(stock, new(new(28), radius), Budget);
        await Assert.That(prepared is not null).IsTrue();
        var retry = prepared!;
        var cuts = ExactRoundBuilder.TryPrepareCylinderRetryEndCuts(stock, retry, Budget);
        await Assert.That(cuts is not null).IsTrue();
        var opening = stock.TryPrepareCylinderRetryOpening(retry, cuts!, Budget);
        await Assert.That(opening is not null).IsTrue();

        var preparedOpening = opening!;
        var retained = preparedOpening.Retained;
        await Assert.That((retained.Faces.Length, retained.Edges.Length, retained.Vertices.Length, retained.Loops.Length))
            .IsEqualTo((12, 36, 25, 12));
        await Assert.That(retained.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(preparedOpening.Boundary.Length).IsEqualTo(8);
        foreach (var edge in preparedOpening.Boundary)
            await Assert.That(retained.GetRadialEdgeUses(edge).Length).IsEqualTo(1);

        foreach (var id in new[] { new BrepEdgeId(19), new BrepEdgeId(22), new BrepEdgeId(24) })
        {
            var source = stock.GetEdge(id);
            var nextId = preparedOpening.HeldEdges[id];
            var next = retained.GetEdge(nextId);
            await Assert.That(ReferenceEquals(source.Curve, next.Curve)).IsTrue();
            await Assert.That(next.Interval).IsEqualTo(source.Interval);
            await Assert.That(next.Tolerance).IsEqualTo(source.Tolerance);
            await Assert.That(retained.GetRadialEdgeUses(nextId).Length).IsEqualTo(2);
        }

        var originalRuling = stock.GetEdge(new(20));
        var newRuling = retained.GetEdge(preparedOpening.Ruling);
        await Assert.That(ReferenceEquals(originalRuling.Curve, newRuling.Curve)).IsTrue();
        await Assert.That(newRuling.Interval).IsEqualTo(preparedOpening.RulingClock);
        await Assert.That(newRuling.Interval.Max).IsEqualTo(originalRuling.Interval.Max);
        await Assert.That(newRuling.Interval.Min).IsGreaterThan(originalRuling.Interval.Min);
        await Assert.That(retained.GetRadialEdgeUses(preparedOpening.Ruling).Length).IsEqualTo(2);
        var transition = retained.GetVertex(preparedOpening.Transition).Point;
        await Assert.That(transition).IsEqualTo(originalRuling.Curve.Evaluate(newRuling.Interval.Min));
        var seam = namedRetry ? new Point3d(3, 39.44424235832822, 7.5) : new Point3d(3, 39.44538015843299, 7.5);
        await Assert.That(transition.OffsetFrom(seam).Length).IsLessThan(Budget);
        await CheckHeldVertex(new(17), preparedOpening.NearCorner);
        await CheckHeldVertex(new(14), preparedOpening.FarCorner);
        await Assert.That(stock.Edges.Length).IsEqualTo(29);

        var conflictingEnd = cuts! with { Near = cuts!.Near with { Wall = cuts!.Near.Wall with { Owner = retry.PocketFace } } };
        await Assert.That(stock.TryPrepareCylinderRetryOpening(retry, conflictingEnd, Budget) is null).IsTrue();

        async Task CheckHeldVertex(BrepVertexId before, BrepVertexId after)
        {
            await Assert.That(retained.GetVertex(after).Point).IsEqualTo(stock.GetVertex(before).Point);
            await Assert.That(retained.GetVertex(after).Tolerance).IsEqualTo(stock.GetVertex(before).Tolerance);
        }
    }

    private static async Task<Brep> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "atomic_seed2_b27.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9FE37A98C25DC56A4BEEF9DA0952286526E8AE5645C3B547D7D0CC32682CF486");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(compressed);
        return BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b27")), validateTopology: true);
    }
}
