// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// solidcore-ops/src/offset/tests.rs::a_circle_to_long_rectangle_loft_sheet_thickens_into_a_solid (#29124).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class LoftRingThickenTests
{
    [Test]
    public async Task Should_close_the_four_loft_corners_and_contain_the_eight_normal_offsets()
    {
        var stock = await ReadLoft();
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var original = JsonSerializer.Serialize(stock);
        var sheet = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(sheet.IsOrientedSheet).IsTrue();
        await Assert.That((sheet.Faces.Length, sheet.Edges.Length, sheet.Vertices.Length)).IsEqualTo((4, 12, 8));

        var record = BrepOperations.ThickenSheet(stock, 1, symmetric: false);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(original);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().Status is BrepSolidCheckStatus.Outward or BrepSolidCheckStatus.VolumeUnavailable).IsTrue();
        var exterior = body.Regions.ToArray().Single(region => region.IsExterior);
        await Assert.That(body.GetShellVolumeSign(exterior.Shells[0])).IsEqualTo(1);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((20, 40, 20));

        // Steiner's formula measures the four slabs. Tangent planes at the creases
        // approximate the extra volume in their wedges to the native relative bound.
        const double slabs = 800.272_913_371_7;
        const double expected = slabs + 4 * 5.487_928_581;
        var volume = body.GetVolume();
        await Assert.That(volume).IsGreaterThan(slabs);
        await Assert.That(Math.Abs(volume - expected) / expected).IsLessThan(1e-3);

        Point3d[] onOffsets =
        [
            new(0, 11.778_098_443_751, 3.329_954_574_518),
            new(0, 12.817_726_589_310, 7.928_309_833_722),
            new(9.548_476_690_885, 0, 3.821_390_676_354),
            new(7.708_476_690_885, 0, 8.421_390_676_354),
            new(0, -11.778_098_443_751, 3.329_954_574_518),
            new(0, -12.817_726_589_310, 7.928_309_833_722),
            new(-9.548_476_690_885, 0, 3.821_390_676_354),
            new(-7.708_476_690_885, 0, 8.421_390_676_354),
        ];
        var ids = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        await Assert.That(body.TryGetFacePointDistances(ids, onOffsets, 1e-3, out var rows, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        for (var j = 0; j < onOffsets.Length; j++)
            await Assert.That(rows.Min(row => row[j] ?? double.PositiveInfinity)).IsLessThan(1e-6);

        // Each corner shares its bridge with the long six-trim patch. Its two
        // remaining edges meet the ruled walls. Neither wall may follow the bridge.
        var corners = ids.Where(id => Count(id) == 3).ToArray();
        await Assert.That(corners.Length).IsEqualTo(4);
        foreach (var corner in corners)
        {
            var adjacent = body.GetLoop(body.GetFace(corner).Loops[0]).Edges.ToArray()
                .Select(trim => body.GetRadialEdgeUses(trim.Edge).ToArray().Single(use => use.Face != corner).Face).ToArray();
            await Assert.That(adjacent.Count(id => Count(id) == 6)).IsEqualTo(1);
            await Assert.That(adjacent.Count(id => Count(id) == 4)).IsEqualTo(2);
        }

        int Count(BrepFaceId id) => body.GetLoop(body.GetFace(id).Loops[0]).TrimCount;
    }

    [Test]
    public async Task Should_leave_unsupported_loft_offsets_and_cancellation_to_the_caller()
    {
        var stock = await ReadLoft();
        var original = JsonSerializer.Serialize(stock);
        await Assert.That(() => BrepOperations.ThickenSheet(stock, -1)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.ThickenSheet(stock, 1, symmetric: true)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.ThickenSheet(stock, 1, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(original);
    }

    private static async Task<BrepRecord> ReadLoft()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "issue_29124_circle_to_long_rectangle_loft.record.json");
        using var document = JsonDocument.Parse(await File.ReadAllTextAsync(path));
        return BrepConverter.FromSolidCoreRecord(document.RootElement);
    }
}
