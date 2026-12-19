// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// solidcore-ops/src/offset/tests.rs::a_blind_bore_breaking_out_of_a_periodic_spline_shells_in_either_chart.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PeriodicBoreShellTests
{
    [Test]
    [Arguments("at", "b7", .4, 3072.997354)]
    [Arguments("at", "b7", 1.6, 11501.435214)]
    [Arguments("off", "b17", .4, 3072.997354)]
    [Arguments("off", "b17", 1.6, 11501.435214)]
    public async Task Should_preserve_the_outer_chart_and_enlarge_the_blind_cut(string chart, string id,
        double wall, double volume, CancellationToken cancellationToken)
    {
        var stock = Read(chart, id);
        var original = JsonSerializer.Serialize(stock);
        var before = BrepConverter.ToKernel(stock, validateTopology: true);
        var skin = before.Faces.ToArray().Single(f => f.Plane is null && f.SurfaceLabel is null).NurbsForm;
        var result = BrepOperations.Shell(stock, -wall, cancellationToken: cancellationToken);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(original);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(body.Regions.ToArray().Single(r => !r.IsVoid).Shells.Length).IsEqualTo(2);
        await Assert.That(body.Faces.ToArray().Any(f => SameChart(f.NurbsForm, skin))).IsTrue();
        var budget = before.Tolerance * 12.5 * Math.Tau * (1.9 + 1.9 + wall);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(budget);

        (Point3d Point, string Expected)[] witnesses =
        [
            (new(28.1, 0, 12.6), "Outside"),
            (new(28.1, 0, 12.5), "OnBoundary"),
            (new(28.1, 0, 12.5 - wall / 2), "Inside"),
            (new(28.1, 0, 12.5 - wall), "OnBoundary"),
            (new(28.1, 0, 12.5 - wall - .2), "Outside"),
            (new(28.1 - 1.9, 0, 18), "OnBoundary"),
            (new(28.1 - 1.9 - wall / 2, 0, 18), "Inside"),
            (new(28.1 - 1.9 - wall, 0, 18), "OnBoundary"),
            (new(28.1 - 1.9 - wall - .2, 0, 18), "Outside"),
            (new(30, 0, 18), "OnBoundary"),
            (new(30 - wall / 2, 0, 18), "Outside"),
            (new(30 - wall / 2, 0, 6), "Inside"),
        ];
        foreach (var (point, expected) in witnesses)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var hit = body.ClassifyPoint(point);
            var actual = hit.Boundary.HasValue ? "OnBoundary" : hit.Region is { } region
                ? body.GetRegion(region).IsVoid ? "Outside" : "Inside" : "Undetermined";
            await Assert.That(actual).IsEqualTo(expected);
        }
    }

    [Test]
    public async Task Should_refuse_a_consumed_floor_and_observe_cancellation()
    {
        var stock = Read("at", "b7");
        await Assert.That(() => BrepOperations.Shell(stock, -6.25)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.Shell(stock, -.4, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static bool SameChart(BSplineSurface a, BSplineSurface b) =>
        a.DegreeU == b.DegreeU && a.DegreeV == b.DegreeV && a.KnotsU.SequenceEqual(b.KnotsU) &&
        a.KnotsV.SequenceEqual(b.KnotsV) && a.ControlPoints.SequenceEqual(b.ControlPoints) && a.Weights.SequenceEqual(b.Weights);

    private static BrepRecord Read(string chart, string id)
    {
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference",
            $"29686-shell-bore-{chart}-spline-seam.bodies.json.gz"));
        using var zip = new GZipStream(file, CompressionMode.Decompress);
        using var doc = JsonDocument.Parse(zip);
        return BrepConverter.FromSolidCoreRecord(doc.RootElement.GetProperty(id));
    }
}
