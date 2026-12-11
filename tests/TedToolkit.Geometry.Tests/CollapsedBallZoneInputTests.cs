// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the topology guards in fillet_exact.rs::ball_zone_state and the radius-matched b27 guide.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class CollapsedBallZoneInputTests
{
    [Test]
    public async Task Singular_sphere_occurrences_identify_the_specific_missing_edge_and_a_closed_guide_returns_early()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 4);
        await Assert.That(sphere.TryClassifyCollapsedBallZone(null, 4, out var zone, out var missing)).IsFalse();
        await Assert.That(zone).IsNull();
        await Assert.That(missing).IsEqualTo(new BrepMissingBlendInput.SolverEdgeUse(0));
        foreach (var trim in new[] { 0, 2 })
        {
            var use = new BrepEdgeUseReference(new(0), 0, trim, false);
            await Assert.That(sphere.TryClassifyCollapsedBallZone(use, 4, out zone, out missing)).IsFalse();
            await Assert.That(missing).IsEqualTo(new BrepMissingBlendInput.EdgeUseEdge(use));
            await Assert.That(zone).IsNull();
        }
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 7);
        var rim = cylinder.ClosestEdgeTo(new(0, 4, 7))!.Value.Edge!.Value;
        await Assert.That(cylinder.TryClassifyCollapsedBallZone(cylinder.GetRadialEdgeUses(rim)[0], 4,
            out zone, out missing)).IsTrue();
        await Assert.That(zone is BrepCollapsedBallZone.Unclassified).IsTrue();
        await Assert.That(missing).IsNull();
    }

    [Test]
    public async Task The_tangent_end_is_open_only_at_the_collapsing_cylinder_radius()
    {
        await using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "atomic_seed2_b27.bodies.json.gz"));
        await using var compressed = new GZipStream(file, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(compressed);
        var record = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b27"));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        foreach (var use in body.GetRadialEdgeUses(new(28)).ToArray())
        {
            await Assert.That(body.TryClassifyCollapsedBallZone(use, 3, out var open, out var missing)).IsTrue();
            await Assert.That(open).IsEqualTo(new BrepCollapsedBallZone.Open(3));
            await Assert.That(missing).IsNull();
            await Assert.That(body.TryClassifyCollapsedBallZone(use, 2.99, out var ordinary, out missing)).IsTrue();
            await Assert.That(ordinary is BrepCollapsedBallZone.Unclassified).IsTrue();
            await Assert.That(missing).IsNull();
        }
    }
}
