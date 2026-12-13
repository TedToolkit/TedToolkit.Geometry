// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two #22144 cases in fork_eb883ad_keep_features.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class IndependentFilletChainTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Two_independent_chains_keep_the_boss_in_either_selection_order(bool taper)
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var frame = Frame3d.Identity.Translate(new(20, 15, 20));
        var boss = taper ? BrepPrimitives.CreateCone(frame, 2, 1, 1) : BrepPrimitives.CreateCylinder(frame, 2, 5);
        var drill = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(20, 15, -1)), 1.5, 7);
        var stock = Brep.Boolean(Brep.Boolean(plate, boss, BrepBooleanOperation.Union), drill, BrepBooleanOperation.Difference);
        var front = new Point3d(20, 0, 20);
        var mouth = new Point3d(20, 16.5, 0);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var spandrel = 1 - Math.PI / 4;
        var centroid = 1.5 + (10 - 3 * Math.PI) / (3 * (4 - Math.PI));
        var sharp = 24000 + (taper ? 7 * Math.PI / 3 : 20 * Math.PI) - 13.5 * Math.PI;
        var expectedFront = sharp - 40 * spandrel;
        var expected = expectedFront - Math.Tau * centroid * spandrel;
        var first = Run(record, [Pick(stock, front)], out var straight);
        await Assert.That(straight.Faces.Length).IsEqualTo(11);
        await Assert.That(Math.Abs(straight.GetVolume(1e-8) - expectedFront)).IsLessThanOrEqualTo(1e-9 * expectedFront);
        Run(first, [Pick(straight, mouth)], out var sequential);
        var kinds = Kinds(sequential);
        foreach (var reverse in new[] { false, true })
        {
            var a = Pick(stock, reverse ? mouth : front);
            var b = Pick(stock, reverse ? front : mouth);
            Run(record, [a, b], out var combined);
            await Assert.That(combined.Faces.Length).IsEqualTo(12);
            await Assert.That((combined.Faces.Length, combined.Edges.Length, combined.Vertices.Length))
                .IsEqualTo((sequential.Faces.Length, sequential.Edges.Length, sequential.Vertices.Length));
            await Assert.That(Kinds(combined)).IsEqualTo(kinds);
            var volume = combined.GetVolume(1e-8);
            await Assert.That(Math.Abs(volume - expected)).IsLessThanOrEqualTo(1e-9 * expected);
            await Assert.That(Math.Abs(volume - sequential.GetVolume(1e-8))).IsLessThanOrEqualTo(1e-9 * expected);
            foreach (var (point, material) in new[] { (new Point3d(20,15,20.5), true),
                (new Point3d(20,15,3), false), (new Point3d(20,15,8), true),
                (new Point3d(20,17,.1), false), (new Point3d(20,17,1.1), true) })
            {
                var location = combined.ClassifyPoint(point).Region;
                await Assert.That(location.HasValue && combined.GetRegion(location.Value).IsVoid == !material).IsTrue();
            }
        }
    }

    private static string Kinds(Brep body) => string.Join(",", body.Faces.ToArray().Select(f =>
        f.SurfaceLabel?.GetType().Name ?? "Plane").Order());

    private static BrepEdgeRound Pick(Brep body, Point3d point) => new(body.ClosestEdgeTo(point)!.Value.Edge!.Value, 1);

    private static BrepRecord Run(BrepRecord source, BrepEdgeRound[] selection, out Brep body)
    {
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(source, selection, out var record, out var added, out var reason) ||
            added.Length != selection.Length || reason is not null) throw new InvalidOperationException($"Selected rounds failed. {reason}");
        record!.ValidateTopology(requireMatchingTrimParameters: true);
        body = BrepConverter.ToKernel(record, validateTopology: true);
        if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || !body.CheckBrep(BrepValidationLevel.Full).IsValid ||
            !body.CheckOutwardSolid().IsOutward) throw new InvalidOperationException("The selected chains must bound one outward material region.");
        return record;
    }
}
