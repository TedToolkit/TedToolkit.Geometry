// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays geometry.rs::actual_constructed_first_rail_merges_with_the_retained_intersector.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class RetainedFilletRailImprintTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_imprint_the_actual_selected_fillet_rail_and_keep_both_operand_identities(bool alongX)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = stock.ClosestEdgeTo(new(0, 0, 15))!.Value.Edge!.Value;
        var original = BrepConverter.ToRecordWithRadialUses(stock);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(original, [new(guide, .5)], out var made, out var fillets)).IsTrue();
        var intermediate = BrepConverter.ToKernel(made!, validateTopology: true);
        var fillet = fillets.Single();
        var mid = alongX ? new Point3d(.5, 0, 15) : new Point3d(0, .5, 15);
        var support = stock.FindFace(mid)!.Value;
        var rail = intermediate.GetFaceEdgeIds(fillet).Single(id =>
        {
            var edge = intermediate.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(mid).Length < 1e-8;
        });
        var originalFaces = intermediate.Faces.Length;
        var originalEdges = intermediate.Edges.Length;
        await Assert.That(stock.TryImprintRetainedFilletRail(support, intermediate, fillet, rail, out var imprinted)).IsTrue();
        var body = imprinted!.Target;
        await Assert.That(ReferenceEquals(intermediate, imprinted.Intermediate)).IsTrue();
        await Assert.That(imprinted.IntermediateRail).IsEqualTo(rail);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(6000d).Within(1e-7);
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(2200d).Within(1e-7);
        var split = body.GetEdge(imprinted.TargetRail);
        var source = intermediate.GetEdge(rail);
        await Assert.That(split.Interval).IsEqualTo(source.Interval);
        await Assert.That(body.GetRadialEdgeUses(imprinted.TargetRail).ToArray().Select(s => s.Face).ToHashSet()
            .SetEquals([support, imprinted.NewFace])).IsTrue();
        foreach (var t in new[] { 0d, .25, .5, .75, 1d })
        {
            var parameter = split.Interval.Evaluate(t);
            await Assert.That(split.Curve.Evaluate(parameter).OffsetFrom(source.Curve.Evaluate(parameter)).Length).IsLessThan(1e-8);
        }
        await Assert.That(body.GetVertex(split.StartVertex!.Value).Point.OffsetFrom(
            intermediate.GetVertex(source.StartVertex!.Value).Point).Length).IsLessThan(1e-8);
        await Assert.That(body.GetVertex(split.EndVertex!.Value).Point.OffsetFrom(
            intermediate.GetVertex(source.EndVertex!.Value).Point).Length).IsLessThan(1e-8);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That((intermediate.Faces.Length, intermediate.Edges.Length)).IsEqualTo((originalFaces, originalEdges));
        await Assert.That(body.TryImprintRetainedFilletRail(support, intermediate, fillet, rail, out var repeated)).IsFalse();
        await Assert.That(repeated).IsNull();
        var distant = stock.FindFace(new(10, 10, 15))!.Value;
        await Assert.That(stock.TryImprintRetainedFilletRail(distant, intermediate, fillet, rail, out var off)).IsFalse();
        await Assert.That(off).IsNull();
        var unused = Enumerable.Range(0, intermediate.Faces.Length).Select(i => new BrepFaceId(i))
            .First(id => !intermediate.GetFaceEdgeIds(id).Contains(rail));
        await Assert.That(stock.TryImprintRetainedFilletRail(support, intermediate, unused, rail, out var unrelated)).IsFalse();
        await Assert.That(unrelated).IsNull();
        await Assert.That(() => stock.TryImprintRetainedFilletRail(support, intermediate, fillet, rail, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }
}
