// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises lending actual curves, face bindings and constructed intermediate geometry across successive target edits.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendInsertionSessionTests
{
    [Test]
    public async Task Successive_rail_insertions_keep_the_live_curve_store_and_intermediate_identity()
    {
        var target = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = target.ClosestEdgeTo(new(0, 0, 15))!.Value.Edge!.Value;
        await Assert.That(BrepOperations.TryRoundSelectedEdges(BrepConverter.ToRecordWithRadialUses(target),
            [new(guide, .5)], out var made, out var faces)).IsTrue();
        var built = BrepConverter.ToKernel(made!, validateTopology: true);
        var session = new BrepBlendInsertion(new(), target, target, built);
        var fillet = session.BindFace(BrepInsertionBody.Intermediate, faces.Single());
        var profile = session.Curves.Retain(new LineSegment3d(new(0, 2, 1), new(0, 2, 29)).ToBSplineCurve());
        var retained = session.Curves.Get(profile);
        var top = new Point3d(0, .5, 15);
        var other = new Point3d(.5, 0, 15);
        var support = session.BindFace(BrepInsertionBody.Target, target.FindFace(top)!.Value);
        var wrongRole = session.BindFace(BrepInsertionBody.Pseudo, support.Face);
        await Assert.That(() => session.TryImprintRail(wrongRole, fillet, RailAt(top), out _, out _)).Throws<ArgumentException>();
        await Assert.That(session.TryImprintRail(support, fillet, RailAt(top), out var first, out var edit)).IsTrue();
        await Assert.That(ReferenceEquals(first!.Curves.Get(profile), retained)).IsTrue();
        await Assert.That(first.ResolveFace(fillet) == built.GetFace(fillet.Face)).IsTrue();
        await Assert.That(() => first.ResolveFace(support)).Throws<ArgumentException>();
        var nextSupport = first.BindFace(BrepInsertionBody.Target, target.FindFace(other)!.Value);
        await Assert.That(ReferenceEquals(nextSupport.Body, edit!.Target)).IsTrue();
        await Assert.That(first.TryImprintRail(nextSupport, fillet, RailAt(top), out var failed, out var ignored)).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(ignored).IsNull();
        await Assert.That(first.TryImprintRail(nextSupport, fillet, RailAt(other), out var last, out var result)).IsTrue();
        await Assert.That(result!.Target.Faces.Length).IsEqualTo(8);
        await Assert.That(result.Target.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(target.Faces.Length).IsEqualTo(6);
        last!.Curves.Destroy(profile);
        await Assert.That(() => session.Curves.Get(profile)).Throws<ArgumentException>();

        BrepEdgeId RailAt(Point3d middle) => built.GetFaceEdgeIds(fillet.Face).Single(id =>
        {
            var edge = built.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(middle).Length < 1e-8;
        });
    }
}