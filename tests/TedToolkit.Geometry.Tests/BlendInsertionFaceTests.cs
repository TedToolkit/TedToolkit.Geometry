// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the insertion surface owner, equal-local-index and retained-curve query cases.

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendInsertionFaceTests
{
    [Test]
    public async Task Should_classify_a_live_operation_curve_against_the_actual_trimmed_face_in_each_role()
    {
        var target = Sheet(default);
        var pseudo = Sheet(new(0, .5, 0));
        var intermediate = Sheet(new(0, 1, 0));
        var insertion = new BrepBlendInsertion(new(), target, pseudo, intermediate);
        var roleFaces = Enum.GetValues<BrepInsertionBody>().Select(role => insertion.BindFace(role, new(0))).ToArray();
        var bspline = new LineSegment3d(new(0, 1, 0), new(3, 1, 0)).ToBSplineCurve();
        var curve = insertion.Curves.Retain(bspline);
        for (var index = 0; index < roleFaces.Length; index++)
        {
            var bound = roleFaces[index];
            var body = new[] { target, pseudo, intermediate }[index];
            await Assert.That(bound.Body == body && bound.Face.Index == 0 && bound.Role == (BrepInsertionBody)index).IsTrue();
            await Assert.That(insertion.ResolveFace(bound) == body.Faces[0]).IsTrue();
            await Assert.That(insertion.TryClassifyCurve(bound, curve, out var classified)).IsTrue();
            var location = classified!.Intervals[0].Midpoint.Classification;
            await Assert.That(location.Location).IsEqualTo(index == 2 ? BrepFacePointLocation.Edge : BrepFacePointLocation.Interior);
            if (index == 2)
            {
                var edge = body.GetEdge(location.Edge!.Value);
                await Assert.That(edge.Curve.Evaluate(edge.Interval.Midpoint)).IsEqualTo(new Point3d(1.5, 1, 0));
            }
        }
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => insertion.TryClassifyCurve(roleFaces[0], curve, out _, cancellationToken: cancelled.Token))
            .Throws<OperationCanceledException>();
        insertion.Curves.Destroy(curve);
        await Assert.That(target.Faces.Length + pseudo.Faces.Length + intermediate.Faces.Length).IsEqualTo(3);
    }

    [Test]
    public async Task Should_reject_a_foreign_context_a_substituted_body_and_a_replaced_surface()
    {
        var source = Sheet(default);
        var faceArray = source.Faces.ToArray();
        var alias = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), faceArray,
            source.Shells.ToArray(), source.Regions.ToArray());
        var shifted = Sheet(new(0, 0, 1));
        var context = new KernelGeometryContext();
        var insertion = new BrepBlendInsertion(context, alias, source, shifted);
        var handle = insertion.BindFace(BrepInsertionBody.Target, new(0));
        var same = new BrepBlendInsertion(context, alias, shifted, source);
        await Assert.That(same.ResolveFace(handle) == alias.Faces[0]).IsTrue();
        await Assert.That(() => new BrepBlendInsertion(new(), alias, source, shifted).ResolveFace(handle)).Throws<ArgumentException>();
        await Assert.That(() => new BrepBlendInsertion(context, source, alias, shifted).ResolveFace(handle)).Throws<ArgumentException>();
        faceArray[0] = shifted.Faces[0];
        await Assert.That(() => insertion.ResolveFace(handle)).Throws<ArgumentException>();
        var rebound = insertion.BindFace(BrepInsertionBody.Target, new(0));
        await Assert.That(insertion.ResolveFace(rebound) == shifted.Faces[0]).IsTrue();
    }

    private static Brep Sheet(Point3d origin) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 3, 2));
}
