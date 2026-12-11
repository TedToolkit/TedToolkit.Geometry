// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises live split-face updates on distinct target and pseudo topology.

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendSupportSplitTests
{
    private static readonly Bounds2d CutDomain = new(-5, -2, 8, 2);

    [Test]
    public async Task Should_reassign_the_retained_rails_then_the_corner_vertices_on_an_actual_face_split()
    {
        var target = Sheet(default, 8, 4);
        var pseudo = Sheet(new(2, 1, 0), 4, 2);
        var rails = Enumerable.Range(0, pseudo.Edges.Length).Reverse().Select(i => new BrepEdgeId(i)).ToArray();
        var corners = Enumerable.Range(0, pseudo.Vertices.Length).Select(i => new BrepVertexId(i)).ToArray();
        var result = target.SplitBlendSupport(new(0), Cutter(4), CutDomain, pseudo, rails, corners)!;
        await Assert.That(result.PseudoBody == pseudo && result.Target != target).IsTrue();
        await Assert.That(result.Descendants.Length).IsEqualTo(2);
        await Assert.That(result.Descendants[0]).IsEqualTo(new BrepFaceId(0));
        await Assert.That(result.Target.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.Rails.Select(r => r.Rail).SequenceEqual(rails)).IsTrue();
        await Assert.That(result.Corners.Select(v => v.Vertex).SequenceEqual(corners)).IsTrue();
        foreach (var binding in result.Rails)
        {
            var edge = pseudo.GetEdge(binding.Rail);
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var expected = midpoint.X == 4 ? result.Descendants[0] : Unique(midpoint);
            await Assert.That(binding.Support).IsEqualTo(expected);
            await Assert.That(binding.OtherFaces.Single()).IsEqualTo(result.Descendants.Single(id => id != expected));
        }
        foreach (var binding in result.Corners)
            await Assert.That(binding.Support).IsEqualTo(Unique(pseudo.GetVertex(binding.Vertex).Point));
        await Assert.That(result.Corners.Select(v => v.Support).Distinct().Count()).IsEqualTo(2);
        await Assert.That(target.Faces.Length).IsEqualTo(1);

        BrepFaceId Unique(Point3d p) => result.Descendants.Single(id =>
            result.Target.ClassifyFaceUv(id, new(p.X, p.Y), 1e-7).Location == BrepFacePointLocation.Interior);
    }

    [Test]
    public async Task Should_leave_a_contact_on_the_cut_with_its_original_owner_and_handle_absent_splits()
    {
        var target = Sheet(default, 8, 4);
        var pseudo = Sheet(new(4, 1, 0), 2, 2);
        var seam = Enumerable.Range(0, pseudo.Vertices.Length).Select(i => new BrepVertexId(i)).First(id => pseudo.GetVertex(id).Point.X == 4);
        var face = new BrepFaceId(0);
        var res = target.SplitBlendSupport(face, Cutter(4), CutDomain, pseudo, [], [seam]);
        await Assert.That(res!.Corners.Single().Support).IsEqualTo(face);
        await Assert.That(target.SplitBlendSupport(face, Cutter(20), CutDomain, pseudo, [], [seam])).IsNull();
        var off = Sheet(new(1, 1, 2), 2, 2);
        await Assert.That(() => target.SplitBlendSupport(face, Cutter(4), CutDomain, off, [], [new(0)])).Throws<NotSupportedException>();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => target.SplitBlendSupport(face, Cutter(4), CutDomain, pseudo, [], [seam], cancelled.Token))
            .Throws<OperationCanceledException>();
        await Assert.That(target.Faces.Length).IsEqualTo(1);
    }

    [Test]
    public async Task Should_resolve_a_drop_in_only_one_trim_domain_before_using_the_body_tolerance()
    {
        var target = Sheet(default, 8, 4).WithTolerance(.1);
        var pseudo = Sheet(new(3.99, 1, 0), .02, 2);
        var vertices = Enumerable.Range(0, 4).Select(i => new BrepVertexId(i)).ToArray();
        var split = target.SplitBlendSupport(new(0), Cutter(4), CutDomain, pseudo, [], vertices)!;
        await Assert.That(split.Corners.Select(c => c.Support).Distinct().Count()).IsEqualTo(2);
        foreach (var corner in split.Corners)
        {
            var point = pseudo.GetVertex(corner.Vertex).Point;
            await Assert.That(split.Target.ClassifyFaceUv(corner.Support, new(point.X, point.Y), 1e-6).Location)
                .IsEqualTo(BrepFacePointLocation.Interior);
        }
    }

    private static Brep Sheet(Point3d origin, double width, double height) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, new(1, 0, 0), new(0, 1, 0)), new(0, 0, width, height));

    private static PlanarSurface3d Cutter(double x) => new(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1));
}
