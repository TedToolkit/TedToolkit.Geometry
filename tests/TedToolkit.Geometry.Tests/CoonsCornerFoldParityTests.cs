// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/tests/face_cvs.rs dart and convex prisms.

namespace TedToolkit.Geometry.Tests;

internal sealed class CoonsCornerFoldParityTests
{
    [Test]
    [Arguments(1.5)]
    [Arguments(1.95)]
    [Arguments(1.99)]
    public async Task Should_refuse_a_fold_at_the_reflex_corner_of_a_prism_cap(double t)
    {
        var (prism, top) = DartPrism(t);
        await Assert.That(() => prism.GetFaceControlSurface(top)).Throws<NotSupportedException>()
            .WithMessageMatching("*folds*");
    }

    [Test]
    [Arguments(2.05)]
    [Arguments(2.5)]
    [Arguments(3.0)]
    public async Task Should_keep_the_control_net_of_a_convex_prism_cap(double t)
    {
        var (prism, top) = DartPrism(t);
        var net = prism.GetFaceControlSurface(top);
        await Assert.That(net.ControlPoints.Length).IsEqualTo(net.ControlPointCountU * net.ControlPointCountV);
        await Assert.That(net.ControlPoints.ToArray().Any(point =>
            point.TryGetDistance(new(t, t, 1), out var gap) && gap.Value < 1e-12)).IsTrue();
    }

    [Test]
    public async Task Should_sample_inside_the_chart_even_when_the_corner_itself_turns_over()
    {
        // det J = 16 + 4(t - 4)(u + v) is negative at the tip and positive at the pinned inset.
        const double t = 1.9999;
        var face = EditableControlSheetTests.Polygon(default, new(4, 0, 0), new(t, t, 0), new(0, 4, 0));
        var net = face.CreateEditableControlSheet(new(0)).GetSplineSheetControlSurface();
        await Assert.That(net.ControlPoints.ToArray().Any(point =>
            point.TryGetDistance(new(t, t, 0), out var gap) && gap.Value < 1e-12)).IsTrue();
    }

    private static (Brep Prism, BrepFaceId Top) DartPrism(double t)
    {
        Point2d[] corners = [default, new(4, 0), new(t, t), new(0, 4)];
        var segments = corners.Select((point, i) => new ProfileLine(point, corners[(i + 1) % corners.Length]));
        var prism = BrepPrimitives.CreateProfilePrism(new(new([.. segments]), []), Frame3d.Identity, 0, 1);
        var top = Enumerable.Range(0, prism.Faces.Length).Single(i =>
            prism.GetLoop(prism.Faces[i].Loops[0]).Edges.ToArray().All(use =>
            {
                var edge = prism.GetEdge(use.Edge);
                return prism.GetVertex(edge.StartVertex!.Value).Point.Z == 1 &&
                    prism.GetVertex(edge.EndVertex!.Value).Point.Z == 1;
            }));
        return (prism, new(top));
    }
}
