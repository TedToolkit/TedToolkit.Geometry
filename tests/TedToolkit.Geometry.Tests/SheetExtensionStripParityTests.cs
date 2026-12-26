// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the translated cases in kernel-solidcore/src/surface_extend.rs:
// a_law_extension_at_zero_is_the_natural_one, a_law_extension_on_a_plane_at_30_degrees,
// a_law_extension_off_a_cylinder and law_extensions_refused.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetExtensionStripParityTests
{
    private static readonly double[] Linear = [0, 0, 1, 1];

    [Test]
    [Arguments(0)]
    [Arguments(30)]
    [Arguments(-30)]
    [Arguments(90)]
    [Arguments(-90)]
    public async Task Should_keep_the_square_and_generate_one_face_from_its_right_edge(int degrees)
    {
        BrepEdgeId edge = new(1);
        var source = BrepPrimitives.CreateSurfaceSheet(Square()).WithFaceMassAttribute(new(0), new(2, 1))
            .WithEdgeMassAttribute(edge, new(3, 2)).WithVertexMassAttribute(new(0), new(4, .2));
        var angle = degrees * (Math.PI / 180);
        var extension = source.ExtendSheetByTranslatedStrip(edge, 5, angle);
        var result = extension.Body;
        await Assert.That(extension.KeptFace.Index).IsEqualTo(0);
        await Assert.That(extension.GeneratedFace.Index).IsEqualTo(1);
        await Assert.That(extension.Seam).IsEqualTo(edge);
        await Assert.That(result.GetFace(extension.KeptFace).MassAttribute).IsEqualTo(source.GetFace(new(0)).MassAttribute);
        await Assert.That(result.GetFace(extension.GeneratedFace).MassAttribute).IsNull();
        await Assert.That(result.GetEdge(extension.Seam).MassAttribute).IsEqualTo(source.GetEdge(edge).MassAttribute);
        await Assert.That(result.GetVertex(new(0)).MassAttribute).IsEqualTo(source.GetVertex(new(0)).MassAttribute);
        await Assert.That(result.GetFace(extension.KeptFace).NurbsForm.Evaluate(.5, .5)).IsEqualTo(new Point3d(5, 5, 0));
        var far = result.GetFace(extension.GeneratedFace).NurbsForm.Evaluate(.5, 1);
        await Assert.That(far.X).IsEqualTo(10 + 5 * Math.Cos(angle)).Within(1e-9);
        await Assert.That(far.Y).IsEqualTo(5d).Within(1e-9);
        await Assert.That(far.Z).IsEqualTo(5 * Math.Sin(angle)).Within(1e-9);
        await CheckSheet(result, edge, 150);
        await Assert.That(source.IsLaminaEdge(edge)).IsTrue();
    }

    [Test]
    public async Task Should_follow_the_face_normal_when_the_same_edge_runs_backwards_on_the_chart()
    {
        var swapped = BrepPrimitives.CreateSurfaceSheet(Square().SwapUV());
        var grown = swapped.ExtendSheetByTranslatedStrip(new(2), 5, Math.PI / 6);
        await CheckSheet(grown.Body, grown.Seam, 150);
        var end = grown.Body.GetFace(grown.GeneratedFace).NurbsForm.Evaluate(.5, 1);
        await Assert.That(end.X).IsEqualTo(10 + 5 * Math.Cos(Math.PI / 6)).Within(1e-9);
        await Assert.That(end.Z).IsEqualTo(-2.5).Within(1e-9);
        await Assert.That(grown.Body.GetFace(grown.GeneratedFace).FirstSideIsReversed).IsFalse();
    }

    [Test]
    public async Task Should_sew_a_rational_rim_or_a_generator_with_the_same_radius_or_flat_runout()
    {
        var w = Math.Sqrt(.5);
        var cylinder = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(2, 1,
            [new(10, 0, 0), new(10, 0, 20), new(10, 10, 0), new(10, 10, 20),
             new(0, 10, 0), new(0, 10, 20)], [0, 0, 0, 1, 1, 1], Linear, [1, 1, w, w, 1, 1]));
        var up = cylinder.ExtendSheetByTranslatedStrip(new(2), 5, 0);
        await CheckSheet(up.Body, up.Seam, 125 * Math.PI);
        var rim = up.Body.GetFace(up.GeneratedFace).NurbsForm.Evaluate(.5, 1);
        await Assert.That(double.Hypot(rim.X, rim.Y)).IsEqualTo(10d).Within(1e-9);
        await Assert.That(rim.Z).IsEqualTo(25d).Within(1e-9);

        var side = cylinder.ExtendSheetByTranslatedStrip(new(3), 5, 0);
        await CheckSheet(side.Body, side.Seam, 100 * Math.PI + 100);
        await Assert.That(side.Body.GetFace(side.GeneratedFace).NurbsForm.Evaluate(.5, 1).Y).IsEqualTo(-5d).Within(1e-9);
        await Assert.That(() => cylinder.ExtendSheetByTranslatedStrip(new(2), 5, Math.PI / 6))
            .Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_an_interior_seam_an_incomplete_domain_and_a_collapsed_strip()
    {
        var square = BrepPrimitives.CreateSurfaceSheet(Square());
        var sewn = square.ExtendSheetByTranslatedStrip(new(1), 5, 0);
        await Assert.That(() => sewn.Body.ExtendSheetByTranslatedStrip(sewn.Seam, 1, 0)).Throws<NotSupportedException>();
        var window = BrepPrimitives.CreateSurfaceSheet(Square(), new(.2, .1, .8, .9));
        await Assert.That(() => window.ExtendSheetByTranslatedStrip(new(1), 5, 0)).Throws<NotSupportedException>();
        await Assert.That(() => square.ExtendSheetByTranslatedStrip(new(1), square.Tolerance / 2, 0))
            .Throws<NotSupportedException>();
        foreach (var degrees in new[] { -91d, 120d, double.NaN, double.PositiveInfinity })
            await Assert.That(() => square.ExtendSheetByTranslatedStrip(new(1), 5, degrees * (Math.PI / 180)))
                .Throws<ArgumentOutOfRangeException>();
        using var stop = new CancellationTokenSource();
        stop.Cancel();
        await Assert.That(() => square.ExtendSheetByTranslatedStrip(new(1), 5, 0, stop.Token))
            .Throws<OperationCanceledException>();
        await Assert.That(square.Faces.Length).IsEqualTo(1);
        await Assert.That(square.Edges.Length).IsEqualTo(4);
    }

    private static async Task CheckSheet(Brep body, BrepEdgeId seam, double expectedArea)
    {
        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.Edges.Length).IsEqualTo(7);
        await Assert.That(body.Vertices.Length).IsEqualTo(6);
        await Assert.That(body.GetRadialEdgeUses(seam).Length).IsEqualTo(2);
        await Assert.That(body.IsOrientedSheet).IsTrue();
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.CheckToleranceGaps(BrepToleranceScope.Stitched).Passes).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expectedArea).Within(1e-6);
    }

    private static BSplineSurface Square() => new(1, 1,
        [default, new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], Linear, Linear);
}
