// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports issue_1462_a_surface_fillet_splits_the_base_faces_with_their_origins.

namespace TedToolkit.Geometry.Tests;

internal sealed class LinearPlanarSurfaceFilletTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Owned_supports_split_at_both_rails_with_their_original_attributes(bool separate)
    {
        var a = BrepPrimitives.CreateSurfaceSheet(Floor());
        var b = BrepPrimitives.CreateSurfaceSheet(Wall());
        var first = new BrepProvenance(separate ? a : BrepStitcher.Gather([a, b])).WithFace(new(0), new Origin(17));
        var secondFace = new BrepFaceId(separate ? 0 : 1);
        if (!separate)
            first = first.WithFace(secondFace, new Origin(31));
        var second = separate ? new BrepProvenance(b).WithFace(secondFace, new Origin(31)) : first;
        await Assert.That(first.TryCreateLinearPlanarSurfaceFillet(new(0), second, secondFace, 2, 2, .01, out var fillet)).IsTrue();
        await Assert.That(ReferenceEquals(fillet!.FirstBase, fillet.SecondBase)).IsEqualTo(!separate);
        await Assert.That(fillet.Sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(fillet.Sheet.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var bodies = separate ? new[] { fillet.FirstBase, fillet.SecondBase } : [fillet.FirstBase];
        var tags = new List<int>();
        var railStations = new List<(int Source, double Station)>();
        foreach (var snapshot in bodies)
        {
            await Assert.That(snapshot.Body.Faces.Length).IsEqualTo(separate ? 2 : 4);
            await Assert.That(snapshot.Body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            for (var i = 0; i < snapshot.Body.Faces.Length; i++)
                tags.Add(snapshot.GetFace<Origin>(new(i))!.Source);
            for (var i = 0; i < snapshot.Body.Edges.Length; i++)
            {
                var radial = snapshot.Body.GetRadialEdgeUses(new(i)).ToArray();
                if (radial.Select(u => u.Face).Distinct().Count() != 2)
                    continue;
                var edge = snapshot.Body.GetEdge(new(i));
                var p = edge.Curve.Evaluate(edge.Interval.Midpoint);
                var source = snapshot.GetFace<Origin>(radial[0].Face)!.Source;
                await Assert.That(snapshot.GetFace<Origin>(radial[1].Face)!.Source).IsEqualTo(source);
                await Assert.That(p.Y).IsEqualTo(5).Within(1e-8);
                railStations.Add((source, source == 17 ? p.X : p.Z));
            }
        }
        await Assert.That(tags.Order().ToArray()).IsEquivalentTo(new[] { 17, 17, 31, 31 });
        await Assert.That(railStations.Count).IsEqualTo(2);
        await Assert.That(railStations.Single(v => v.Source == 17).Station).IsEqualTo(3).Within(1e-8);
        await Assert.That(railStations.Single(v => v.Source == 31).Station).IsEqualTo(2).Within(1e-8);
        await Assert.That(first.Body.Faces.Length).IsEqualTo(separate ? 1 : 2);
        await Assert.That(second.Body.Faces.Length).IsEqualTo(separate ? 1 : 2);
    }

    [Test]
    public async Task Unequal_signed_offsets_make_straight_transverse_sections_between_their_contacts()
    {
        await Assert.That(ExactRoundBuilder.TryCreateLinearPlanarSurfaceFillet(Floor(), Wall(), -3, 2, .01, out var sheet)).IsTrue();
        var patch = sheet!.Faces[0].Surface;
        await Assert.That(patch.DegreeV).IsEqualTo(1);
        for (var i = 0; i <= 4; i++)
        for (var j = 0; j <= 4; j++)
        {
            var u = i / 4d;
            var v = j / 4d;
            var p = patch.Evaluate(u, v);
            await Assert.That(p.X).IsEqualTo(3 + 2 * v).Within(1e-8);
            await Assert.That(p.Z).IsEqualTo(-3 * v).Within(1e-8);
            await Assert.That(Math.Abs(p.Y - 5)).IsEqualTo(Math.Abs(20 * u - 10)).Within(1e-8);
        }
        var same = new BrepProvenance(BrepPrimitives.CreateSurfaceSheet(Floor()));
        await Assert.That(same.TryCreateLinearPlanarSurfaceFillet(new(0), same, new(0), 2, 2, .01, out var repeated)).IsFalse();
        await Assert.That(repeated).IsNull();
        var clipped = new BrepProvenance(BrepPrimitives.CreateSurfaceSheet(Wall(), new Bounds2d(new ParameterInterval(0, .5), new ParameterInterval(0, .5))));
        await Assert.That(same.TryCreateLinearPlanarSurfaceFillet(new(0), clipped, new(0), 2, 2, .01, out var missing)).IsFalse();
        await Assert.That(missing).IsNull();
        await Assert.That(() => same.TryCreateLinearPlanarSurfaceFillet(new(0), same, new(0), 2, 2, .01, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Floor() => BSplineSurface.CreateBilinear(new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0));
    private static BSplineSurface Wall() => BSplineSurface.CreateBilinear(new(5, 0, -5), new(5, 0, 5), new(5, 10, -5), new(5, 10, 5));

    private sealed record Origin(int Source) : IBrepProvenance<Origin>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 14620;
        public Origin Split(Origin? child) => this;
        public Origin Merge(Origin? survivor) => this;
        public Origin Coincident(Origin? survivor) => this;
    }
}
