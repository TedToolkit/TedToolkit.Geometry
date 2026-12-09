// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the upper-half stock from solidcore-ops/src/offset/tests.rs::drilled_half_torus.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TorusEquatorialBooleanTests
{
    /// <summary>Retains two exact annular rims when a box cuts the torus through its equator.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_exact_equatorial_rims_in_either_operand_order(bool torusFirst)
    {
        const double major = 30;
        const double tube = 8;
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, major, tube);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-40, -40, 0)), 80, 80, 16);
        var half = Brep.Boolean(torusFirst ? torus : box, torusFirst ? box : torus, BrepBooleanOperation.Intersection);

        await Assert.That(half.IsManifoldSolid).IsTrue();
        await Assert.That(half.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(half.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(half.GetVolume(1e-10)).IsEqualTo(Math.PI * Math.PI * major * tube * tube).Within(1e-6);
        var torusFaceId = Enumerable.Range(0, half.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => half.GetFace(id).SurfaceLabel is TorusFaceLabel);
        var floorId = Enumerable.Range(0, half.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => half.GetFace(id).Loops.Length == 2 && half.GetFace(id).Plane is not null);
        var floor = half.GetFace(floorId);
        var loops = floor.Loops.ToArray();
        await Assert.That(loops.Length).IsEqualTo(2);
        for (var i = 0; i < loops.Length; i++)
        {
            var expectedRadius = major + (i == 0 ? tube : -tube);
            var sweep = 0d;
            foreach (var use in half.GetLoop(loops[i]).Edges.ToArray())
            {
                var edge = half.GetEdge(use.Edge);
                if (edge.Curve is not BSplineCurve spline ||
                    !spline.TryGetAnalyticGeometry(out var geometry, edge.Interval) || geometry is not CircularArc3d arc)
                    throw new InvalidOperationException("The equatorial rim has no exact circular spline.");
                if (i == 1)
                    await Assert.That(edge.CurveLabel is Circle3d).IsTrue();
                await Assert.That(arc.Circle.Radius).IsEqualTo(expectedRadius).Within(1e-8);
                await Assert.That(arc.Circle.Center.OffsetFrom(default).Length).IsLessThan(1e-8);
                sweep += arc.EndAngleRadians - arc.StartAngleRadians;
                var radial = half.GetRadialEdgeUses(use.Edge).ToArray();
                await Assert.That(radial.Select(item => item.Face).ToHashSet().SetEquals([floorId, torusFaceId])).IsTrue();
                await Assert.That(radial[0].IsUpper).IsNotEqualTo(radial[1].IsUpper);
                foreach (var occurrence in radial)
                {
                    var face = half.GetFace(occurrence.Face);
                    var trim = half.GetLoop(face.Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
                    if (trim.Edge is not { } rim)
                        throw new InvalidOperationException("Expected an equatorial rim occurrence.");
                    var paired = new BrepEdgeUse(rim, trim.IsReversed, trim.ParameterCurve);
                    await Assert.That(new ParameterInterval(paired.ParameterCurve.DomainStart, paired.ParameterCurve.DomainEnd))
                        .IsEqualTo(edge.Interval);
                    foreach (var station in new[] { 0d, .25, .5, .75, 1d })
                    {
                        var uv = half.EvaluateParameterCurve(paired, station);
                        var point = half.EvaluateEdgeUse(paired, station);
                        await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-8);
                    }
                }
            }
            await Assert.That(sweep).IsEqualTo(Math.Tau).Within(1e-8);
        }
    }
}
