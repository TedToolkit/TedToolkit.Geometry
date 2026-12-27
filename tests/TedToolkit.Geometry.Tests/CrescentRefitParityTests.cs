// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/face_cvs.rs::a_rebuild_that_turns_a_solid_inside_out_is_refused.

namespace TedToolkit.Geometry.Tests;

internal sealed class CrescentRefitParityTests
{
    [Test]
    public async Task Should_refuse_the_inverted_chord_and_keep_the_quadratic_wall_on_the_same_solid()
    {
        var body = BrepPrimitives.CreateExtrusion([Arch(0, 4, 2), Arch(4, 0, 1)], new(0, 0, 1), 2);
        var outer = new BrepFaceId(Enumerable.Range(0, body.Faces.Length)
            .Single(i => body.Faces[i].NurbsForm is { DegreeU: 1, DegreeV: 3 } surface &&
                surface.ControlPoints.ToArray().Max(p => p.Y) == 2));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var original = body.GetFace(outer).NurbsForm;

        // The straight chord fits the budget but passes inside the return arch.
        // A tighter limit still reports the proposed fit before the solid check.
        BrepFaceRefitPlan chord = new(outer, 1, 1, 1, 1);
        var miss = body.RefitSplineFaces([chord], 1);
        await Assert.That(miss.Body).IsNull();
        await Assert.That(miss.DeviationBounds.Single()).IsGreaterThanOrEqualTo(1.5);
        await Assert.That(miss.DeviationBounds.Single()).IsLessThan(3d);
        await Assert.That(() => body.RefitSplineFaces([chord], 3)).Throws<InvalidOperationException>()
            .WithMessageMatching("*outward solid*");
        await Assert.That(body.GetFace(outer).NurbsForm).IsSameReferenceAs(original);

        BrepFaceRefitPlan quadratic = new(outer, 1, 2, 1, 4);
        var fit = body.RefitSplineFaces([quadratic], 3);
        var accepted = fit.Body ?? throw new InvalidOperationException("Missing quadratic wall.");
        await Assert.That(fit.DeviationBounds.Single()).IsLessThanOrEqualTo(3d);
        await Assert.That(accepted.GetFace(outer).NurbsForm.DegreeV).IsEqualTo(2);
        await Assert.That(accepted.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(accepted.CheckTopology().Length).IsEqualTo(0);

        static BSplineCurve Arch(double start, double end, double rise)
        {
            var step = (end - start) / 4;
            return new(3, [new(start, 0, 0), new(start + step, rise, 0), new(end - step, rise, 0), new(end, 0, 0)],
                [0, 0, 0, 0, 1, 1, 1, 1]);
        }
    }
}
