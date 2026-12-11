// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Checks the corner-free planar circular definition from fillet_standard_solver/p2.rs on authored affine stations.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class VariableRoundRailCornerTests
{
    private const double Bound = 1e-7;

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_certify_a_single_round_over_exactly_collinear_authored_radius_knots(bool reversed, bool weighted)
    {
        double[] radii = reversed ? [.75, .625, .375, .25] : [.25, .375, .625, .75];
        double[] knots = [0, 0, .25, .75, 1, 1];
        double[] weights = weighted ? [2, 2, 2, 2] : [];
        var definition = CreateDefinition(radii, knots, weights);
        var compact = CreateDefinition([radii[0], radii[^1]], [0, 0, 1, 1]);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var form)).IsTrue();
        await Assert.That(definition.TryCreateSplineForm(Bound, out var general)).IsTrue();
        await Assert.That(definition.TryCreateStraightSplineForm(new(.125, .875), Bound, out var clipped)).IsTrue();
        if (form is null || general is null || clipped is null || definition.RadiusLaw is not { } authored)
            throw new InvalidOperationException("The original affine radius law must certify in its authored parameter.");
        await Assert.That(ReferenceEquals(form.Definition, definition)).IsTrue();
        await Assert.That((form.NurbsForm.DegreeU, form.NurbsForm.DegreeV)).IsEqualTo((1, 2));
        await Assert.That(clipped.NurbsForm.ActiveSurfaceBounds.U).IsEqualTo(new ParameterInterval(.125, .875));

        var body = BrepPrimitives.CreateRectangularSplineSheet(form.NurbsForm, null).WithProceduralBlend(new(0), form);
        var json = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        var portable = JsonSerializer.Deserialize<BrepRecord>(json) ?? throw new InvalidOperationException("The sheet must survive exchange.");
        BrepConverter.ValidateRecord(portable);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(restored))).IsEqualTo(json);
        var actual = restored.GetFace(new(0)).ProceduralBlend;
        if (actual is not { Definition: CircularRoundSurface3d { RadiusLaw: { } retained } })
            throw new InvalidOperationException("Exchange must retain the original rolling-ball radius law.");
        await Assert.That(retained.Knots.SequenceEqual(knots) && retained.Weights.SequenceEqual(weights) &&
            retained.ControlPoints.SequenceEqual(authored.ControlPoints)).IsTrue();

        // The two guide feet lie on z=0 and x=0; every section point lies on its station's ball.
        foreach (var station in new[] { 0d, .125, .25, .5, .75, .875, 1d })
        {
            var radius = radii[0] + (radii[^1] - radii[0]) * station;
            var center = new Point3d(radius, 8 * station, radius);
            await Assert.That(Math.Abs(actual.Evaluate(station, 0).Z)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(actual.Evaluate(station, 1).X)).IsLessThan(1e-12);
            foreach (var cross in new[] { 0d, .2, .5, .8, 1d })
            {
                var point = actual.Evaluate(station, cross);
                await Assert.That(point.OffsetFrom(center).Length).IsEqualTo(radius).Within(1e-12);
                await Assert.That(point.OffsetFrom(compact.Evaluate(station, cross)).Length).IsLessThan(1e-12);
                await Assert.That(point.OffsetFrom(general.NurbsForm.Evaluate(station, cross)).Length).IsLessThan(Bound);
            }
        }
        foreach (var knot in new[] { .25, .75 })
        foreach (var cross in new[] { 0d, 1d })
        {
            var before = actual.EvaluateWithDerivatives(knot, cross, SplineKnotSide.Left).DerivativeU;
            var after = actual.EvaluateWithDerivatives(knot, cross, SplineKnotSide.Right).DerivativeU;
            await Assert.That(before.Subtract(after).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_a_changed_radius_law_out_of_the_exact_affine_chart(bool changeWeights)
    {
        var definition = CreateDefinition([.25, changeWeights ? .5 : Math.BitIncrement(.5), .75],
            [0, 0, .5, 1, 1], changeWeights ? [1, 2, 3] : []);
        await Assert.That(definition.TryCreateStraightSplineForm(Bound, out var whole)).IsFalse();
        await Assert.That(whole).IsNull();
        await Assert.That(definition.TryCreateStraightSplineForm(new(0, .5), Bound, out _)).IsTrue();
        await Assert.That(definition.TryCreateStraightSplineForm(new(.5, 1), Bound, out _)).IsTrue();
    }

    private static CircularRoundSurface3d CreateDefinition(double[] radii, double[] knots, double[]? weights = null)
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var law = new BSplineCurve(1, Array.ConvertAll(radii, radius => new Point3d(radius, 0, 0)), knots, weights);
        var a = new BSplineCurve2d(1, [new(radii[0], 0), new(radii[^1], 8)], [0, 0, 1, 1]);
        var b = new BSplineCurve2d(1, [new(0, radii[0]), new(8, radii[^1])], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateCircularRoundSurface(new(first, 1), new(second, 1),
            new LineSegment3d(default, new(0, 8, 0)), a, b, law);
    }
}
