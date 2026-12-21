// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/cone/p2.rs::a_cone_ending_near_its_apex_is_recognised_wherever_it_sits.

namespace TedToolkit.Geometry.Tests;

internal sealed class NearApexConeRecognitionTests
{
    private const double BottomRadius = 3.760021e-6;
    private const double TopRadius = 3.175;
    private const double Height = 1.907730211;

    [Test]
    [Arguments(0d)]
    [Arguments(100d)]
    [Arguments(1000d)]
    public async Task Should_preserve_the_frame_and_sweep_of_a_translated_near_apex_cone(double offset)
    {
        var frame = Placement(offset);
        var cone = SurfaceOfRevolution3d.CreateCone(frame, BottomRadius, TopRadius, Height);
        foreach (var swap in new[] { false, true })
            foreach (var insideOut in new[] { false, true })
                foreach (var stretched in new[] { false, true })
                    await CheckCone(cone, frame.XAxis, swap, insideOut, stretched, $"{offset} mm {swap} {insideOut} {stretched}");
    }

    [Test]
    public async Task Should_take_the_reference_at_the_start_of_a_partial_sweep_on_the_far_circle()
    {
        var frame = Placement(100);
        var cone = SurfaceOfRevolution3d.CreateCone(frame, BottomRadius, TopRadius, Height)
            .WithStepDomain(new(35, 0, 167, Height));
        var radians = 35 * (Math.PI / 180);
        var reference = frame.XAxis.Scale(Math.Cos(radians)).Add(frame.YAxis.Scale(Math.Sin(radians)));
        await CheckCone(cone, reference, swap: false, insideOut: false, stretched: true, "partial sweep");
    }

    [Test]
    public async Task Should_not_recognize_a_double_cone_whose_end_circles_start_on_opposite_sides_of_the_axis()
    {
        var frame = Placement(100);
        var original = SurfaceOfRevolution3d.CreateCone(frame, BottomRadius, TopRadius, Height).ToBSplineSurface();
        var points = original.ControlPoints.ToArray();
        for (var u = 0; u < original.ControlPointCountU; u++)
        {
            var index = u * original.ControlPointCountV;
            points[index] = frame.Origin.Along(points[index].OffsetFrom(frame.Origin), -1);
        }
        var crossed = new BSplineSurface(original.DegreeU, original.DegreeV, points, original.KnotsU, original.KnotsV, original.Weights);
        await Assert.That(crossed.TryRecognizeAnalyticSupport(0, out _)).IsFalse();
    }

    private static Frame3d Placement(double offset)
    {
        _ = Frame3d.TryCreate(new(-offset, -1.05 * offset, .76 * offset), new(0, 0, 1), new(1, 0, 0), out var frame);
        return frame;
    }

    private static async Task CheckCone(SurfaceOfRevolution3d original, Vector3d expectedReference, bool swap,
        bool insideOut, bool stretched, string scenario)
    {
        var form = original.ToBSplineSurface();
        if (insideOut)
            form = form.ReverseV();
        if (swap)
            form = form.SwapUV();
        if (stretched)
            form = form.Reparameterize(new(0, 0, 1e9, 1e9));

        await Assert.That(form.TryRecognizeAnalyticSupport(0, out var recognized)).IsTrue().Because(scenario);
        await Assert.That(recognized!.IsCertified).IsTrue().Because(scenario);
        await Assert.That(recognized.Support is ConeSurface3d).IsTrue().Because(scenario);
        var cone = (ConeSurface3d)recognized.Support;
        // The managed support uses positive slope and starts at the first end in the authored
        // ruling parameter. Its independent sweep parameter starts at zero, in radians.
        var anchorHeight = insideOut ? Height : 0;
        var expectedOrigin = original.Frame.Origin.Along(original.Frame.ZAxis, anchorHeight);
        var expectedRadius = insideOut ? TopRadius : BottomRadius;
        var phaseGate = PositionTolerance(original.EvaluateStep(original.StepDomain.U.Min, Height));
        await Assert.That(cone.Frame.Origin.OffsetFrom(expectedOrigin).Length).IsLessThanOrEqualTo(PositionTolerance(expectedOrigin)).Because(scenario);
        await Assert.That(cone.RadiusAtOrigin).IsEqualTo(expectedRadius).Within(PositionTolerance(expectedOrigin)).Because(scenario);
        await Assert.That(cone.Frame.ZAxis.Subtract(original.Frame.ZAxis).Length * Height).IsLessThanOrEqualTo(phaseGate).Because(scenario);
        await Assert.That(cone.Frame.XAxis.Subtract(expectedReference).Length * TopRadius).IsLessThanOrEqualTo(phaseGate).Because(scenario);

        var from = cone.Frame.Translate(cone.Frame.ZAxis.Scale(-anchorHeight));
        var baseRadius = cone.RadiusAtOrigin - anchorHeight * cone.Slope;
        var farRadius = baseRadius + Height * cone.Slope;
        var rebuilt = SurfaceOfRevolution3d.CreateCone(from, baseRadius, farRadius, Height)
            .WithStepDomain(new(0, 0, original.StepDomain.U.Length, Height));
        var rebuiltSpline = rebuilt.ToBSplineSurface();
        foreach (var (fu, fv) in new[] { (.4567, .7654), (.1, .05), (.9, .95), (.5, .5) })
        {
            var u = original.StepDomain.U.Evaluate(fu);
            var v = original.StepDomain.V.Evaluate(fv);
            var relativeAngle = u - original.StepDomain.U.Min;
            var originalPoint = original.EvaluateStep(u, v);
            var recoveredPoint = cone.Evaluate(relativeAngle * (Math.PI / 180), v - anchorHeight);
            var gate = PositionTolerance(originalPoint);

            // The exact angular-to-spline map of the authored form is independent of the radius
            // of the circle used for recognition. Carry it through the net's reversal, swap and stretch.
            var uv = original.ConvertStepToSpline(u, v);
            var domain = original.SplineDomain;
            var angular = (uv.X - domain.Min.X) / domain.Width;
            var axial = (uv.Y - domain.Min.Y) / domain.Height;
            if (insideOut)
                axial = 1 - axial;
            var input = form.Evaluate(double.Lerp(form.DomainU.Start, form.DomainU.End, swap ? axial : angular),
                double.Lerp(form.DomainV.Start, form.DomainV.End, swap ? angular : axial));
            var rebuiltUv = rebuilt.ConvertStepToSpline(relativeAngle, v);
            var own = rebuiltSpline.Evaluate(rebuiltUv.X, rebuiltUv.Y);

            await Assert.That(recoveredPoint.OffsetFrom(own).Length).IsLessThanOrEqualTo(gate).Because(scenario);
            await Assert.That(recoveredPoint.OffsetFrom(input).Length).IsLessThanOrEqualTo(gate).Because(scenario);
            await Assert.That(recoveredPoint.OffsetFrom(originalPoint).Length).IsLessThanOrEqualTo(gate).Because(scenario);
        }
    }

    private static double PositionTolerance(Point3d point) => 10 * 1e-12 * (1 + point.MaximumMagnitude);
}
