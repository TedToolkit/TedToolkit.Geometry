namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedSurfaceExtensionTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("natural-high", .75)]
    [Arguments("natural-low", .75)]
    [Arguments("natural-circle", .45)]
    [Arguments("ruled-plane-row", 3d)]
    [Arguments("ruled-circle", 50d)]
    [Arguments("ruled-different-ratios", .1)]
    [Arguments("partial-midpoint", .35)]
    [Arguments("natural-v-low", .4)]
    [Arguments("tangent-high", .8)]
    [Arguments("curvature-low", .7)]
    [Arguments("tangent-circle", .45)]
    [Arguments("tangent-multiple-mirrors", 8d)]
    [Arguments("curvature-across-knot", 3d)]
    public async Task Should_match_solidcore_and_keep_the_source_control_net(string name, double distance)
    {
        var expected = (await Native())[name];
        var (source, side, mode, measurement) = CreateCase(name);
        var result = source.ExtendBoundaryByCertifiedDistance(distance, side, mode, measurement);
        await Assert.That((int)result.Status).IsEqualTo((int)expected[0]);
        var surface = result.Surface!;
        var length = result.Length!.Value;
        var error = result.MaximumConstructionError!.Value;
        var allowance = Math.Max(1e-9 * distance, length.Truncation + length.Rounding);
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsGreaterThanOrEqualTo(distance - allowance);
        await Assert.That(length.Upper).IsLessThanOrEqualTo(distance + allowance);
        await Assert.That(length.Truncation).IsLessThanOrEqualTo(1e-9 * distance);
        await Assert.That(length.Rounding).IsLessThanOrEqualTo(1e-6 * distance);
        await Assert.That(error).IsLessThanOrEqualTo(1e-6 * distance);
        await Assert.That(length.Lower).IsLessThanOrEqualTo(expected[3] + 2e-9 * distance);
        await Assert.That(length.Upper).IsGreaterThanOrEqualTo(expected[2] - 2e-9 * distance);

        var alongU = side != SurfaceBoundarySides.MinimumV;
        var atStart = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var joint = atStart ? 0d : 1;
        var outer = alongU ? (atStart ? surface.DomainU.Start : surface.DomainU.End) : surface.DomainV.Start;
        await Assert.That(outer).IsEqualTo(expected[1]).Within(4e-9 * (1 + Math.Abs(expected[1])));
        var across = measurement is { } at ? at.Midpoint.Y : .5;
        var fractions = new[] { 0d, .3, .7, 1 };
        for (var i = 0; i < fractions.Length; i++)
        {
            var station = double.Lerp(joint, outer, fractions[i]);
            var point = alongU ? surface.Evaluate(station, across) : surface.Evaluate(across, station);
            var atRow = 5 + 3 * i;
            await Assert.That(point.OffsetFrom(new(expected[atRow], expected[atRow + 1], expected[atRow + 2])).Length)
                .IsLessThan(5e-9 * (1 + distance));
            if (name is "natural-high" or "natural-low" or "curvature-low")
                await Assert.That(Math.Abs(point.Y - point.X * point.X)).IsLessThan(2e-13 + error * 3);
        }

        var degree = alongU ? source.DegreeU : source.DegreeV;
        var knots = alongU ? surface.KnotsU.ToArray() : surface.KnotsV.ToArray();
        await Assert.That(knots.Count(knot => knot == joint)).IsEqualTo(degree);
        for (var u = 0; u < source.ControlPointCountU; u++)
        for (var v = 0; v < source.ControlPointCountV; v++)
        {
            var oldIndex = u * source.ControlPointCountV + v;
            var mappedU = atStart && alongU ? u + degree : u;
            var mappedV = atStart && !alongU ? v + degree : v;
            var newIndex = mappedU * surface.ControlPointCountV + mappedV;
            await Assert.That(surface.ControlPoints[newIndex]).IsEqualTo(source.ControlPoints[oldIndex]);
            if (!source.Weights.IsEmpty)
                await Assert.That(surface.Weights[newIndex]).IsEqualTo(source.Weights[oldIndex]);
        }
        if (mode != CertifiedSurfaceContinuation.Natural && alongU)
            foreach (var v in new[] { 0d, .37, 1 })
            {
                var left = surface.EvaluateWithDerivatives(joint, v, SplineKnotSide.Left, SplineKnotSide.Right);
                var right = surface.EvaluateWithDerivatives(joint, v, SplineKnotSide.Right, SplineKnotSide.Right);
                await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsLessThan(1e-11);
                if (mode == CertifiedSurfaceContinuation.Ruled)
                {
                    var endpoint = surface.Evaluate(outer, v);
                    var offset = surface.Evaluate(double.Lerp(joint, outer, .36), v).OffsetFrom(left.Point);
                    await Assert.That(offset.Cross(endpoint.OffsetFrom(left.Point)).Length).IsLessThan(1e-11);
                }
                if (mode == CertifiedSurfaceContinuation.Curvature)
                {
                    var minus = surface.EvaluateWithDerivatives(joint - 1e-6, v).DerivativeU;
                    var plus = surface.EvaluateWithDerivatives(joint + 1e-6, v).DerivativeU;
                    var before = left.DerivativeU.Subtract(minus).Scale(1e6);
                    var after = plus.Subtract(right.DerivativeU).Scale(1e6);
                    await Assert.That(before.Subtract(after).Length).IsLessThan(1e-6);
                }
            }

        if (name is "tangent-multiple-mirrors" or "curvature-across-knot")
            await Assert.That(knots.Where(knot => joint < knot && knot < outer).Distinct().Count()).IsGreaterThan(0);
    }

    [Test]
    public async Task Should_leave_source_below_knot_resolution_and_reject_an_interior_measurement_side()
    {
        var native = await Native();
        var source = Parabola();
        var result = source.ExtendBoundaryByCertifiedDistance(1e-12, SurfaceBoundarySides.MaximumU);
        await Assert.That(native["below-resolution"][0]).IsEqualTo(0);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
        await Assert.That(ReferenceEquals(result.Surface, source)).IsTrue();
        await Assert.That(() => source.ExtendBoundaryByCertifiedDistance(.75, SurfaceBoundarySides.MaximumU,
                measurementDomain: new(0, 0, .5, 1))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("ruled-product-high", 1000d)]
    [Arguments("ruled-product-piecewise-low", 300d)]
    public async Task Should_switch_to_the_product_form_and_certify_the_reexpressed_source(string name, double distance)
    {
        var expected = (await Native())[name];
        var highU = name == "ruled-product-high";
        var source = highU ? CreateCase("ruled-different-ratios").Surface : PiecewiseRuledSource();
        var side = highU ? SurfaceBoundarySides.MaximumU : SurfaceBoundarySides.MinimumV;
        var result = source.ExtendBoundaryByCertifiedDistance(distance, side, CertifiedSurfaceContinuation.Ruled);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.MaximumSourceError).IsGreaterThan(0);
        await Assert.That(result.MaximumSourceError).IsLessThan(1e-12);
        await Assert.That(expected[17]).IsGreaterThan(0);
        var surface = result.Surface!;
        await Assert.That(highU ? surface.DegreeV : surface.DegreeU).IsEqualTo(2);
        var length = result.Length!.Value;
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsLessThanOrEqualTo(expected[3] + 1e-9 * distance);
        await Assert.That(length.Upper).IsGreaterThanOrEqualTo(expected[2] - 1e-9 * distance);
        var end = highU ? surface.DomainU.End : surface.DomainV.Start;
        await Assert.That(end).IsEqualTo(expected[1]).Within(1e-8 * (1 + Math.Abs(end)));
        var joint = highU ? 1d : 0d;
        var fractions = new[] { 0d, .3, .7, 1 };
        for (var i = 0; i < fractions.Length; i++)
        {
            var t = double.Lerp(joint, end, fractions[i]);
            var point = highU ? surface.Evaluate(t, .5) : surface.Evaluate(.5, t);
            var row = 5 + 3 * i;
            await Assert.That(point.OffsetFrom(new(expected[row], expected[row + 1], expected[row + 2])).Length)
                .IsLessThan(1e-8 * distance);
        }
        foreach (var across in new[] { 0d, .3, .4, .5, .9, 1 })
        {
            foreach (var t in new[] { 0d, .25, .7, 1 })
            {
                var u = highU ? t : across;
                var v = highU ? across : t;
                await Assert.That(surface.Evaluate(u, v).OffsetFrom(source.Evaluate(u, v)).Length)
                    .IsLessThanOrEqualTo(result.MaximumSourceError + 4e-15);
            }
            var left = highU ? surface.EvaluateWithDerivatives(joint, across, SplineKnotSide.Left, SplineKnotSide.Right)
                : surface.EvaluateWithDerivatives(across, joint, SplineKnotSide.Right, SplineKnotSide.Left);
            var right = highU ? surface.EvaluateWithDerivatives(joint, across, SplineKnotSide.Right, SplineKnotSide.Right)
                : surface.EvaluateWithDerivatives(across, joint, SplineKnotSide.Right, SplineKnotSide.Right);
            var difference = highU ? left.DerivativeU.Subtract(right.DerivativeU) : left.DerivativeV.Subtract(right.DerivativeV);
            await Assert.That(difference.Length).IsLessThan(1e-11);
            var middle = double.Lerp(joint, end, .37);
            var tip = highU ? surface.Evaluate(end, across) : surface.Evaluate(across, end);
            var between = highU ? surface.Evaluate(middle, across) : surface.Evaluate(across, middle);
            await Assert.That(between.OffsetFrom(left.Point.Along(tip.OffsetFrom(left.Point), .37)).Length)
                .IsLessThan(1e-10);
        }
        if (!highU)
            await Assert.That(surface.KnotsU.ToArray().Count(knot => knot == .4)).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_nonpositive_controls_and_return_a_distance_that_can_be_retried()
    {
        var observations = await Native();
        var native = observations["weight-refusal"];
        var surface = Extrude([new(0, 0, 1), new(1, 1, 3.4), new(2, 1, 1.8), new(3, 0, 1)], rational: true);
        const double requested = 1e6;
        const SurfaceBoundarySides side = SurfaceBoundarySides.MaximumU;
        var result = surface.ExtendBoundaryByCertifiedDistance(requested, side);
        await Assert.That(native[0]).IsEqualTo(2);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.NonpositiveWeight);
        await Assert.That(result.Surface).IsNull();
        var workable = result.WorkableDistance!.Value;
        await Assert.That(workable).IsGreaterThan(0);
        await Assert.That(workable).IsLessThan(requested);
        var retried = surface.ExtendBoundaryByCertifiedDistance(workable, side);
        await Assert.That(retried.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(retried.Surface!.Weights.ToArray().All(weight => weight > 0)).IsTrue();

        var expected = observations["weight-retry"];
        await Assert.That(expected[0]).IsEqualTo(1);
        var shared = surface.ExtendBoundaryByCertifiedDistance(native[1], side);
        await Assert.That(shared.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var end = shared.Surface!.KnotsU[^1];
        var length = shared.Length!.Value;
        // Both endpoints are on the same analytic continuation. Their arc length
        // difference bounds their separation, with each stored net's construction error.
        var enclosedSeparation = Math.Max(length.Upper - expected[5], expected[6] - length.Lower);
        var separation = enclosedSeparation + expected[7] + shared.MaximumConstructionError!.Value;
        await Assert.That(shared.Surface.Evaluate(end, .5).OffsetFrom(new(expected[2], expected[3], expected[4])).Length)
            .IsLessThanOrEqualTo(separation + 1e-12);
    }

    private static (BSplineSurface Surface, SurfaceBoundarySides Side, CertifiedSurfaceContinuation Mode, Bounds2d? Measurement)
        CreateCase(string name)
    {
        const SurfaceBoundarySides high = SurfaceBoundarySides.MaximumU;
        const SurfaceBoundarySides low = SurfaceBoundarySides.MinimumU;
        const CertifiedSurfaceContinuation natural = CertifiedSurfaceContinuation.Natural;
        const CertifiedSurfaceContinuation ruled = CertifiedSurfaceContinuation.Ruled;
        const CertifiedSurfaceContinuation tangent = CertifiedSurfaceContinuation.Tangent;
        const CertifiedSurfaceContinuation curvature = CertifiedSurfaceContinuation.Curvature;
        return name switch
        {
            "natural-high" => (Parabola(), high, natural, null),
            "natural-low" => (Parabola(), low, natural, null),
            "natural-circle" => (Circle(), high, natural, null),
            "ruled-plane-row" => (Parabola(), high, ruled, null),
            "ruled-circle" => (Circle(), low, ruled, null),
            "ruled-different-ratios" => (new(2, 1, [default, new(0, 0, 1), new(.5, 0, 0), new(.5, 0, 1),
                new(1, 1, 0), new(1, 1, 1)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, 1, 2, 1, 1]), high, ruled, null),
            "partial-midpoint" => (Varying(), high, natural, new(0, .2, 1, .4)),
            "natural-v-low" => (Varying(), SurfaceBoundarySides.MinimumV, natural, Unit),
            "tangent-high" => (Parabola(), high, tangent, null),
            "curvature-low" => (Parabola(), low, curvature, null),
            "tangent-circle" => (Circle(), high, tangent, null),
            "tangent-multiple-mirrors" => (Extrude([default, new(1, 0, 1)], false), high, tangent, null),
            "curvature-across-knot" => (new(2, 1, [default, new(0, 0, 1), new(.3, .1, 0), new(.3, .1, 1),
                new(.7, .2, 0), new(.7, .2, 1), new(1, 1, 0), new(1, 1, 1)], [0, 0, 0, .4, 1, 1, 1], [0, 0, 1, 1]),
                high, curvature, null),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static BSplineSurface Parabola() => Extrude([new(0, 0, 1), new(.5, 0, 1), new(1, 1, 1)], false);

    private static BSplineSurface Circle() => Extrude([new(2, 0, 1), new(2, 2, Math.Sqrt(.5)), new(0, 2, 1)], true);

    private static BSplineSurface Varying() => new(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(2, 1, 0)],
        [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface PiecewiseRuledSource() => new(1, 2,
        [new(1, 1, 0), new(.5, 0, 0), default,
            new(1, 1, .4), new(.5, 0, .4), new(0, 0, .4),
            new(1, 1, 1), new(.5, 0, 1), new(0, 0, 1)],
        [0, 0, .4, 1, 1], [0, 0, 0, 1, 1, 1], [1, 1, 1, 1, 2, 1, 1, 1.5, 1]);

    private static BSplineSurface Extrude(ReadOnlySpan<Point3d> profile, bool rational)
    {
        var controls = new Point3d[2 * profile.Length];
        var weights = rational ? new double[controls.Length] : [];
        var knots = new double[2 * profile.Length];
        knots.AsSpan(profile.Length).Fill(1);
        for (var i = 0; i < profile.Length; i++)
        {
            var (x, y, w) = profile[i];
            controls[2 * i] = new(x, y, 0);
            controls[2 * i + 1] = new(x, y, 1);
            if (rational)
                weights[2 * i] = weights[2 * i + 1] = w;
        }
        return new(profile.Length - 1, 1, controls, knots, [0, 0, 1, 1], weights);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("certified_surface_extension", "TEDTOOLKIT_CERTIFIED_SURFACE_EXTENSION_REFERENCE");
}
