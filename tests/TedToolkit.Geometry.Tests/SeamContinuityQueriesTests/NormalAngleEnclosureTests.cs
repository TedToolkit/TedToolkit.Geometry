namespace TedToolkit.Geometry.Tests;

internal sealed class NormalAngleEnclosureTests
{
    [Test]
    [Arguments("planes", 1e-3)]
    [Arguments("quadratic", 3e-3)]
    [Arguments("half-reversed-sides", 1.5e-3)]
    [Arguments("turn-together", 1e-3)]
    [Arguments("above-limit", 1e-3)]
    [Arguments("exhausted-budget", 1e-3)]
    [Arguments("triangle-apex", 2e-3)]
    public async Task Should_enclose_the_native_analytic_peak_and_match_the_proof_decision(string name, double slope)
    {
        var native = (await ReadNative())[name];
        var curve = Axis();
        var flat = Leaning(0, 0, 0);
        var (first, second) = name switch
        {
            "quadratic" => (flat, Leaning(.001, .001, .003)),
            "half-reversed-sides" => (Leaning(.001, .001, .003), flat),
            "turn-together" or "above-limit" => (Leaning(0, 0, .5), Leaning(.001, .001, .501)),
            "triangle-apex" => (Triangle(.002), flat),
            _ => (flat, Leaning(.001, .001, .001)),
        };
        var domain = new ParameterInterval(0, name == "half-reversed-sides" ? .5 : 1);
        var limit = native[0];
        var expected = Math.Atan(slope);
        var result = SeamContinuityQueries.GetNormalAngleEnclosure(curve, domain, first, second, limit);
        var station = SeamContinuityQueries.GetNormalAngleLowerBound(curve, domain, first, second);
        var within = SeamContinuityQueries.IsNormalAngleWithin(curve, domain, first, second, limit, (int)native[1]);
        await Assert.That(result.HasValue).IsEqualTo(native[2] == 1);
        await Assert.That(station.HasValue).IsEqualTo(native[5] == 1);
        await Assert.That(within).IsEqualTo(native[7] == 1);
        await Assert.That(result!.Value.LowerRadians).IsLessThanOrEqualTo(expected);
        await Assert.That(result.Value.UpperRadians).IsGreaterThanOrEqualTo(expected);
        await Assert.That(station!.Value).IsEqualTo(native[6]).Within(2e-9);
        if (native[4] <= limit)
            await Assert.That(result.Value.UpperRadians).IsLessThanOrEqualTo(limit);
        else
            await Assert.That(result.Value.LowerRadians).IsGreaterThan(limit);
    }

    [Test]
    public async Task Should_enclose_the_peak_between_two_stations()
    {
        const double center = .34567;
        const double amplitude = .004;
        var a = amplitude * (1 - center * center);
        var b = a + amplitude * center;
        var c = amplitude * (1 - (1 - center) * (1 - center));
        var limit = Math.Atan(amplitude) + 1e-7;
        var result = SeamContinuityQueries.GetNormalAngleEnclosure(Axis(), new(0, 1),
            Leaning(0, 0, 0), Leaning(a, b, c), limit);
        await Assert.That(result).IsNotNull();
        await Assert.That(result!.Value.LowerRadians).IsLessThanOrEqualTo(Math.Atan(amplitude));
        await Assert.That(result.Value.UpperRadians).IsGreaterThanOrEqualTo(Math.Atan(amplitude));
        await Assert.That(result.Value.UpperRadians).IsLessThanOrEqualTo(limit);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_the_curved_fan_of_a_collapsed_side(bool reverse)
    {
        var native = (await ReadNative())["curved-apex"];
        Point3d apex = new(1, 0, 0);
        var fan = new BSplineSurface(2, 1, [default, apex, new(0, .5, .001), apex, new(0, 1, 0), apex],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var flat = Leaning(0, 0, 0);
        var curve = reverse ? Axis().Reverse() : Axis();
        var enclosure = SeamContinuityQueries.GetNormalAngleEnclosure(curve, new(0, 1), flat, fan, native[0]);
        await Assert.That(enclosure.HasValue).IsEqualTo(native[2] == 1);
        await Assert.That(enclosure!.Value.LowerRadians).IsLessThanOrEqualTo(Math.Atan(.002));
        await Assert.That(enclosure.Value.UpperRadians).IsGreaterThanOrEqualTo(Math.Atan(.002));
        await Assert.That(enclosure.Value.UpperRadians).IsLessThanOrEqualTo(native[0]);
        var within = SeamContinuityQueries.IsNormalAngleWithin(curve, new(0, 1), flat, fan, native[0], (int)native[1]);
        await Assert.That(within).IsEqualTo(native[7] == 1);
    }

    [Test]
    [Arguments("offset-interior", .1, .0005)]
    [Arguments("offset-domain-edge", 1.001, .0003)]
    public async Task Should_bound_normals_at_displaced_feet_including_domain_edges(string name, double y, double z)
    {
        var native = (await ReadNative())[name];
        var curve = new LineSegment3d(new(0, y, z), new(1, y, z)).ToBSplineCurve();
        var flat = Leaning(0, 0, 0);
        var surface = Leaning(.001, .001, .003);
        var enclosure = SeamContinuityQueries.GetNormalAngleEnclosure(curve, new(0, 1), flat, surface, native[0]);
        await Assert.That(enclosure.HasValue).IsEqualTo(native[2] == 1);
        await Assert.That(enclosure!.Value.LowerRadians).IsEqualTo(native[3]).Within(2e-7);
        await Assert.That(enclosure.Value.UpperRadians).IsLessThanOrEqualTo(native[0]);
        var within = SeamContinuityQueries.IsNormalAngleWithin(curve, new(0, 1), flat, surface, native[0], (int)native[1]);
        await Assert.That(within).IsEqualTo(native[7] == 1);

        for (var i = 0; i <= 32; i++)
        {
            var found = surface.TryDropPoint(curve.Evaluate(i / 32d), out var foot);
            await Assert.That(found).IsTrue();
            if (y > 1)
                await Assert.That(foot.Parameters.Y).IsEqualTo(1d);
            var (_, du, dv) = surface.EvaluateWithDerivatives(foot.Parameters.X, foot.Parameters.Y);
            var normal = du.Cross(dv);
            var angle = Math.Atan2(double.Hypot(normal.X, normal.Y), Math.Abs(normal.Z));
            await Assert.That(angle).IsLessThanOrEqualTo(enclosure.Value.UpperRadians);
        }
    }

    [Test]
    [Arguments("rational-span-seam", 0d, 1d, false)]
    [Arguments("rational-clipped-seam", .25, .75, true)]
    public async Task Should_enclose_the_angle_across_a_rational_knot(string name, double minimum, double maximum, bool reverse)
    {
        var native = (await ReadNative())[name];
        double[] knots = [0, 0, 0, .5, .5, 1, 1, 1];
        Point3d[] controls = [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), new(-1, 1, 0), new(-1, 0, 0)];
        var weight = Math.Sqrt(.5);
        double[] weights = [1, weight, 1, weight, 1];
        var arc = new BSplineCurve(2, controls, knots, weights);
        var cylinder = Support(1);
        var cone = Support(1.01);
        var (first, second) = reverse ? (cone, cylinder) : (cylinder, cone);
        var interval = new ParameterInterval(minimum, maximum);
        var expected = Math.Atan(.01);
        var limit = native[0];
        var enclosure = SeamContinuityQueries.GetNormalAngleEnclosure(arc, interval, first, second, limit);
        var station = SeamContinuityQueries.GetNormalAngleLowerBound(arc, interval, first, second);
        var within = SeamContinuityQueries.IsNormalAngleWithin(arc, interval, first, second, limit, (int)native[1]);

        await Assert.That(native[2]).IsEqualTo(1d);
        await Assert.That(native[3]).IsLessThanOrEqualTo(expected + 1e-13);
        await Assert.That(native[4]).IsGreaterThanOrEqualTo(expected - 1e-13);
        await Assert.That(native[7]).IsEqualTo(1d);
        await Assert.That(enclosure.HasValue).IsTrue();
        await Assert.That(enclosure!.Value.LowerRadians).IsLessThanOrEqualTo(expected + 1e-13);
        await Assert.That(enclosure.Value.UpperRadians).IsGreaterThanOrEqualTo(expected - 1e-13);
        await Assert.That(enclosure.Value.UpperRadians).IsLessThanOrEqualTo(limit);
        await Assert.That(station!.Value).IsEqualTo(native[6]).Within(2e-7);
        await Assert.That(within).IsTrue();

        BSplineSurface Support(double topRadius) => new(2, 1,
            controls.SelectMany(point => new[] { point, new Point3d(point.X * topRadius, point.Y * topRadius, 1) })
                .ToArray(),
            knots, [0, 0, 1, 1], weights.SelectMany(value => new[] { value, value }).ToArray());
    }

    [Test]
    [Arguments("competing-lower", -.002)]
    [Arguments("competing-upper", .002)]
    [Arguments("near-lower-sheet", -.024)]
    [Arguments("near-upper-sheet", .024)]
    public async Task Should_certify_a_local_sheet_only_when_the_foot_can_be_bounded(string name, double displacement)
    {
        var native = (await ReadNative())[name];
        var curve = new LineSegment3d(new(0, .7, displacement), new(1, .7, displacement)).ToBSplineCurve();
        var plane = Leaning(.02, .02, .02);
        var fold = new BSplineSurface(1, 2,
            [new(0, 1, -.03), new(0, -1, 0), new(0, 1, .03), new(1, 1, -.03), new(1, -1, 0), new(1, 1, .03)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1]);
        // The ruled section is (s², .03s). Reflected points have identical Y and
        // the branch with the sign of the displacement is strictly closer in Z.
        var section = Math.CopySign(Math.Sqrt(.7), displacement);
        for (var i = 0; i < 5; i++)
            section -= (2 * section * (section * section - .7) + .03 * (.03 * section - displacement)) /
                (6 * section * section - 1.4 + .03 * .03);
        var expected = Math.Abs(Math.Atan(.03 / (2 * section)) - Math.Atan(.02));
        var limit = native[0];
        var enclosure = SeamContinuityQueries.GetNormalAngleEnclosure(curve, new(0, 1), plane, fold, limit);
        var station = SeamContinuityQueries.GetNormalAngleLowerBound(curve, new(0, 1), plane, fold);
        var within = SeamContinuityQueries.IsNormalAngleWithin(curve, new(0, 1), plane, fold, limit, (int)native[1]);
        var found = fold.TryDropPoint(curve.Evaluate(.5), out var foot);
        await Assert.That(found).IsTrue();
        await Assert.That(foot.Parameters.Y).IsEqualTo((section + 1) / 2).Within(1e-9);
        await Assert.That(station.HasValue).IsTrue();
        await Assert.That(enclosure.HasValue).IsTrue();
        await Assert.That(station!.Value).IsLessThanOrEqualTo(expected + 1e-12);
        await Assert.That(enclosure!.Value.LowerRadians).IsLessThanOrEqualTo(expected + 1e-12);
        await Assert.That(enclosure.Value.UpperRadians).IsGreaterThanOrEqualTo(expected - 1e-12);
        if (Math.Abs(displacement) < .01)
        {
            await Assert.That(native[2]).IsEqualTo(0d);
            await Assert.That(native[5]).IsEqualTo(0d);
            await Assert.That(native[7]).IsEqualTo(0d);
        }
        else
        {
            await Assert.That(station.Value).IsEqualTo(native[6]).Within(2e-7);
            await Assert.That(native[6]).IsEqualTo(expected).Within(2e-7);
            await Assert.That(within).IsEqualTo(native[7] == 1);
        }

        var withinLimit = displacement > 0;
        await Assert.That(within).IsEqualTo(withinLimit);
        if (withinLimit)
        {
            if (native[2] == 1)
            {
                await Assert.That(native[4]).IsGreaterThanOrEqualTo(expected - 1e-12);
                await Assert.That(native[4]).IsLessThanOrEqualTo(limit);
            }
            await Assert.That(enclosure.Value.UpperRadians).IsLessThanOrEqualTo(limit);
        }
        else
        {
            await Assert.That(enclosure.Value.LowerRadians).IsGreaterThan(limit);
        }
    }

    [Test]
    public async Task Should_match_the_edge_enclosure_and_reject_invalid_requests()
    {
        var reference = await ReadNative();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var enclosure = box.GetEdgeSeamNormalAngleEnclosure(new(0), Math.PI / 2);
        await Assert.That(enclosure).IsEqualTo(new SeamNormalAngleEnclosure(reference["box-edge"][0], reference["box-edge"][1]));
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var seam = SeamReportReference.PeriodicSelfSeam(cylinder);
        await Assert.That(() => cylinder.GetEdgeSeamNormalAngleEnclosure(seam)).Throws<ArgumentException>();
        var plane = Leaning(0, 0, 0);
        var axis = Axis();
        await Assert.That(reference["zero-interval"][0]).IsEqualTo(1d);
        await Assert.That(() => SeamContinuityQueries.GetNormalAngleEnclosure(axis, new(.5), plane, plane))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SeamContinuityQueries.IsNormalAngleWithin(axis, new(0, 1), plane, plane, .1, -1))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SeamContinuityQueries.GetNormalAngleEnclosure(axis, new(0, 1), plane, plane,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineCurve Axis() => new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();

    private static BSplineSurface Leaning(double a, double b, double c) => new(2, 1,
        [new(0, -1, -a), new(0, 1, a), new(.5, -1, -b), new(.5, 1, b), new(1, -1, -c), new(1, 1, c)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Triangle(double slope) => new(1, 1,
        [default, new(1, 0, 0), new(0, 1, slope), new(1, 0, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("seam_angle_enclosure", "TEDTOOLKIT_SEAM_ANGLE_ENCLOSURE_REFERENCE");
}
