namespace TedToolkit.Geometry.Tests;

internal sealed class ScrewSweepDefinitionTests
{
    private static readonly Point3d Origin = new(1, -2, 3);
    private static readonly Vector3d Axis = new(0, 0, 2);
    private static readonly BSplineCurve Profile = new(1, [new(3, -2, 3), new(4, -2, 3)], [0, 0, 1, 1]);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_pinned_screw_wall_definition_in_physical_radians(bool radial)
    {
        var reference = await CurvatureSampleReference.Read();
        var expected = reference[radial ? "screw-sweep-definition-radial" : "screw-sweep-definition-constant"];
        var law = radial ? new RadialSweepLaw(new(1, 0, 0),
            [(.08 * Math.Tau, .1), (.33 * Math.Tau, -.22), (.63 * Math.Tau, .35)]) : null;
        var screw = new ScrewSweepSurface3d(Profile, Origin, Axis, radial ? -2.8 : 2.8, new(0, .7 * Math.Tau), law);
        for (var i = 0; i < expected.Length; i += 11)
        {
            var u = expected[i];
            var v = expected[i + 1];
            var position = new Point3d(expected[i + 2], expected[i + 3], expected[i + 4]);
            var derivativeU = new Vector3d(expected[i + 5], expected[i + 6], expected[i + 7]);
            var derivativeV = new Vector3d(expected[i + 8], expected[i + 9], expected[i + 10]);
            var jet = screw.EvaluateWithDerivatives(u, v);
            await Assert.That(jet.Point.OffsetFrom(position).Length).IsLessThan(2e-12);
            await Assert.That(jet.DerivativeU.Subtract(derivativeU).Length).IsLessThan(2e-12);
            await Assert.That(jet.DerivativeV.Subtract(derivativeV).Length).IsLessThan(2e-12);
            await Assert.That(screw.GetPlacement(u).Transform(Profile.Evaluate(v)).OffsetFrom(position).Length).IsLessThan(2e-12);
        }
    }

    [Test]
    public async Task Should_take_sided_radial_slopes_and_hold_the_endpoint_offsets()
    {
        (double Angle, double Offset)[] stations = [(0.25, 1), (1, -0.5), (2, 0.5)];
        var law = new RadialSweepLaw(new(7, 0, 0), stations);
        stations[1] = (4, 8);
        await Assert.That(law.Direction).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(law.Evaluate(0)).IsEqualTo((1d, 0d));
        await Assert.That(law.Evaluate(1, SplineKnotSide.Left)).IsEqualTo((-0.5d, -2d));
        await Assert.That(law.Evaluate(1)).IsEqualTo((-0.5d, 1d));
        await Assert.That(law.Evaluate(3)).IsEqualTo((0.5d, 0d));
        await Assert.That(law.Evaluate(1.5)).IsEqualTo((0d, 1d));

        var screw = new ScrewSweepSurface3d(Profile, Origin, Axis, 2, new(0, 3), law);
        const double step = 1e-7;
        var left = screw.EvaluateWithDerivatives(1, .6, SplineKnotSide.Left, SplineKnotSide.Right);
        var right = screw.EvaluateWithDerivatives(1, .6);
        await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(1e-14);
        await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsEqualTo(3).Within(1e-13);
        await Assert.That(left.DerivativeU.Subtract(left.Point.OffsetFrom(screw.Evaluate(1 - step, .6)).Divide(step)).Length)
            .IsLessThan(1e-6);
        await Assert.That(right.DerivativeU.Subtract(screw.Evaluate(1 + step, .6).OffsetFrom(right.Point).Divide(step)).Length)
            .IsLessThan(1e-6);
        await Assert.That(screw.Evaluate(0, 0)).IsEqualTo(new Point3d(4, -2, 3));
    }

    [Test]
    public async Task Should_preserve_rotation_radius_and_signed_advance_for_an_oblique_axis()
    {
        var profile = new BSplineCurve(2, [new(4, -2, 3), new(3, 1, 2), new(2, -2, 8)],
            [-1, -1, -1, 3, 3, 3], [1, 2, .7]);
        var screw = new ScrewSweepSurface3d(profile, Origin, new(1, 1, 2), -3.5, new(0, 2 * Math.Tau));
        const double v = 0.3;
        var arm = profile.Evaluate(v).OffsetFrom(Origin);
        var direction = screw.AxisDirection;
        var sweptArm = screw.Evaluate(1.37 * Math.Tau, v).OffsetFrom(Origin);
        await Assert.That(sweptArm.Cross(direction).Length).IsEqualTo(arm.Cross(direction).Length).Within(1e-12);
        await Assert.That(sweptArm.Dot(direction)).IsEqualTo(arm.Dot(direction) - 1.37 * 3.5).Within(1e-12);
        await Assert.That(screw.GetPlacement(1.37 * Math.Tau).Transform(profile.Evaluate(v))
            .OffsetFrom(screw.Evaluate(1.37 * Math.Tau, v)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_rebuild_the_same_screw_spline_from_explicit_stations_and_recertify_its_deviation(bool radial)
    {
        var law = radial ? new RadialSweepLaw(new(1, 0, 0), [(.21, 0), (.63, .02), (1.11, -.015)]) : null;
        var screw = new ScrewSweepSurface3d(Profile, Origin, Axis, 1.4, new(.1, 1.6), law);
        var planned = screw.TryCreateNurbsForm(.004, out var original);
        await Assert.That(planned).IsTrue();
        var stations = original!.Stations.ToArray();
        var found = screw.TryRebuildNurbsForm(stations, out var rebuilt);
        await Assert.That(found).IsTrue();
        await Assert.That(rebuilt!.Stations.SequenceEqual(stations)).IsTrue();
        await Assert.That(rebuilt.NurbsForm.KnotsU.SequenceEqual(original.NurbsForm.KnotsU)).IsTrue();
        await Assert.That(rebuilt.NurbsForm.ControlPoints.SequenceEqual(original.NurbsForm.ControlPoints)).IsTrue();
        await Assert.That(rebuilt.NurbsForm.Weights.SequenceEqual(original.NurbsForm.Weights)).IsTrue();
        for (var i = 0; i < 17; i++)
        {
            var u = screw.DomainU.Evaluate((i + .25) / 17);
            var difference = rebuilt.Evaluate(u, .7).OffsetFrom(rebuilt.NurbsForm.Evaluate(u, .7));
            await Assert.That(difference.Length).IsLessThanOrEqualTo(rebuilt.FormDeviationBound);
        }

        await Assert.That(screw.TryRebuildNurbsForm([.1, .1, 1.6], out _)).IsFalse();
        await Assert.That(screw.TryRebuildNurbsForm([.1, 1.6], out _)).IsFalse();
        await Assert.That(screw.TryRebuildNurbsForm([0, .. stations], out _)).IsFalse();
        if (radial)
            await Assert.That(screw.TryRebuildNurbsForm(stations.Where(s => s != .63).ToArray(), out _)).IsFalse();
    }

    [Test]
    public async Task Should_use_each_pinned_source_test_half_angle()
    {
        var screw = CreateMixedSpanScrew();
        double[] stations = [0, .2, .3, .4];
        double[] halves = [.1, .05, .05];
        await Assert.That(screw.TryRebuildNurbsForm(stations, halves, out var form)).IsTrue();
        await Assert.That(form!.HalfAngles.SequenceEqual(halves)).IsTrue();
        foreach (var station in stations)
            await Assert.That(form.GetAngle(station).Angle).IsEqualTo(station).Within(1e-15);
        for (var i = 0; i < halves.Length; i++)
        {
            var width = stations[i + 1] - stations[i];
            var t = stations[i] + .3 * width;
            var x = Math.Tan(halves[i] / 2) * -.4;
            var expected = (stations[i] + stations[i + 1]) / 2 + 2 * Math.Atan(x);
            var (angle, rate) = form.GetAngle(t);
            await Assert.That(angle).IsEqualTo(expected).Within(1e-15);
            await Assert.That(rate).IsEqualTo((4 * Math.Tan(halves[i] / 2) / width) / (1 + x * x)).Within(1e-15);
            await Assert.That(form.GetParameter(angle)).IsEqualTo(t).Within(1e-15);
        }
    }

    [Test]
    public async Task Should_bound_a_remapped_screw_with_gaps_and_angle_overlap()
    {
        var screw = CreateMixedSpanScrew();
        double[] stations = [0, .2, .3, .4];
        await Assert.That(screw.TryRebuildNurbsForm(stations, [.07, .04, .07], out var form)).IsTrue();
        await Assert.That(form!.GetAngle(.2, SplineKnotSide.Left).Angle).IsEqualTo(.17).Within(1e-15);
        await Assert.That(form.GetAngle(.2).Angle).IsEqualTo(.21).Within(1e-15);
        await Assert.That(() => form.GetParameter(.2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(form.GetAngle(.4).Angle).IsEqualTo(.42).Within(1e-15);
        await Assert.That(form.GetParameter(.41)).IsGreaterThan(.3);
        await Assert.That(() => screw.Evaluate(.42, .4)).Throws<ArgumentOutOfRangeException>();
        var end = form.Evaluate(.4, .4);
        var radius = 4.4 + .42 * .25;
        await Assert.That(end.X).IsEqualTo(radius * Math.Cos(.42)).Within(1e-14);
        await Assert.That(end.Y).IsEqualTo(radius * Math.Sin(.42)).Within(1e-14);
        await Assert.That(end.Z).IsEqualTo(.4 + 1.5 * .42 / Math.Tau).Within(1e-14);

        var right = form.EvaluateWithDerivatives(.2, .4);
        var left = form.EvaluateWithDerivatives(.2, .4, SplineKnotSide.Left, SplineKnotSide.Right);
        await Assert.That(right.Point.OffsetFrom(left.Point).Length).IsGreaterThan(.1);
        var finiteDifference = form.Evaluate(.246001, .4).OffsetFrom(form.Evaluate(.245999, .4)).Scale(500_000);
        await Assert.That(form.EvaluateWithDerivatives(.246, .4).DerivativeU.Subtract(finiteDifference).Length)
            .IsLessThan(1e-8);
        var worst = 0d;
        for (var i = 0; i <= 120; i++)
        {
            var u = .4 * (i / 120d);
            worst = Math.Max(worst, form.Evaluate(u, .4).OffsetFrom(form.NurbsForm.Evaluate(u, .4)).Length);
        }
        await Assert.That(worst).IsGreaterThan(.1);
        await Assert.That(worst).IsLessThanOrEqualTo(form.FormDeviationBound);

        await Assert.That(screw.TryRebuildNurbsForm(stations, [.13, .055, .05], out var overlap)).IsTrue();
        await Assert.That(() => overlap!.GetParameter(.2)).Throws<InvalidOperationException>();
        await Assert.That(overlap!.GetAngle(0).Angle).IsEqualTo(-.03).Within(1e-15);
        await Assert.That(screw.TryRebuildNurbsForm(stations, [.1, .05], out _)).IsFalse();
        await Assert.That(screw.TryRebuildNurbsForm(stations, [.1, .05, double.NaN], out _)).IsFalse();
        await Assert.That(screw.TryRebuildNurbsForm(stations, [.1, .05, .5], out _)).IsFalse();
    }

    private static ScrewSweepSurface3d CreateMixedSpanScrew() =>
        new(new BSplineCurve(1, [new(4, 0, 0), new(5, 0, 1)], [0, 0, 1, 1]), default, new(0, 0, 1), 1.5,
            new(0, .4), new RadialSweepLaw(new(1, 0, 0), [(0, 0), (2, .5)]));

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_extract_a_coaxial_screw_wall_isocurve_between_cylinder_heights(bool positivePitch)
    {
        var profile = new BSplineCurve(1, [new(3, -2, 3.25), new(5, -2, 3.75)], [2, 2, 5, 5]);
        var definition = new ScrewSweepSurface3d(profile, Origin, Axis, positivePitch ? 2.8 : -2.8, new(0, 1.3 * Math.Tau));
        await Assert.That(definition.TryCreateNurbsForm(1e-5, out var form)).IsTrue();
        var heights = positivePitch ? new ParameterInterval(1.2, 1.8) : new ParameterInterval(-1.3, -.7);
        await Assert.That(form!.TryIntersectCoaxialCylinder(3, heights, 1e-7, out var cuts)).IsTrue();
        var cut = cuts.Single();
        await Assert.That(cut.ProfileParameter).IsEqualTo(3.5).Within(1e-12);
        await Assert.That(cut.RadialDeviationBound).IsLessThan(1e-7);
        var curve = cut.Curve;
        await Assert.That(curve.Evaluate(curve.DomainStart).Z - Origin.Z)
            .IsEqualTo(positivePitch ? heights.Min : heights.Max).Within(1e-11);
        await Assert.That(curve.Evaluate(curve.DomainEnd).Z - Origin.Z)
            .IsEqualTo(positivePitch ? heights.Max : heights.Min).Within(1e-11);
        for (var i = 0; i <= 32; i++)
        {
            var u = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 32d);
            var point = curve.Evaluate(u);
            await Assert.That(Math.Abs(double.Hypot(point.X - Origin.X, point.Y - Origin.Y) - 3))
                .IsLessThanOrEqualTo(cut.RadialDeviationBound);
            await Assert.That(point.OffsetFrom(form.NurbsForm.Evaluate(u, cut.ProfileParameter)).Length).IsLessThan(1e-12);
        }
        await Assert.That(form.TryIntersectCoaxialCylinder(3, new(20, 25), 1e-7, out var outside)).IsTrue();
        await Assert.That(outside.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_the_screw_sections_at_the_cylinder_seam_in_the_spline_chart(bool authoredAngles)
    {
        var profile = new BSplineCurve(1, [new(3, -2, 3.25), new(5, -2, 3.75)], [2, 2, 5, 5]);
        var screw = new ScrewSweepSurface3d(profile, Origin, Axis, 2.8, new(0, 1.3 * Math.Tau));
        await Assert.That(screw.TryCreateNurbsForm(1e-5, out var form)).IsTrue();
        if (authoredAngles)
        {
            var stations = form!.Stations.ToArray();
            var angles = stations.Zip(stations.Skip(1), (a, b) => (b - a) * .45).ToArray();
            await Assert.That(screw.TryRebuildNurbsForm(stations, angles, out form)).IsTrue();
        }
        var (sin, cos) = Math.SinCos(.7);
        var ray = new Vector3d(cos, sin, 0);
        var y = new Vector3d(0, 0, authoredAngles ? -1 : 1).Cross(ray);
        await Assert.That(Frame3d.TryCreate(Origin.Along(new Vector3d(0, 0, 1), .6), ray, y, out var frame)).IsTrue();
        var cylinder = new CylinderSurface3d(frame, 3);
        var heights = authoredAngles ? new ParameterInterval(-6, 1) : new ParameterInterval(-1, 6);
        await Assert.That(form!.TryIntersectCylinder(cylinder, heights, 1e-7, out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(3);
        for (var i = 1; i < pieces.Length; i++)
        {
            var preceding = pieces[i - 1].Curve;
            var next = pieces[i].Curve;
            var joint = preceding.Evaluate(preceding.DomainEnd);
            await Assert.That(preceding.DomainEnd).IsEqualTo(next.DomainStart);
            await Assert.That(joint.OffsetFrom(next.Evaluate(next.DomainStart)).Length).IsLessThan(1e-12);
            var local = frame.ToLocal(joint);
            await Assert.That(local.X).IsEqualTo(3).Within(1e-12);
            await Assert.That(local.Y).IsEqualTo(0).Within(1e-12);
        }
        await Assert.That(Frame3d.TryCreate(frame.Origin.Along(ray, .01), ray, y, out var offAxis)).IsTrue();
        await Assert.That(form.TryIntersectCylinder(new CylinderSurface3d(offAxis, 3), heights, 1e-7, out var rejected)).IsFalse();
        await Assert.That(rejected.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_read_exact_cylinder_sections_in_a_placed_swapped_and_reversed_wall_chart()
    {
        var profile = new BSplineCurve(1, [new(3, -2, 3.25), new(5, -2, 3.75)], [2, 2, 5, 5]);
        var screw = new ScrewSweepSurface3d(profile, Origin, Axis, 2.8, new(0, 1.3 * Math.Tau));
        await Assert.That(screw.TryCreateNurbsForm(1e-5, out var form)).IsTrue();
        var retained = new BrepSweepSurface3d(form!);
        var domain = new Bounds2d(-2, -4, 3, 6);
        var edited = retained.Extract(new(1, 2.75, 7.4, 4.25)).SwapUV().ReverseU().ReverseV().Reparameterize(domain);
        var transform = new Transform3d(new(15, -5, 4), new(0, 2, 0), new(-2, 0, 0), new(0, 0, 2));
        var placed = edited.Follow(edited.NurbsForm.Transform(transform), transform, reversesOrientation: false);
        await Assert.That(placed).IsNotNull();
        var (sin, cos) = Math.SinCos(.7);
        var x = transform.Transform(new Vector3d(cos, sin, 0));
        var y = transform.Transform(new Vector3d(-sin, cos, 0));
        await Assert.That(Frame3d.TryCreate(transform.Transform(Origin), x, y, out var frame)).IsTrue();
        var cylinder = new CylinderSurface3d(frame, 6);
        await Assert.That(placed!.TryIntersectScrewCylinder(cylinder, new(-1, 9), 1e-6, out var sections)).IsTrue();
        await Assert.That(sections.Length).IsEqualTo(2);
        foreach (var section in sections)
        {
            var curve = section.Curve;
            var trim = section.FaceParameters;
            await Assert.That(trim.ControlPoints[0].X).IsEqualTo(trim.ControlPoints[^1].X);
            for (var i = 0; i <= 12; i++)
            {
                var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 12d);
                var uv = trim.Evaluate(t);
                var point = curve.Evaluate(t);
                await Assert.That(domain.Contains(uv)).IsTrue();
                await Assert.That(placed.NurbsForm.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-11);
                var local = frame.ToLocal(point);
                await Assert.That(Math.Abs(double.Hypot(local.X, local.Y) - cylinder.Radius))
                    .IsLessThanOrEqualTo(section.RadialDeviationBound);
            }
        }

        var small = retained.Extract(new(0, 2, .5, 2.5));
        await Assert.That(Frame3d.TryCreate(Origin, new(1, 0, 0), new(0, 1, 0), out var axisFrame)).IsTrue();
        await Assert.That(small.TryIntersectScrewCylinder(new CylinderSurface3d(axisFrame, 3), new(-1, 9), 1e-6, out var absent)).IsTrue();
        await Assert.That(absent.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_two_crossings_from_tangent_and_vertex_contacts_on_a_screw_wall()
    {
        var profile = new BSplineCurve(1, [new(-2, 1, 0), new(2, 1, 0)], [0, 0, 1, 1]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), 4, new(0, Math.Tau));
        await Assert.That(definition.TryCreateNurbsForm(1e-4, out var form)).IsTrue();
        await Assert.That(form!.TryIntersectCoaxialCylinder(Math.Sqrt(2), new(0, 4), 1e-7, out var crossings)).IsTrue();
        await Assert.That(crossings.Length).IsEqualTo(2);
        await Assert.That(crossings[0].ProfileParameter).IsEqualTo(.25).Within(1e-12);
        await Assert.That(crossings[1].ProfileParameter).IsEqualTo(.75).Within(1e-12);
        await Assert.That(form.TryIntersectCoaxialCylinder(.5, new(0, 4), 1e-7, out var misses)).IsTrue();
        await Assert.That(misses.IsEmpty).IsTrue();
        await Assert.That(form.TryIntersectCoaxialCylinder(1, new(0, 4), 1e-7, out _)).IsFalse();
        await Assert.That(form.TryIntersectCoaxialCylinder(Math.Sqrt(5), new(0, 4), 1e-7, out _)).IsFalse();
        var shortDefinition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), 4, new(0, .75));
        await Assert.That(shortDefinition.TryCreateNurbsForm(1e-4, out var shortForm)).IsTrue();
        await Assert.That(shortForm!.TryIntersectCoaxialCylinder(Math.Sqrt(2), new(0, 4), 1e-7, out _)).IsFalse();
    }

    [Test]
    public async Task Should_reject_invalid_motion_and_radial_stations()
    {
        await Assert.That(() => new RadialSweepLaw(new(1, 0, 0), [(1, 0), (1, .2)])).Throws<ArgumentException>();
        await Assert.That(() => new RadialSweepLaw(default, [(1, 0)])).Throws<ArgumentException>();
        await Assert.That(() => new ScrewSweepSurface3d(Profile, Origin, Axis, 1, new(0, 2),
            new RadialSweepLaw(Axis, [(1, 0)]))).Throws<ArgumentException>();
        await Assert.That(() => new ScrewSweepSurface3d(Profile, Origin, Axis, 0, new(0, 2)))
            .Throws<ArgumentOutOfRangeException>();
    }
}
