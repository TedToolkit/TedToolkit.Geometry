namespace TedToolkit.Geometry.Tests;

internal sealed class ScrewSweepFormTests
{
    private static readonly Point3d Origin = new(1, -2, 3);
    private static readonly Vector3d Axis = new(0, 0, 2);
    private static readonly BSplineCurve Profile = new(1, [new(3, -2, 3), new(4, -2, 3)], [0, 0, 1, 1]);

    [Test]
    [Arguments("constant")]
    [Arguments("radial")]
    [Arguments("single")]
    public async Task Should_match_pinned_rational_walls_in_the_physical_angle_chart(string name)
    {
        var reference = await CurvatureSampleReference.Read();
        var records = reference["screw-sweep-form-" + name];
        var isSingle = name == "single";
        var tolerance = isSingle ? 0.01 : 0.0005;
        var law = name == "radial" ? ReadFixtureLaw() : null;
        var sweep = new ScrewSweepSurface3d(Profile, Origin, Axis, law is null ? 2.8 : -2.8,
            new(0, (isSingle ? 0.08 : 0.7) * Math.Tau), law);
        var form = Create(sweep, tolerance);
        await Assert.That(form.NurbsForm.DegreeU).IsEqualTo(2);
        await Assert.That(form.NurbsForm.DegreeV).IsEqualTo(Profile.Degree);
        await Assert.That(form.FormDeviationBound).IsLessThanOrEqualTo(tolerance);
        for (var i = 0; i < records.Length; i += 9)
        {
            var t = records[i];
            var angle = records[i + 1];
            var v = records[i + 2];
            var nativeRate = records[i + 3];
            var nativeBound = records[i + 4];
            var nativeNet = new Point3d(records[i + 5], records[i + 6], records[i + 7]);
            var u = form.GetParameter(angle);
            var (managedAngle, rate) = form.GetAngle(u);
            var formPoint = form.NurbsForm.Evaluate(u, v);
            await Assert.That(managedAngle).IsEqualTo(angle).Within(2e-14);
            await Assert.That(formPoint.OffsetFrom(nativeNet).Length).IsLessThanOrEqualTo(form.FormDeviationBound + nativeBound);
            if (!isSingle)
                continue;

            // The single span uses the same controls, weights, angle chart and lift as the native wall.
            await Assert.That(records[i + 8]).IsEqualTo(1);
            await Assert.That(form.Stations.Length).IsEqualTo(2);
            await Assert.That(u).IsEqualTo(t).Within(2e-14);
            await Assert.That(rate).IsEqualTo(nativeRate).Within(2e-14);
            await Assert.That(formPoint.OffsetFrom(nativeNet).Length).IsLessThan(2e-13);
            await Assert.That(form.FormDeviationBound).IsEqualTo(nativeBound).Within(2e-11);
        }
        await CheckBoundOverSpans(form);
    }

    [Test]
    public async Task Should_refine_a_rational_profile_and_keep_every_radial_slope_break()
    {
        var rational = new BSplineCurve(2, [new(2, -2, 3), new(2.5, -2, 4), new(3.4, -2, 4.7)],
            [3, 3, 3, 8, 8, 8], [0.5, 1.7, 2]);
        var law = ReadFixtureLaw();
        var sweep = new ScrewSweepSurface3d(rational, Origin, Axis, 2.8, new(0, 0.7 * Math.Tau), law);
        var loose = Create(sweep, 0.005);
        var tight = Create(sweep, 0.00005);
        await Assert.That(tight.Stations.Length).IsGreaterThan(loose.Stations.Length);
        await Assert.That(tight.FormDeviationBound).IsLessThan(loose.FormDeviationBound);
        await Assert.That(tight.FormDeviationBound).IsLessThanOrEqualTo(0.00005);
        await Assert.That(tight.NurbsForm.DomainV).IsEqualTo((3d, 8d));
        foreach (var angle in law.Angles.ToArray())
        {
            await Assert.That(tight.Stations.Contains(angle)).IsTrue();
            await Assert.That(tight.GetParameter(angle)).IsEqualTo(angle);
            var left = tight.EvaluateWithDerivatives(angle, 4.2, SplineKnotSide.Left, SplineKnotSide.Right);
            var right = tight.EvaluateWithDerivatives(angle, 4.2, SplineKnotSide.Right, SplineKnotSide.Right);
            await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(2e-13);
            await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsGreaterThan(0.1);
        }
        await CheckBoundOverSpans(tight);
    }

    [Test]
    public async Task Should_retain_the_spline_chart_partials_of_the_exact_definition()
    {
        var sweep = new ScrewSweepSurface3d(Profile, Origin, new(1, -2, 3), -2.5, new(-0.3, 0.8));
        var form = Create(sweep, 0.0004);
        var u = form.GetParameter(0.217);
        const double v = .64;
        const double step = 1e-6;
        var result = form.EvaluateWithDerivatives(u, v);
        var numericalU = form.Evaluate(u + step, v).OffsetFrom(form.Evaluate(u - step, v)).Divide(2 * step);
        var numericalV = form.Evaluate(u, v + step).OffsetFrom(form.Evaluate(u, v - step)).Divide(2 * step);
        await Assert.That(result.DerivativeU.Subtract(numericalU).Length).IsLessThan(1e-8);
        await Assert.That(result.DerivativeV.Subtract(numericalV).Length).IsLessThan(1e-8);
        await CheckBoundOverSpans(form);
    }

    [Test]
    public async Task Should_decline_an_unrepresentable_net_or_tolerance_below_the_floor()
    {
        var sweep = new ScrewSweepSurface3d(Profile, Origin, Axis, 2.8, new(0, 0.7 * Math.Tau));
        var impossible = new ScrewSweepSurface3d(Profile, Origin, Axis, 2.8, new(0, 100_000));
        await Assert.That(sweep.TryCreateNurbsForm(1e-28, out _)).IsFalse();
        await Assert.That(impossible.TryCreateNurbsForm(1, out _)).IsFalse();
        await Assert.That(() => sweep.TryCreateNurbsForm(double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
    }

    private static RadialSweepLaw ReadFixtureLaw() => new(new(1, 0, 0),
        [(.08 * Math.Tau, .1), (.33 * Math.Tau, -.22), (.63 * Math.Tau, .35)]);

    private static ScrewSweepNurbsForm3d Create(ScrewSweepSurface3d definition, double tolerance) =>
        definition.TryCreateNurbsForm(tolerance, out var form) ? form :
            throw new InvalidOperationException("The fixture should have a certified NURBS form.");

    private static async Task CheckBoundOverSpans(ScrewSweepNurbsForm3d form)
    {
        var stations = form.Stations.ToArray();
        var largest = 0d;
        var domainV = form.NurbsForm.DomainV;
        for (var span = 1; span < stations.Length; span++)
        for (var i = 0; i <= 64; i++)
        for (var j = 0; j <= 8; j++)
        {
            var u = i == 64 ? stations[span] : double.Lerp(stations[span - 1], stations[span], i / 64d);
            var v = double.Lerp(domainV.Start, domainV.End, j / 8d);
            largest = Math.Max(largest, form.Evaluate(u, v).OffsetFrom(form.NurbsForm.Evaluate(u, v)).Length);
        }
        await Assert.That(largest).IsLessThanOrEqualTo(form.FormDeviationBound);
    }
}
