namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class AnalyticExtensionTests
{
    private const OffsetBasisExtensionMode Analytic = OffsetBasisExtensionMode.ContinueAnalytically;

    [Test]
    [Arguments("cylinder")]
    [Arguments("short-cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("profile-circle")]
    [Arguments("swapped-profile-circle")]
    public async Task Should_extend_the_original_spline_chart_like_solidcore(string kind)
    {
        var native = await ReadNative();
        var (basis, distance, keys) = Case(kind);
        var swapped = kind == "swapped-profile-circle";
        var original = basis.CreateSplineOffset(swapped ? -distance : distance, swapped);
        var offset = original;
        var domain = basis.SplineDomain;
        foreach (var key in keys)
        {
            var row = native[key];
            var parameter = new Point2d(domain.U.Evaluate(row[0]), domain.V.Evaluate(row[1]));
            var uv = swapped ? new Point2d(parameter.Y, parameter.X) : parameter;
            offset = offset.PrepareBasisExtension(new(uv), Analytic, SurfaceBoundarySides.None);
            var point = offset.Evaluate(uv.X, uv.Y);
            await Assert.That(point.X).IsEqualTo(row[2]).Within(2e-9);
            await Assert.That(point.Y).IsEqualTo(row[3]).Within(2e-9);
            await Assert.That(point.Z).IsEqualTo(row[4]).Within(2e-9);
            await Assert.That(offset.ExtendedBasis is not null).IsEqualTo(row[5] != 0);
            var active = offset.ExtendedBasis ?? (BSplineSurface)offset.Basis;
            var (u, v) = swapped ? (active.DomainV, active.DomainU) : (active.DomainU, active.DomainV);
            await Assert.That((u.Start - domain.U.Min) / domain.U.Length).IsEqualTo(row[6]).Within(2e-12);
            await Assert.That((u.End - domain.U.Min) / domain.U.Length).IsEqualTo(row[7]).Within(2e-12);
            await Assert.That((v.Start - domain.V.Min) / domain.V.Length).IsEqualTo(row[8]).Within(2e-12);
            await Assert.That((v.End - domain.V.Min) / domain.V.Length).IsEqualTo(row[9]).Within(2e-12);
            await Assert.That(ReferenceEquals(offset.Basis, original.Basis)).IsTrue();
        }
        var anchor = domain.Midpoint;
        var (s, t) = swapped ? (anchor.Y, anchor.X) : (anchor.X, anchor.Y);
        await Assert.That(offset.EvaluateWithDerivatives(s, t)).IsEqualTo(original.EvaluateWithDerivatives(s, t));
    }

    [Test]
    public async Task Should_certify_a_circular_lift_through_the_source_boundary_and_after_three_wraps()
    {
        var basis = Cylinder(294);
        var original = basis.CreateSplineOffset(4);
        var domain = basis.SplineDomain.U;
        const double height = 4.3;
        var range = new ParameterInterval(domain.Evaluate(.985), domain.Evaluate(1.055));
        var prepared = original.PrepareBasisExtension(new Bounds2d(new Point2d(range.Max, height)), Analytic);
        var extended = prepared.ExtendedBasis!;
        var iso = extended.CreateIsoCurveAtV(height, range);
        var controls = iso.ControlPoints.ToArray().Select(p => new Point3d(p.X * 1.8, p.Y * 1.8, p.Z)).ToArray();
        var exact = new BSplineCurve(iso.Degree, controls, iso.Knots, iso.Weights);
        var uv = new Line2d(new(0, height), new(1, 0));
        await Assert.That(prepared.TryCertifyLift(uv, exact, range, 1e-7, out var error)).IsTrue();
        await Assert.That(error).IsLessThanOrEqualTo(1e-7);
        var shift = 3 * (extended.DomainU.End - extended.DomainU.Start);
        var movedRange = new ParameterInterval(range.Min + shift, range.Max + shift);
        var shiftedCurve = new BSplineCurve(exact.Degree, controls, exact.Knots.ToArray().Select(k => k + shift).ToArray(), exact.Weights);
        await Assert.That(prepared.TryCertifyLift(uv, shiftedCurve, movedRange, 1e-7, out _)).IsTrue();
        await Assert.That(original.TryCertifyLift(uv, exact, range, 1e-7, out _)).IsFalse();
    }

    [Test]
    public async Task Should_reject_analytic_continuation_of_a_non_circular_spline_profile()
    {
        var profile = new BSplineCurve(2, [new(4, 0, 0), new(4, 0, 1), new(5, 0, 2)], [0, 0, 0, 1, 1, 1]);
        var basis = new SurfaceOfRevolution3d(Frame3d.Identity, profile).WithStepDomain(new(0, 0, 100, 1));
        var offset = basis.CreateSplineOffset(.2);
        var exterior = new Bounds2d(new Point2d(1.2, .3));
        Action unsupported = () => offset.PrepareBasisExtension(exterior, Analytic);
        await Assert.That(unsupported).Throws<NotSupportedException>();
        await Assert.That(offset.PrepareBasisExtension(exterior).ExtendedBasis is not null).IsTrue();
    }

    private static (SurfaceOfRevolution3d Basis, double Distance, string[] Keys) Case(string kind) => kind switch
    {
        "cylinder" => (Cylinder(294), 4, ["cylinder-before", "cylinder-close", "cylinder-wrap", "cylinder-after"]),
        "short-cylinder" => (Cylinder(60), 4, ["cylinder-small-open", "cylinder-small-closed"]),
        "cone" => (SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, 5, 7.5, 10).WithStepDomain(new(0, 0, 153, 10)),
            .9, ["cone-low", "cone-corner"]),
        "sphere" => (SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 5).WithStepDomain(new(0, -30, 120, 40)),
            2, ["sphere-v", "sphere-corner"]),
        "torus" => (SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 10, 3).WithStepDomain(new(0, -60, 200, 60)),
            1, ["torus-v", "torus-corner"]),
        "profile-circle" or "swapped-profile-circle" => (RevolvedCircle(), .5, ["profile-circle-v", "profile-circle-corner"]),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };

    private static SurfaceOfRevolution3d Cylinder(double angle) =>
        SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 10).WithStepDomain(new(0, 0, angle, 10));

    private static SurfaceOfRevolution3d RevolvedCircle()
    {
        var h = Math.Sqrt(.5);
        var profile = new BSplineCurve(2, [new(10, 0, -2), new(12, 0, -2), new(12, 0, 0), new(12, 0, 2), new(10, 0, 2)],
            [0, 0, 0, .5, .5, 1, 1, 1], [1, h, 1, h, 1]);
        return new SurfaceOfRevolution3d(Frame3d.Identity, profile).WithStepDomain(new(0, 0, 90, 1));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("analytic_offset_extension", "TEDTOOLKIT_ANALYTIC_OFFSET_EXTENSION_REFERENCE");
}
