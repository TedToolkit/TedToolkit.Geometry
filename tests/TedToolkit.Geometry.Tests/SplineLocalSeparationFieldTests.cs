namespace TedToolkit.Geometry.Tests;

internal sealed class SplineLocalSeparationFieldTests
{
    [Test]
    [Arguments("affine")]
    [Arguments("rational-source")]
    [Arguments("rational-target")]
    [Arguments("rational-both")]
    [Arguments("continued")]
    [Arguments("parallel")]
    [Arguments("wide")]
    public async Task Should_match_the_pinned_certificate_and_enclose_the_measured_errors(string suffix)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[$"local-field-{suffix}"];
        var pair = suffix switch { "continued" => "affine", "wide" => "rational-both", _ => suffix };
        var (first, second, direction, seed, distance, order) = SplineSeparationSeriesTests.Prepare($"series-{pair}");
        var domain = first.ActiveSurfaceBounds;
        var local = suffix switch
        {
            "continued" => new Bounds2d(-.21, .31, -.13, .41),
            "wide" => new Bounds2d(-.25, -.22, 1.27, 1.2),
            _ => new Bounds2d(.47, .45, .55, .53),
        };
        var window = new Bounds2d(domain.U.Evaluate(local.Min.X), domain.V.Evaluate(local.Min.Y),
            domain.U.Evaluate(local.Max.X), domain.V.Evaluate(local.Max.Y));
        var success = SurfaceIntersections.TryCertifySplineSeparationField(first, second, window, direction, seed, distance, order, out var field);
        await Assert.That(success).IsEqualTo(expected[0] == 1);
        if (!success)
        {
            await Assert.That(field).IsNull();
            if (suffix == "wide")
                await Assert.That(SurfaceIntersections.TryBuildSplineSeparationSeries(
                    first, second, window, direction, seed, distance, order, out _)).IsTrue();
            return;
        }

        var certificate = field!;
        var p = certificate.Series.Distance;
        await Assert.That(p.DegreeU).IsEqualTo((int)expected[1]);
        await Assert.That(p.DegreeV).IsEqualTo((int)expected[1]);
        var controls = p.Coefficients.ToArray();
        await Assert.That(controls.Length).IsEqualTo(expected.Length - 5);
        for (var i = 0; i < controls.Length; i++)
            await Assert.That(controls[i]).IsEqualTo(expected[i + 5]).Within(2e-12);
        foreach (var (band, reference) in new[] { (certificate.DistanceError, expected[2]),
            (certificate.GradientError, expected[3]), (certificate.HessianError, expected[4]) })
        {
            await Assert.That(band).IsGreaterThan(0);
            await Assert.That(band).IsLessThanOrEqualTo(4 * reference);
        }
        if (!direction.TryNormalizeDirection(out var unit))
            throw new InvalidOperationException("The test direction could not be normalized.");

        var pu = p.Differentiate(SurfaceParameterAxis.U);
        var pv = p.Differentiate(SurfaceParameterAxis.V);
        var puu = pu.Differentiate(SurfaceParameterAxis.U);
        var puv = pu.Differentiate(SurfaceParameterAxis.V);
        var pvv = pv.Differentiate(SurfaceParameterAxis.V);
        var width = window.Width / domain.Width;
        var height = window.Height / domain.Height;
        var target = new SplineIntersectionBezierPiece(second, false, false);
        for (var i = 0; i <= 4; i++)
        for (var j = 0; j <= 4; j++)
        {
            var (s, t) = (i / 4d, j / 4d);
            var from = new Point2d(window.U.Evaluate(s), window.V.Evaluate(t));
            var point = first.EvaluateContinuedEndSpans(from.X, from.Y, 0, [], SplineKnotSide.Right, SplineKnotSide.Right);
            await Assert.That(target.TryIntersectLineFromSeed(new(point, unit), out var ray, seed, distance)).IsTrue();
            var exact = ReadDerivatives(first, second, from, ray.Parameters, unit);
            await CheckError(ray.LineParameter, p.Evaluate(s, t), certificate.DistanceError);
            await CheckError(exact.S, pu.Evaluate(s, t) / width, certificate.GradientError);
            await CheckError(exact.T, pv.Evaluate(s, t) / height, certificate.GradientError);
            await CheckError(exact.SS, puu.Evaluate(s, t) / (width * width), certificate.HessianError);
            await CheckError(exact.ST, puv.Evaluate(s, t) / (width * height), certificate.HessianError);
            await CheckError(exact.TT, pvv.Evaluate(s, t) / (height * height), certificate.HessianError);
        }
    }

    [Test]
    public async Task Should_keep_the_certificate_under_independent_projective_weight_scaling()
    {
        var (first, second, direction, seed, distance, order) = SplineSeparationSeriesTests.Prepare("series-rational-both");
        var bounds = first.ActiveSurfaceBounds;
        var window = new Bounds2d(bounds.U.Evaluate(.47), bounds.V.Evaluate(.45), bounds.U.Evaluate(.55), bounds.V.Evaluate(.53));
        var scaledFirst = RescaleWeights(first, 1e-140);
        var scaledSecond = RescaleWeights(second, 1e150);
        await Assert.That(SurfaceIntersections.TryCertifySplineSeparationField(first, second, window, direction,
            seed, distance, order, out var baseline)).IsTrue();
        await Assert.That(SurfaceIntersections.TryCertifySplineSeparationField(scaledFirst, scaledSecond, window, direction,
            seed, distance, order, out var scaled)).IsTrue();
        await Assert.That(scaled!.DistanceError).IsLessThanOrEqualTo(baseline!.DistanceError * 1.1);
        await Assert.That(scaled.GradientError).IsLessThanOrEqualTo(baseline.GradientError * 1.1);
        await Assert.That(scaled.HessianError).IsLessThanOrEqualTo(baseline.HessianError * 1.1);
        var expected = baseline.Series.Distance.Coefficients.ToArray();
        var actual = scaled.Series.Distance.Coefficients.ToArray();
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-12);

        static BSplineSurface RescaleWeights(BSplineSurface surface, double factor) =>
            new(surface.DegreeU, surface.DegreeV, surface.ControlPoints, surface.KnotsU, surface.KnotsV,
                surface.Weights.ToArray().Select(weight => weight * factor).ToArray());
    }

    private static async Task CheckError(double actual, double expected, double band)
    {
        const double roundoff = 16 * 2.220446049250313e-16;
        await Assert.That(Math.Abs(actual - expected))
            .IsLessThanOrEqualTo(band + roundoff * Math.Max(1, Math.Abs(actual)));
    }

    private static (double S, double T, double SS, double ST, double TT) ReadDerivatives(BSplineSurface first,
        BSplineSurface second, Point2d from, Point2d to, Vector3d direction)
    {
        Span<Vector3d> a = stackalloc Vector3d[5];
        Span<Vector3d> b = stackalloc Vector3d[5];
        first.EvaluateContinuedEndSpans(from.X, from.Y, 2, a, SplineKnotSide.Right, SplineKnotSide.Right);
        second.EvaluateContinuedEndSpans(to.X, to.Y, 2, b, SplineKnotSide.Right, SplineKnotSide.Right);
        var bounds = first.ActiveSurfaceBounds;
        var u = b[2];
        var v = b[0];
        var n = direction.Scale(-1);
        var det = u.Dot(v.Cross(n));
        var ds = Solve(a[2].Scale(bounds.Width));
        var dt = Solve(a[0].Scale(bounds.Height));
        var dss = Solve(a[4].Scale(bounds.Width * bounds.Width).Subtract(Curvature(ds, ds, b)));
        var dst = Solve(a[3].Scale(bounds.Width * bounds.Height).Subtract(Curvature(ds, dt, b)));
        var dtt = Solve(a[1].Scale(bounds.Height * bounds.Height).Subtract(Curvature(dt, dt, b)));
        return (ds.Z, dt.Z, dss.Z, dst.Z, dtt.Z);

        Vector3d Solve(Vector3d rhs) => new(rhs.Dot(v.Cross(n)) / det, u.Dot(rhs.Cross(n)) / det, u.Dot(v.Cross(rhs)) / det);

        static Vector3d Curvature(Vector3d p, Vector3d q, ReadOnlySpan<Vector3d> b) =>
            b[4].Scale(p.X * q.X).Add(b[3].Scale(p.X * q.Y + p.Y * q.X)).Add(b[1].Scale(p.Y * q.Y));
    }
}
