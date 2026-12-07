namespace TedToolkit.Geometry.Tests;

internal sealed class SplinePieceBoundsTests
{
    private static readonly double[] KnotsU = [0, 0, 0, 0, .4, 1, 1, 1, 1];
    private static readonly double[] KnotsV = [0, 0, 0, .5, 1, 1, 1];

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_pinned_surface_boxes_and_enclose_every_sampled_piece(bool rational)
    {
        var reference = await CurvatureSampleReference.Read();
        var data = reference[rational ? "surface-piece-bounds-rational" : "surface-piece-bounds-polynomial"];
        var surface = MakeSurface(rational);
        for (var i = 0; i < data.Length; i += 10)
        {
            var domain = new Bounds2d(data[i], data[i + 1], data[i + 2], data[i + 3]);
            var success = surface.TryGetCertifiedPieceBounds(domain, out var bounds);
            await Assert.That(success).IsTrue();
            await Assert.That(bounds.Min.OffsetFrom(ReadPoint(data, i + 4)).Length).IsLessThan(5e-12);
            await Assert.That(bounds.Max.OffsetFrom(ReadPoint(data, i + 7)).Length).IsLessThan(5e-12);
            var containsSamples = true;
            for (var j = 0; j <= 12; j++)
            for (var k = 0; k <= 12; k++)
                containsSamples &= bounds.Contains(surface.Evaluate(domain.U.Evaluate(j / 12d), domain.V.Evaluate(k / 12d)));
            await Assert.That(containsSamples).IsTrue();
        }

        var previous = double.PositiveInfinity;
        for (var half = .25; half > 1e-6; half *= .5)
        {
            var success = surface.TryGetCertifiedPieceBounds(new(.45 - half, .55 - half, .45 + half, .55 + half), out var box);
            await Assert.That(success).IsTrue();
            await Assert.That(box.Size.Length).IsLessThan(.75 * previous);
            previous = box.Size.Length;
        }
    }

    [Test]
    public async Task Should_match_pinned_curve_splits_and_keep_the_endpoints_in_the_box()
    {
        var data = (await CurvatureSampleReference.Read())["curve-piece-bounds-rational"];
        var points = Enumerable.Range(0, 5).Select(i => new Point3d(i, 2 * (i % 2), i % 3)).ToArray();
        var curve = new BSplineCurve(3, points, KnotsU, [.5, .75, 1, .5, .75]);
        for (var i = 0; i < data.Length; i += 8)
        {
            var interval = new ParameterInterval(data[i], data[i + 1]);
            var success = curve.TryGetCertifiedPieceBounds(interval, out var bounds);
            await Assert.That(success).IsTrue();
            await Assert.That(bounds.Min.OffsetFrom(ReadPoint(data, i + 2)).Length).IsLessThan(2e-12);
            await Assert.That(bounds.Max.OffsetFrom(ReadPoint(data, i + 5)).Length).IsLessThan(2e-12);
            var containsSamples = Enumerable.Range(0, 33).All(j => bounds.Contains(curve.Evaluate(interval.Evaluate(j / 32d))));
            await Assert.That(containsSamples).IsTrue();
        }
        await Assert.That(curve.TryGetCertifiedPieceBounds(new(.2, .2), out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_the_native_refusals_and_accept_a_positive_homogeneous_net()
    {
        var data = (await CurvatureSampleReference.Read())["surface-piece-bounds-invalid"];
        var rational = MakeSurface(true);
        var unclampedKnots = (double[])KnotsU.Clone();
        unclampedKnots[0] = -.5;
        var unclamped = BSplineSurface.CreateUnclamped(3, 2, rational.ControlPoints, unclampedKnots, KnotsV, rational.Weights);
        var domain = new Bounds2d(.1, .1, .4, .4);

        var positive = Homogeneous(rational, 1);
        await Assert.That(positive.TryGetCertifiedPieceBounds(domain, out var positiveBounds)).IsTrue();
        await Assert.That(rational.TryGetCertifiedPieceBounds(domain, out var cartesianBounds)).IsTrue();
        await Assert.That(positiveBounds.Min.OffsetFrom(cartesianBounds.Min).Length).IsLessThan(2e-12);
        await Assert.That(positiveBounds.Max.OffsetFrom(cartesianBounds.Max).Length).IsLessThan(2e-12);

        bool[] observed =
        [
            rational.TryGetCertifiedPieceBounds(new(.2, .1, .2, .4), out _),
            rational.TryGetCertifiedPieceBounds(new(-.01, .1, .4, .4), out _),
            unclamped.TryGetCertifiedPieceBounds(domain, out _),
            Homogeneous(rational, 0).TryGetCertifiedPieceBounds(domain, out _),
            Homogeneous(rational, -1).TryGetCertifiedPieceBounds(domain, out _),
        ];
        for (var i = 0; i < observed.Length; i++)
            await Assert.That(observed[i]).IsEqualTo(data[i] != 0);
    }

    [Test]
    public async Task Should_handle_a_full_knot_break_without_claiming_a_one_sided_enclosure()
    {
        var surface = new HomogeneousBSplineSurface(1, 1,
            [new(new(0, 0, 0), 1), new(new(0, 1, 0), 1), new(new(1, 0, 0), 1), new(new(1, 1, 0), 1),
                new(new(1, 0, 4), 1), new(new(1, 1, 4), 1), new(new(2, 0, 4), 1), new(new(2, 1, 4), 1)],
            [0, 0, .4, .4, 1, 1], [0, 0, 1, 1]);
        await Assert.That(surface.TryGetCertifiedPieceBounds(new(.1, .1, .4, .8), out _)).IsFalse();
        await Assert.That(surface.TryGetCertifiedPieceBounds(new(.4, .1, .8, .8), out var right)).IsTrue();
        await Assert.That(right.Contains(surface.Evaluate(.4, .35))).IsTrue();
        await Assert.That(surface.TryGetCertifiedPieceBounds(new(.1, .1, .8, .8), out var across)).IsTrue();
        await Assert.That(across.Contains(surface.Evaluate(.39, .35))).IsTrue();
        await Assert.That(across.Contains(surface.Evaluate(.4, .35))).IsTrue();
    }

    [Test]
    public async Task Should_normalize_large_cartesian_controls_and_weights_before_clipping()
    {
        var surface = new BSplineSurface(1, 1,
            [new(1e200, 0, 2e200), new(1e200, 1e200, 3e200), new(2e200, 0, 4e200), new(2e200, 1e200, 5e200)],
            [0, 0, 1, 1], [0, 0, 1, 1], [4e307, 6e307, 8e307, 5e307]);
        await Assert.That(surface.TryGetCertifiedPieceBounds(new(.2, .3, .6, .7), out var box)).IsTrue();
        await Assert.That(box.Contains(surface.Evaluate(.4, .5))).IsTrue();
        await Assert.That(box.Max.Z).IsLessThan(5e200);
        await Assert.That(box.Min.Z).IsGreaterThan(2e200);
    }

    [Test]
    public async Task Should_bound_a_skew_face_plane_in_the_authored_chart()
    {
        var plane = new PlanarSurface3d(new(3, -4, 1), new(2, 0, .3), new(-1, 3, 1));
        var surface = new BrepFaceSurface3d(new BrepFace(plane, new(-2, 1, 8, 4), []));
        var cell = new Bounds2d(-1, 2, 3, 3.5);
        await Assert.That(surface.TryGetCertifiedPieceBounds(cell, out var box)).IsTrue();
        var expected = new Bounds3d(surface.Evaluate(cell.Min), surface.Evaluate(cell.Max))
            .Include(surface.Evaluate(new(cell.Min.X, cell.Max.Y))).Include(surface.Evaluate(new(cell.Max.X, cell.Min.Y)));
        await Assert.That(box.Min.OffsetFrom(expected.Min).Length).IsLessThan(2e-13);
        await Assert.That(box.Max.OffsetFrom(expected.Max).Length).IsLessThan(2e-13);
        await Assert.That(surface.TryGetCertifiedPieceBounds(new(-2.1, 2, 3, 3.5), out _)).IsFalse();
    }

    [Test]
    public async Task Should_account_for_the_form_error_when_bounding_a_retained_screw_wall()
    {
        Point3d a = new(3, -2, 3), b = new(4, -2, 3), c = new(4, -2, 3.5), d = new(3, -2, 3.5);
        var body = BrepPrimitives.CreateScrewSweep([new LineSegment3d(a, b), new LineSegment3d(b, c),
            new LineSegment3d(c, d), new LineSegment3d(d, a)], new(1, -2, 3), new(0, 0, 2), 2.8, .08, tolerance: .01);
        var face = body.Faces.ToArray().Single(f => f.ProceduralSweep is { } sweep &&
            Math.Abs(sweep.Evaluate(0, .5).Z - 3) < 1e-12);
        var id = new BrepFaceId(Array.IndexOf(body.Faces.ToArray(), face));
        var support = new BrepFaceSurface3d(face);
        var (u, v) = (.021 * Math.Tau, .6);
        var exact = support.Evaluate(new(u, v));
        var cell = new Bounds2d(u - 1e-6, v - 1e-6, u + 1e-6, v + 1e-6);
        await Assert.That(face.Surface.TryGetCertifiedPieceBounds(cell, out var netBox)).IsTrue();
        await Assert.That(netBox.Contains(exact)).IsFalse();
        await Assert.That(support.TryGetCertifiedPieceBounds(cell, out var exactBox)).IsTrue();
        await Assert.That(exactBox.Contains(exact)).IsTrue();
        const double requested = 1e-5;
        await Assert.That(face.Surface.GetDistanceLowerBound(exact, requested)).IsGreaterThanOrEqualTo(requested);
        await Assert.That(body.GetFaceDistanceLowerBound(id, exact, requested)).IsLessThanOrEqualTo(1e-14);
    }

    private static BSplineSurface MakeSurface(bool rational)
    {
        var points = new Point3d[20];
        var weights = rational ? new double[20] : [];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 4; j++)
        {
            points[i * 4 + j] = new(i, j, (i * j % 3) * .5);
            if (rational)
                weights[i * 4 + j] = i == 4 && j == 3 ? 1 : .5 + (i + 2 * j) % 4 * .25;
        }
        return new(3, 2, points, KnotsU, KnotsV, weights);
    }

    private static HomogeneousBSplineSurface Homogeneous(BSplineSurface source, double lastWeight)
    {
        var controls = new HomogeneousPoint3d[source.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(source.ControlPoints[i],
                i + 1 == controls.Length ? lastWeight : source.Weights[i]);
        return new(source.DegreeU, source.DegreeV, controls, source.KnotsU, source.KnotsV);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);
}
