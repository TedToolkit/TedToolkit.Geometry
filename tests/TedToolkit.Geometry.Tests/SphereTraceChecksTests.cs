namespace TedToolkit.Geometry.Tests;

internal sealed class SphereTraceChecksTests
{
    private static readonly SurfaceSplineForm Sphere = CreateSphere();

    [Test]
    [Arguments("interior")]
    [Arguments("knot-crossing")]
    [Arguments("near-pole")]
    [Arguments("falling")]
    [Arguments("seam-clamp")]
    [Arguments("pole-clamp")]
    [Arguments("pole-end")]
    [Arguments("off-image")]
    [Arguments("zero-tolerance")]
    [Arguments("zigzag")]
    [Arguments("nonmonotone-polygon")]
    public async Task Should_match_pinned_image_and_longitude_decisions(string name)
    {
        var observations = await ReadObservations();
        var expected = observations[name];
        var uv = ReadParameters(expected, 4, 4);
        var space = Bezier(ReadSpace(expected, 16, 4));
        var tolerance = expected[2];

        var image = SphereTraceChecks.CheckImage(Sphere, space, uv, tolerance);
        var longitude = SphereTraceChecks.CheckLongitude(Sphere, space, uv);

        await Assert.That((int)longitude).IsEqualTo((int)expected[1]);
        await Assert.That(image.UpperBound.HasValue).IsEqualTo(expected[0] == 0);
        if (name != "zero-tolerance")
            await Assert.That((int)image.Status).IsEqualTo((int)expected[0]);
        var measured = MeasureGap(space, uv);
        if (image.UpperBound is { } bound)
        {
            await Assert.That(bound).IsLessThanOrEqualTo(tolerance);
            await Assert.That(measured).IsLessThanOrEqualTo(bound);
            await Assert.That(measured).IsLessThanOrEqualTo(expected[3] + 1e-12);
            await Assert.That(SphereTraceChecks.CheckImage(Sphere, space, uv, .98 * measured).UpperBound.HasValue).IsFalse();
        }
        else if (name == "off-image")
            await Assert.That(measured).IsGreaterThan(tolerance);
    }

    [Test]
    [Arguments("unchanged-chain")]
    [Arguments("zigzag-chain")]
    [Arguments("turn-at-joint")]
    [Arguments("collapsed-handle")]
    [Arguments("off-refit")]
    [Arguments("bad-shape")]
    public async Task Should_match_pinned_chain_refit_without_modifying_the_input(string name)
    {
        var expected = (await ReadObservations())[name];
        var countUv = (int)expected[4];
        var countSpace = (int)expected[5];
        var uv = ReadParameters(expected, 6, countUv);
        var original = uv.ToArray();
        var space = ReadSpace(expected, 6 + 3 * countUv, countSpace);

        var fit = SphereTraceChecks.RefitLongitude(Sphere, space, uv, expected[2]);

        await Assert.That((int)fit.Status).IsEqualTo((int)expected[0]);
        await Assert.That(uv.SequenceEqual(original)).IsTrue();
        if (expected[0] != 0)
        {
            await Assert.That(fit.Parameters.IsEmpty).IsTrue();
            return;
        }
        await Assert.That(fit.RefittedSpans).IsEqualTo((int)expected[1]);
        await Assert.That(fit.UpperBound).IsLessThanOrEqualTo(expected[2]);
        var actual = fit.Parameters.ToArray();
        var native = ReadParameters(expected, 6 + 3 * (countUv + countSpace), countUv);
        for (var i = 0; i < actual.Length; i++)
        {
            await Assert.That(actual[i].X).IsEqualTo(native[i].X).Within(1e-13);
            await Assert.That(actual[i].Y).IsEqualTo(original[i].Y);
            if (i % 3 == 0)
                await Assert.That(actual[i]).IsEqualTo(original[i]);
        }
        for (var i = 0; i + 3 < actual.Length; i += 3)
        {
            var span = Bezier(space.AsSpan(i, 4));
            var segment = actual.Skip(i).Take(4).ToArray();
            await Assert.That(SphereTraceChecks.CheckLongitude(Sphere, span, segment)).IsEqualTo(SphereTraceLongitude.Monotone);
            if (!segment.SequenceEqual(original.Skip(i).Take(4)))
                await Assert.That(MeasureGap(span, segment)).IsLessThanOrEqualTo(fit.UpperBound);
        }
        if (name == "turn-at-joint")
            await Assert.That(actual[3].X < actual[0].X && actual[3].X < actual[^1].X).IsTrue();
        if (name == "zigzag-chain")
            await Assert.That(actual[3].OffsetFrom(actual[2]).Cross(actual[4].OffsetFrom(actual[3])))
                .IsEqualTo(0d).Within(1e-14);
    }

    [Test]
    public async Task Should_certify_the_rational_guide_and_refuse_cancellation_as_a_separate_outcome()
    {
        var range = new ParameterInterval(1.2, 1.4);
        var (arc, _) = Sphere.CreateIsoTrimAtV(.5, range);
        Point2d[] uv = [new(1.2, .5), new(range.Evaluate(1d / 3), .5), new(range.Evaluate(2d / 3), .5), new(1.4, .5)];
        await Assert.That(arc.Weights.IsEmpty).IsFalse();
        await Assert.That(SphereTraceChecks.CheckLongitude(Sphere, arc, uv)).IsEqualTo(SphereTraceLongitude.Monotone);
        var report = SphereTraceChecks.CheckImage(Sphere, arc, uv, 1e-5);
        await Assert.That(report.Status).IsEqualTo(SphereTraceImageStatus.Certified);
        await Assert.That(MeasureGap(arc, uv)).IsLessThanOrEqualTo(report.UpperBound!.Value);

        var expected = (await ReadObservations())["zigzag-chain"];
        var controls = ReadParameters(expected, 6, 7);
        var space = ReadSpace(expected, 27, 7);
        await Assert.That(() => SphereTraceChecks.RefitLongitude(Sphere, space, controls, .01, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadObservations() =>
        SolidCoreReference.ReadObservations("sphere_trace_spans", "TEDTOOLKIT_SPHERE_TRACE_SPANS_REFERENCE");

    private static Point2d[] ReadParameters(double[] data, int offset, int count) => Enumerable.Range(0, count)
        .Select(i => new Point2d(4 * data[offset + 3 * i], 2 * data[offset + 3 * i + 1] - 1)).ToArray();

    private static Point3d[] ReadSpace(double[] data, int offset, int count) => Enumerable.Range(0, count)
        .Select(i => new Point3d(data[offset + 3 * i], data[offset + 3 * i + 1], data[offset + 3 * i + 2])).ToArray();

    private static BSplineCurve Bezier(ReadOnlySpan<Point3d> xyz) => new(3, xyz, [0, 0, 0, 0, 1, 1, 1, 1]);

    private static double MeasureGap(BSplineCurve space, Point2d[] uv)
    {
        var pcurve = Bezier(Array.ConvertAll(uv, p => new Point3d(p.X, p.Y, 0)));
        var domain = Sphere.ModeledDomain;
        var range = new ParameterInterval(space.DomainStart, space.DomainEnd);
        var maximum = 0d;
        for (var i = 0; i <= 512; i++)
        {
            var f = i / 512d;
            var p = pcurve.Evaluate(f);
            var st = domain.Clamp(new(p.X, p.Y));
            var gap = Sphere.Spline.Evaluate(st.X, st.Y).OffsetFrom(space.Evaluate(range.Evaluate(f))).Length;
            maximum = Math.Max(maximum, gap);
        }
        return maximum;
    }

    private static SurfaceSplineForm CreateSphere()
    {
        if (!Frame3d.TryCreate(new(1, -2, 3), new(0, .6, .8), new(1, 0, 0), out var frame))
            throw new InvalidOperationException("The pinned sphere frame is invalid.");
        return SurfaceSplineForm.Create(new SphereFaceLabel(frame, 6), new(0, -Math.PI / 2, Math.Tau, Math.PI / 2));
    }
}
